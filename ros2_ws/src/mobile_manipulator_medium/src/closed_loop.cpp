#include "mobile_manipulator_medium/closed_loop.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <set>
#include <sstream>
#include <stdexcept>

#include "mobile_manipulator_mpc/kinematic_plant.hpp"
#include "mobile_manipulator_mpc/medium_switch.hpp"
#include "mobile_manipulator_mpc/statics.hpp"

namespace mobile_manipulator_medium
{
namespace
{
constexpr double kExecutedSlackM = 1e-3;  // as the medium layer's feasibility threshold (slack_feasible_m)
constexpr double kReplanMinLeftM = 0.05;  // a replan needs this much route left beyond the robot

std::string side_of(const std::string & homotopy)
{
  if (homotopy.rfind("left", 0) == 0) return "left";
  if (homotopy.rfind("right", 0) == 0) return "right";
  return "";
}
}  // namespace

void SideTracker::observe(const std::string & homotopy)
{
  const std::string side = side_of(homotopy);
  if (side.empty() || side == last) return;
  if (first.empty()) first = side;
  else ++switches;
  last = side;
  sequence.push_back(side);
}

std::string ClosedLoopResult::fallback_summary() const
{
  std::ostringstream out;
  for (const auto & [reason, count] : fallbacks) out << reason << " " << count << "; ";
  return out.str();
}

ClosedLoopResult run_closed_loop(mmm::Controller & b5, MediumPlanner & medium, const mmm::MpcConfig & b5_config,
                                 const mmm::PostureTargets & posture, const mmm::Route & route,
                                 const mobile_manipulator_navigation::Pose2 & goal, const mmm::State & start,
                                 const mmm::World & world, const std::vector<mobile_manipulator_geometry::Primitive> & primitives,
                                 const ClosedLoopOptions & o)
{
  mmm::KinematicClosedLoop plant(start, medium.problem().limits().breakaway);
  return run_closed_loop(b5, medium, b5_config, posture, route, goal, plant, world, primitives, o);
}

ClosedLoopStepper::ClosedLoopStepper(mmm::Controller & b5, MediumPlanner & medium, const mmm::MpcConfig & b5_config,
                                     const mmm::PostureTargets & posture, const mmm::Route & route,
                                     const mobile_manipulator_navigation::Pose2 & goal, mmm::ClosedLoopPlant & plant,
                                     mmm::World world, const std::vector<mobile_manipulator_geometry::Primitive> & primitives,
                                     const ClosedLoopOptions & o)
: b5_(b5), medium_(medium), b5_config_(b5_config), posture_(posture), goal_(goal), plant_(plant), world_(std::move(world)),
  o_(o), dt_(1.0 / o.b5_rate_hz), medium_period_(1.0 / medium.problem().config().rate_hz),
  torque_limits_(medium.problem().config().torque_limits_nm), clearance_(primitives, mmm::CollisionConfig{}), sw_(b5_config),
  active_(route), active_goal_s_(route.project(Eigen::Vector2d(goal[0], goal[1]), route.length(), 1.0).s),
  next_medium_(o.start_time_s), next_update_(o.start_time_s + o.route_update_period_s), goal_started_at_(o.start_time_s)
{
  b5_.start(route, goal, {}, posture_);
  if (o_.medium) medium_.set_route(active_, goal, route_id_);
  r_.end_status = "timeout";
  last_command_ = o_.initial_command;
}

void ClosedLoopStepper::set_worker_inputs(std::optional<WorkerPlanInputs> inputs)
{
  if (!inputs && worker_inputs_) {
    medium_.set_slow_zones({});  // the planner outlives the stepper
    worker_plan_stops_.clear();
    followed_stop_.reset();
    deep_latched_.clear();
    hold_boxes_.clear();
  }
  worker_inputs_ = std::move(inputs);
}

void ClosedLoopStepper::carry_plan_stop(uint64_t from, uint64_t to)
{
  // the whole-branch review's C1: MediumPlanner::set_route gives the plan it carries on a new plan id. Its stop at a
  // worker's box goes with it, or the hold at the plan's end would lapse until the next medium plan is delivered
  const auto stop = worker_plan_stops_.find(from);
  if (stop != worker_plan_stops_.end()) worker_plan_stops_[to] = stop->second;
}

bool ClosedLoopStepper::worker_hold(double t, const mmm::Control & command)
{
  // phase 5C Task 4 (G3): in a walking worker's path there is no stopping short any more: stop as soon as it can.
  // Kept kWorkerHoldS after the last cycle inside, so a strip whose edge wavers does not make the robot start and stop.
  constexpr double kWorkerHoldS = 0.5;
  if (!worker_inputs_) return false;
  const mmm::State & x = plant_.state();
  const FittedReservations fitted = fit_reservations(medium_.problem(), x, worker_inputs_->reserved, worker_inputs_->grown_m, t);
  if (fitted.stop) worker_hold_until_ = t + kWorkerHoldS;
  // at (within 2 cm of) or past the end of a followed plan that stops at a reserved box: B5 would drive on from there
  constexpr double kPlanEndM = 0.02;
  const bool at_plan_stop =
    followed_stop_ && (x.head<2>() - followed_stop_->at).dot(followed_stop_->direction) > -kPlanEndM;
  // deep inside a standing worker's clearance (G8, the Task 4 reviews). Each deep box counts for kWorkerHoldS after it
  // was last deep (a detection that comes and goes must not release B5 at full command in the gaps). Refused: a
  // command that would bring the robot closer to the worker (judged on the command held for kLookS: one cycle's motion
  // is below the distance's resolution; the base on its arc, the joints at their rates); and driving forward (any
  // forward speed on a curve wider than kTurnRadiusM: B5's turns on the spot carry a little speed, and a speed
  // threshold would let the robot creep in bursts below it) while the
  // worker is still to be passed: straight on by a quarter, a half and a whole robot length the robot must never be
  // deeper and must end out of the deep range (less deep is not enough: the depth is the smallest overlap, and falls
  // as soon as the overlap left along the track is the smaller one, with the robot still sliding past). Passed:
  // everything else (a turn away, driving on from a worker level with the robot's side or behind it).
  constexpr double kLookS = 0.5, kCloserM = 1e-3, kRobotLengthM = 1.4, kTurnRadiusM = 0.3, kDrivingMps = 1e-3;
  hold_boxes_.clear();
  for (const mmm::ObstacleBox & box : fitted.boxes)
    if (box.name.size() >= 5 && box.name.compare(box.name.size() - 5, 5, "/stop") == 0) hold_boxes_.push_back(box);
  for (const mmm::ObstacleBox & box : fitted.deep) deep_latched_[box.name] = {box, t + kWorkerHoldS};
  for (auto it = deep_latched_.begin(); it != deep_latched_.end();) it = it->second.second > t + 1e-9 ? std::next(it) : deep_latched_.erase(it);
  // (the whole-branch review's I5) a box still counted as deep that is not reported this cycle: the worker's own box,
  // as fit_reservations hands F2 a deep one, in the world the hold's arm stop is checked in
  for (const auto & [name, latched] : deep_latched_) {
    if (std::any_of(hold_boxes_.begin(), hold_boxes_.end(), [&](const mmm::ObstacleBox & b) { return b.name == name; })) continue;
    mmm::ObstacleBox own = latched.first;
    own.size.x() = std::max(0.0, own.size.x() - 2.0 * worker_inputs_->grown_m);
    own.size.y() = std::max(0.0, own.size.y() - 2.0 * worker_inputs_->grown_m);
    hold_boxes_.push_back(std::move(own));
  }
  bool refused = false;
  if (!deep_latched_.empty()) {
    const MediumProblem & problem = medium_.problem();
    mmm::State ahead = x;
    const double yaw_mid = x(2) + 0.5 * command(1) * kLookS;
    ahead(0) += command(0) * std::cos(yaw_mid) * kLookS;
    ahead(1) += command(0) * std::sin(yaw_mid) * kLookS;
    ahead(2) += command(1) * kLookS;
    ahead.tail<6>() += command.tail<6>() * kLookS;
    const bool driving = command(0) > kDrivingMps && command(0) > kTurnRadiusM * std::abs(command(1));
    for (const auto & [name, latched] : deep_latched_) {
      const mmm::ObstacleBox & box = latched.first;
      const double depth = problem.margin_violation(x, box, t);
      if (problem.margin_violation(ahead, box, t) > depth + kCloserM) refused = true;
      if (!driving) continue;
      bool leaving = true;
      for (const double share : {0.25, 0.5, 1.0}) {
        mmm::State on = x;
        on(0) += share * kRobotLengthM * std::cos(x(2));
        on(1) += share * kRobotLengthM * std::sin(x(2));
        const double there = problem.margin_violation(on, box, t);
        leaving = leaving && there <= depth + kCloserM && (share < 1.0 || there <= kDeepToleranceM);
      }
      if (!leaving) refused = true;
    }
  }
  return at_plan_stop || refused || t < worker_hold_until_ - 1e-9;
}

bool ClosedLoopStepper::step()
{
  if (done_) return false;
  const double t = time();
  // the recorded mode's rule as it was (t - start > timeout); a goal manager's deadline is absolute
  const bool expired = std::isfinite(absolute_deadline_) ? t > absolute_deadline_ + 1e-9
                                                         : t - goal_started_at_ > o_.timeout_s;
  if (expired) {
    timed_out_ = true;
    finish();
    return false;
  }
  plant_.update_world(world_, t);  // the plant's movers, for this cycle's medium plan and B5
  if (o_.route_update_period_s > 0.0 && t >= next_update_ - 1e-9) {
    next_update_ += o_.route_update_period_s;
    // the replanned path starts where the robot is and follows the rest of the route
    const double s_robot = active_.project_range(plant_.state().head<2>(), 0.0, active_.length()).s;
    if (s_robot < active_.length() - kReplanMinLeftM) {
      std::vector<Eigen::Vector2d> points{plant_.state().head<2>()};
      double s = 0.0;
      for (size_t i = 0; i < active_.points().size(); ++i) {
        if (i > 0) s += (active_.points()[i] - active_.points()[i - 1]).norm();
        if (s > s_robot + kReplanMinLeftM) points.push_back(active_.points()[i]);
      }
      if (points.size() < 2) points.push_back(active_.points().back());
      active_ = mmm::Route(std::move(points));
      active_goal_s_ = active_.project(Eigen::Vector2d(goal_[0], goal_[1]), active_.length(), 1.0).s;
      b5_.update_goal(active_, goal_, {});
      ++route_id_;
      ++r_.route_updates;
      if (o_.medium) {
        sw_.route_changed(b5_);
        // the published plan carried on under the new route_id: the node publishes it once a cycle in flight has
        // published (its executor runs the route callback between cycles), B5 sees it the next cycle (no solve)
        const uint64_t carried_from = medium_.last_plan().plan_id;
        if (medium_.set_route(active_, goal_, route_id_)) {
          const PlanOutput & carried = medium_.last_plan();
          carry_plan_stop(carried_from, carried.plan_id);
          const double at = std::max(t + dt_, pending_.empty() ? 0.0 : pending_.back().at);
          Delivery d{at, {}, carried.splice_s, carried.planned_at, carried.plan_id, carried.route_id,
                     mmm::medium_plan_feasibility(carried.status, carried.feasible_b5, b5_config_.medium_feasibility)};
          for (const auto & smp : carried.samples) d.samples.push_back({smp.s, smp.x, smp.y, smp.yaw, smp.speed, smp.q, smp.t});
          infeasible_[carried.plan_id] = carried.status == "infeasible";
          pending_.push_back(std::move(d));
        }
      }
    }
  }
  if (o_.medium && t >= next_medium_ - 1e-9) {
    next_medium_ += medium_period_;
    Eigen::Matrix<double, 9, 1> rate;
    rate << plant_.executed()(0) * std::cos(plant_.state()(2)), plant_.executed()(0) * std::sin(plant_.state()(2)),
      plant_.executed()(1), plant_.executed().tail<6>();
    if (o_.before_plan) o_.before_plan(t, *this);
    // phase 5C Task 4: F2 plans in the world with the workers' reserved boxes; B5 and the stop check keep world_
    const mmm::World * planning = &world_;
    mmm::World with_reservations;
    if (worker_inputs_) {
      FittedReservations fitted = fit_reservations(medium_.problem(), plant_.state(), worker_inputs_->reserved, worker_inputs_->grown_m, t);
      medium_.set_slow_zones(worker_inputs_->slow);
      with_reservations = world_.with_extra_movers(fitted.boxes, t);
      planning = &with_reservations;
    }
    const PlanOutput & out = medium_.plan(t, plant_.state(), rate, *planning);
    if (worker_inputs_ && out.samples.size() >= 2) {
      // phase 5C Task 4: does this plan end at a reserved box (its last state within 3 cm of F2's margin of one)? Such
      // a plan goes no further because of a worker; it need not end at rest (F2 crawls up to the margin)
      const PlanSample & last = out.samples.back();
      mmm::State end = plant_.state();
      end.head<3>() << last.x, last.y, last.yaw;
      end.tail<6>() = last.q;
      const auto & reserved = with_reservations.movers_at(0.0, t);
      const bool at_a_box = std::any_of(reserved.begin(), reserved.end(), [&](const mmm::ObstacleBox & box) {
        return box.name.rfind("reserve/", 0) == 0 && medium_.problem().margin_violation(end, box, t) > -0.03;
      });
      // (a plan that goes nowhere gets no stop: F2's plan for a turn in place is one, and a stop at the robot's own
      // place would refuse the turn itself)
      const Eigen::Vector2d travel(last.x - out.samples.front().x, last.y - out.samples.front().y);
      if (at_a_box && travel.norm() > 1e-6) worker_plan_stops_[out.plan_id] = {Eigen::Vector2d(last.x, last.y), travel.normalized()};
    }
    if (o_.on_plan) o_.on_plan(t, plant_.state(), out);
    ++r_.medium_cycles;
    r_.medium_solve_s.push_back(out.solve_s);
    r_.medium_capped += out.capped;
    r_.medium_infeasible += out.status == "infeasible";
    if (out.status == "ok") sides_.observe(out.homotopy);  // a plan published infeasible is no side choice
    infeasible_[out.plan_id] = out.status == "infeasible";
    if (out.samples.size() >= 2) {
      const double latency = std::isnan(o_.fixed_latency_s) ? out.solve_s : o_.fixed_latency_s;
      Delivery d{t + std::ceil(latency / dt_ - 1e-9) * dt_, {}, out.splice_s, out.planned_at, out.plan_id, out.route_id,
                 mmm::medium_plan_feasibility(out.status, out.feasible_b5, b5_config_.medium_feasibility)};
      for (const auto & smp : out.samples) d.samples.push_back({smp.s, smp.x, smp.y, smp.yaw, smp.speed, smp.q, smp.t});
      pending_.push_back(std::move(d));
    }
  }
  while (!pending_.empty() && pending_.front().at <= t + 1e-9) {
    Delivery & d = pending_.front();
    // against the active route, as the node converts it (a plan for an older route may not fit it: rejected there)
    try {
      sw_.set_plan(mmm::MediumReference(std::move(d.samples), active_, d.splice_s, posture_.comfort,
                                         b5_config_.medium_speed_index), d.plan_id,
                   d.route_id, d.stamp, d.feasible);
      // phase 5C Task 4: the plan B5 follows now, and whether it stops at a reserved box (older plans' entries go)
      const auto stop = worker_plan_stops_.find(d.plan_id);
      followed_stop_ = stop != worker_plan_stops_.end() ? std::optional<PlanStop>(stop->second) : std::nullopt;
      // (its own entry stays: a same-goal route change carries the plan on under a new id, and its stop with it:
      // carry_plan_stop)
      worker_plan_stops_.erase(worker_plan_stops_.begin(), worker_plan_stops_.lower_bound(d.plan_id));
    } catch (const std::invalid_argument &) {
    }
    pending_.pop_front();
  }
  last_fallback_.clear();
  if (o_.medium) {
    const mmm::MediumFallback reason = sw_.update(b5_, t, plant_.state().head<2>(), route_id_, active_, active_goal_s_);
    if (sw_.following()) {
      ++r_.following_cycles;
      if (infeasible_[sw_.plan_id()]) {
        ++r_.followed_infeasible_cycles;
        followed_infeasible_.insert(sw_.plan_id());
      }
    } else {
      last_fallback_ = mmm::to_string(reason);
      ++r_.fallbacks[last_fallback_];
    }
  }
  if (const auto v = plant_.previous_arm_velocity()) {  // the node's reset_command with the reference velocity
    mmm::Control previous = b5_.last_command();
    previous.tail<6>() = *v;
    b5_.reset_command(previous);
  }
  const mmm::CycleOutput & out = b5_.step(t, plant_.state(), true, world_, plant_.at_rest());
  ++r_.b5_cycles;
  ++b5_cycles_stepped_;
  last_b5_timing_ = out.timing;
  last_status_ = out.status;
  last_row_trace_ = out.row_trace;
  last_row_trace_x_ = out.row_trace_x;
  last_row_trace_u_ = out.row_trace_u;
  last_gate_ = {out.gate_slack,   out.gate_violation,      out.gate_unsafe, out.gate_dwelling,
                out.gate_depth_m, out.gate_depth_stage1_m, out.lin_error_m, out.guard_tripped, out.guard_depth_m,
                out.gate_pair,    out.gate_gradient,       out.gate_gradient_kink,
                out.probe_link,   out.probe_obstacle,      out.probe_distance, out.probe_in_stage1, out.probe_in_rows,
                out.probe_dropped,
                out.tracking};
  r_.time_s = t;
  if (out.status == mmm::CycleStatus::GoalReached || out.status == mmm::CycleStatus::Failed)
    r_.end_status = mmm::to_string(out.status);
  if (out.status == mmm::CycleStatus::GoalReached) {
    r_.reached = true;
    finish();
    return false;
  }
  if (out.status == mmm::CycleStatus::Failed) {
    finish();
    return false;
  }
  last_model_ = out.tracking_model;
  last_planned_ = out.plan.u.empty() ? mmm::Control::Zero() : out.plan.u.front();
  // Spec 2 Task 7: the command-boundary hook. `out` aliases B5's output: a refusal sends a separate hold (never a
  // zeroed base under an Ok/Fallback status, whose plan the realistic arm path would still stream).
  // phase 5C Task 4: a command refused for a worker is sent as a hold, like a refusal of the guard. Decided first
  // (the whole-branch review's I5): such a command is never sent, so the guard is not asked about it (its refusal
  // would be counted and ask for a re-plan); the hold is shown to the hold observer, as the goal manager's holds are.
  bool allowed = true;
  backing_off_ = backoff_begun_ = false;
  last_worker_hold_ = worker_hold(t, out.command);
  if (last_worker_hold_) {
    allowed = false;
    ++worker_hold_cycles_;
    if (o_.hold_observer) o_.hold_observer(t, plant_.state());
  } else if (o_.command_guard) {
    try {
      allowed = o_.command_guard(t, plant_.state(), out);
    } catch (...) {
      allowed = false;
    }
  }
  // Execution evidence describes what was sent (Task 7 review I4): a refused proposal's status and slack are not
  // executed; the result's end status is the sent output's.
  if (!allowed) {
    // phase 5C (the second review's I3): a hold for a worker stops the arm too, and that stop is checked against the
    // world the plant has (safe_arm_hold here, the realistic arm path through the same object). For this hold's
    // sending the world carries the workers' stop boxes, so the stopping arm does not swing the panel into a worker
    // only F2 knows; B5's world is as before again after it.
    std::optional<mmm::World> own;
    if (last_worker_hold_ && !hold_boxes_.empty()) {
      own = world_;
      world_ = world_.with_extra_movers(hold_boxes_, t);
    }
    const mmm::CycleOutput held = holding_output(mmm::CycleStatus::Blocked, out.tracking_model);
    last_status_ = held.status;
    last_command_ = held.command;
    r_.end_status = mmm::to_string(held.status);
    plant_.step(held.command, held, t, dt_);
    b5_.record_external_command(t, held.command);  // same-time correction: B5's history has what was sent
    if (own) world_ = std::move(*own);
  } else {
    holding_ = false;
    last_command_ = out.command;
    r_.end_status = mmm::to_string(out.status);
    if (out.status == mmm::CycleStatus::Ok && out.max_slack > kExecutedSlackM) {
      ++r_.executed_slack_plans;
      r_.max_executed_slack_m = std::max(r_.max_executed_slack_m, out.max_slack);
    }
    plant_.step(out.command, out, t, dt_);
  }
  if (o_.on_cycle) o_.on_cycle(t, plant_.state());
  account_safety(t, true);
  const Joints tau = statics_.torque(plant_.state().tail<6>());
  for (int j = 0; j < 6; ++j)
    if (std::isfinite(torque_limits_(j))) r_.max_torque_ratio = std::max(r_.max_torque_ratio, std::abs(tau(j)) / torque_limits_(j));
  ++k_;
  r_.final_state = plant_.state();
  return true;
}

mmm::CycleOutput ClosedLoopStepper::holding_output(const mmm::CycleStatus status, const mmm::TrackingModel & model)
{
  // B5's braking hold (Controller::brake with arm_hold), without a solve: base at the envelope's braking limits from
  // the command sent last, arm velocities from those sent when the hold began to zero at a constant deceleration
  const mmm::Limits & l = medium_.problem().limits();
  if (!holding_) {
    holding_ = true;
    hold_v0_ = last_command_.tail<6>();
    // Task 7 review I1: the arm stop checked against the obstacles (mmm::safe_arm_hold, as the realistic arm path and
    // the node's hold_arm choose it), so the ideal plant, which executes these velocities, stops the same way: the
    // constant deceleration over the checked duration (made faster near obstacles), or the emergency stop
    const mmm::ArmHold checked = mmm::safe_arm_hold(b5_.collision(), world_, time(), plant_.state(), hold_v0_, l,
                                                    last_command_.head<2>(), model);
    hold_duration_s_ = checked.duration_s;
    hold_emergency_ = !std::isfinite(checked.decel_factor);
    hold_q0_ = plant_.state().tail<6>();
    hold_elapsed_s_ = 0.0;
  }
  const double s0 = std::min(1.0, hold_elapsed_s_ / hold_duration_s_);
  hold_elapsed_s_ += dt_;
  const double s1 = std::min(1.0, hold_elapsed_s_ / hold_duration_s_);
  mmm::CycleOutput out;
  out.status = status;
  out.command.head<2>() = mmm::brake_base(last_command_.head<2>(), dt_, l, l.breakaway);
  // Task 8 review I1: each tick sends the interval's average velocity of the checked position profile, so the executed
  // joints are on the checked stop at every tick: the parabola q0 + v0 T (s - s^2 / 2) within the joint limits, or the
  // emergency Hermite q0 + v0 T s (1 - s)^2 (safe_arm_hold's curves)
  const auto position = [&](double f) -> Joints {
    if (hold_emergency_) return hold_q0_ + hold_v0_ * (hold_duration_s_ * f * (1.0 - f) * (1.0 - f));
    return (hold_q0_ + hold_v0_ * (hold_duration_s_ * (f - 0.5 * f * f))).cwiseMax(l.q_min).cwiseMin(l.q_max);
  };
  out.command.tail<6>() = (position(s1) - position(s0)) / dt_;
  out.tracking_model = model;
  out.tracking = Eigen::Vector3d(1.0 + model.turn_delta_inf, 1.0 + model.turn_delta_zero, model.sideslip);
  out.x0_planned = plant_.state();
  return out;
}

void ClosedLoopStepper::clear_cycle_diagnostics()
{
  last_fallback_.clear();
  last_gate_ = Gate{};
  last_planned_ = mmm::Control::Zero();
  last_row_trace_.clear();
  last_row_trace_x_.clear();
  last_row_trace_u_.clear();
}

bool ClosedLoopStepper::step_holding()
{
  const double t = time();
  plant_.update_world(world_, t);  // the movers, and the world the realistic arm path checks its hold against
  clear_cycle_diagnostics();
  last_worker_hold_ = false;
  backing_off_ = backoff_begun_ = false;
  // Task 7 review I2: as in step(), the previous interval's arm part becomes the velocity the plant actually streamed
  // (the realistic arm path sends its own checked stop), before this tick appends it to B5's delay history
  if (const auto v = plant_.previous_arm_velocity()) {
    mmm::Control previous = b5_.last_command();
    previous.tail<6>() = *v;
    b5_.reset_command(previous);
  }
  if (o_.hold_observer) o_.hold_observer(t, plant_.state());
  const mmm::CycleOutput held = holding_output(mmm::CycleStatus::Holding, last_model_);
  last_status_ = held.status;
  last_command_ = held.command;
  plant_.step(held.command, held, t, dt_);
  b5_.record_external_command(t, held.command);
  if (o_.on_cycle) o_.on_cycle(t, plant_.state());
  account_safety(t, false);  // no goal is tracked: run-level evidence only
  ++k_;
  return true;
}

bool ClosedLoopStepper::step_backing_off(double speed_mps, double swing_radps, double swing_max_rad)
{
  // The back-off amendment (B2, B3, B6-B9). A hold's tick with one part replaced: the base straight back from rest,
  // ramped at the envelope's acceleration to speed_mps, or the arm's first joint turned (the swing), never both, and
  // neither while the other still moves. Every other tick is the plain hold: it brakes a base still moving and stops
  // the arm (its checked stop: after a swing from the swing's rate, what the realistic arm path sends at the first
  // plain hold). Refused is said only with base and arm at rest (the amendment's review, I-2 and M-2).
  constexpr double kLookS = 0.5, kCloserM = 1e-3, kNearM = 0.10;
  constexpr double kArmReachM = 1.3;  // no part of the arm is farther from the first joint's axis: a swing's travel
  const double t = time();
  plant_.update_world(world_, t);
  clear_cycle_diagnostics();
  last_worker_hold_ = false;
  next_medium_ = std::max(next_medium_, t);  // the review's M-6: no medium plans to catch up on after the back-off
  if (const auto v = plant_.previous_arm_velocity()) {  // as in step_holding: the arm part the plant streamed
    mmm::Control previous = b5_.last_command();
    previous.tail<6>() = *v;
    b5_.reset_command(previous);
  }
  const mmm::Limits & l = medium_.problem().limits();
  const Eigen::Vector2d base_before = last_command_.head<2>();
  const bool swinging = backoff_begun_ && backoff_swing_rate_ != 0.0;  // the last tick was a swing's
  if (swinging) holding_ = false;  // the hold from here: the arm's checked stop from the swing's rate (B7)
  const mmm::CycleOutput hold = holding_output(mmm::CycleStatus::Holding, last_model_);
  mmm::CycleOutput out = hold;
  const mmm::State & x = plant_.state();
  // At rest is what the plant's arm does (I-2): the realistic arm follows its own braking hold after a swing (0.5 s
  // at least), whatever this stepper's command says; the hold's stop here has the same length (mmm::safe_arm_hold)
  constexpr double kRestRadps = 1e-6;
  const auto streamed = plant_.previous_arm_velocity();
  const bool arm_at_rest =
    !swinging && hold.command.tail<6>().isZero() && (!streamed || streamed->cwiseAbs().maxCoeff() < kRestRadps);
  const bool base_at_rest = base_before.isZero();
  const std::vector<mmm::ObstacleBox> obstacles = world_.at(0.0, t);
  const bool first_tick = !backoff_begun_;  // of this back-off (the ticks since the last step or hold): where the robot stood
  backoff_begun_ = true;

  // B3, B8: may a command that takes the robot from x to `then` within kLookS (no part moving farther than travel_m)
  // be sent? "" when it may; else the check and the pair, and in `what` the boxes it is about.
  const auto refusal = [&](const mmm::State & then, double travel_m, std::vector<mmm::ObstacleBox> * what) -> std::string {
    // the review's M-8: the way there counts, not its end alone (a corner of the panel swung past a reading is
    // nearest to it on the way): the states a quarter, a half, three quarters and all of the way
    constexpr int kLookSamples = 4;
    std::array<mmm::State, kLookSamples> way;
    for (int i = 0; i < kLookSamples; ++i) way[static_cast<std::size_t>(i)] = x + (then - x) * (static_cast<double>(i + 1) / kLookSamples);
    if (worker_inputs_) {
      // No nearer to any worker than the robot stood. The worker as the robot knows them: the box their reserved
      // box was grown from (their own, or a walking worker's strip) and what stands in the reserved box (with the
      // lidar their cells, which reach a cell beyond the box the track gives them). Within the reserved box's reach
      // the robot's distance to that, the least over its parts, must not shrink below what it was when the back-off
      // began. (Not "no deeper into the reserved box": a box's depth is measured by its shortest way out, which
      // calls a sideways drift of millimetres "deeper" while the robot backs away from the worker, and "less deep"
      // while the panel nears their cells: the smoke on the six standstills.)
      const double reach = std::max(0.0, worker_inputs_->grown_m) + kNearM;
      for (const mmm::ObstacleBox & box : worker_inputs_->reserved) {
        std::vector<mmm::ObstacleBox> worker(1, box);
        worker[0].size.head<2>() = (box.size.head<2>().array() - 2.0 * worker_inputs_->grown_m).max(0.01).matrix();
        for (const mmm::ObstacleBox & o : obstacles)
          if (over_footprint(box, o.pose.translation())) worker.push_back(o);  // in the box's frame (M-1)
        // nearest_each's entries beyond exact_below are lower bounds beyond it: the least is exact when it is below
        const auto least = [&](const mmm::State & at, double exact_below) {
          mmm::NearestPair best;
          best.distance = std::numeric_limits<double>::infinity();
          for (const mmm::NearestPair & pair : clearance_.nearest_each(at, worker, exact_below))
            if (pair.distance < best.distance) best = pair;
          return best;
        };
        const auto stood = backoff_stood_.find(box.name);
        const double floor = stood != backoff_stood_.end() ? stood->second
                                                           : (backoff_stood_[box.name] = least(x, std::numeric_limits<double>::infinity()).distance);
        mmm::NearestPair there;
        there.distance = std::numeric_limits<double>::infinity();
        for (const mmm::State & at : way)
          if (const mmm::NearestPair pair = least(at, reach); pair.distance < there.distance) there = pair;
        if (there.distance >= reach) continue;
        if (there.distance < floor - kCloserM && there.distance < least(x, reach + travel_m).distance - kCloserM) {
          if (what) *what = worker;
          return "worker: " + box.name + " (" + there.link + ")";
        }
      }
    }
    // and no nearer to anything that is then closer than kNearM
    const auto now = clearance_.nearest_each(x, obstacles, 2.0 * kNearM + travel_m);
    for (const mmm::State & at : way) {
      const auto there = clearance_.nearest_each(at, obstacles, 2.0 * kNearM);
      for (std::size_t i = 0; i < there.size() && i < now.size(); ++i)
        if (there[i].distance < kNearM && there[i].distance < now[i].distance - kCloserM) {
          if (what) *what = {obstacles[i]};
          return "obstacle: " + obstacles[i].name + " (" + there[i].link + ")";
        }
    }
    return "";
  };
  if (first_tick) {
    backoff_stood_.clear();
    backoff_swung_ = backoff_swing_rate_ = 0.0;
    backoff_swing_side_ = 0;
    backoff_swing_from_ = x(3);
    backoff_swing_spent_ = false;
    backoff_way_from_ = x.head<2>();
    backoff_way_ticks_ = 0;
  }
  const auto guard_allows = [&](const mmm::CycleOutput & command) {
    if (!o_.command_guard) return true;
    try {
      return o_.command_guard(t, x, command);
    } catch (...) {
      return false;
    }
  };
  const double qdd_dt = l.qdd_max(0) * dt_;
  const auto ramped = [&](double target) { return std::clamp(target, backoff_swing_rate_ - qdd_dt, backoff_swing_rate_ + qdd_dt); };

  // G3 (the amendment's review, I-1): in a walking worker's path the robot stops as soon as it can, and backing is no
  // stopping (fit_reservations' test, as step() asks it). The distance rule cannot say it: inside a strip the distance
  // to it is the shortest way out, sideways, which backing along the strip does not change.
  std::string path;
  if (worker_inputs_) {
    const auto ends_with = [](const std::string & name, const std::string & tail) {
      return name.size() >= tail.size() && name.compare(name.size() - tail.size(), tail.size(), tail) == 0;
    };
    for (const mmm::ObstacleBox & box : worker_inputs_->reserved)
      if ((ends_with(box.name, "/ahead") || ends_with(box.name, "/back")) && medium_.problem().margin_violation(x, box, t) > 0.0) {
        path = box.name;
        break;
      }
  }

  // the back-off's own command: from rest, or going on
  std::string why;
  std::vector<mmm::ObstacleBox> what;
  bool swing_answers = false;  // refused by a worker's or an obstacle's distance: what the swing is for (B6)
  const bool base_astray = base_before(0) > 0.0 || base_before(1) != 0.0;  // forward or turning: braked first
  const double speed = std::min(speed_mps, l.v_max);  // the envelope's, whatever the config says (the review's M-9)
  if (!(speed_mps > 0.0)) {
    why = "no speed";
  } else if (!path.empty()) {
    why = "worker path: " + path;
  } else if (!base_astray) {
    mmm::State ahead = x;  // the command held for kLookS at the speed it ramps to: the look does not grow with the ramp
    ahead(0) -= speed * std::cos(x(2)) * kLookS;
    ahead(1) -= speed * std::sin(x(2)) * kLookS;
    why = refusal(ahead, speed * kLookS, &what);
    swing_answers = !why.empty();
  }
  enum class Tick { Back, Swing, Stop, Refused } tick = Tick::Stop;
  double swing_rate = 0.0;
  if (why.empty() && !base_astray && arm_at_rest) {
    // the review's M-7: commanded back for kStallS without kStallM of way (something unseen behind the robot, wheels
    // that slip): the back-off ends; else it would go on to the goal's deadline
    constexpr double kStallS = 1.0, kStallM = 0.01;
    if ((x.head<2>() - backoff_way_from_).norm() >= kStallM) {
      backoff_way_from_ = x.head<2>();
      backoff_way_ticks_ = 0;
    } else if (backoff_way_ticks_ * dt_ >= kStallS - 1e-9) {  // the ticks the backward command was sent
      why = "stalled";
    }
  }
  if (why.empty() && !base_astray && arm_at_rest) {
    out.command(0) = std::max(-speed, base_before(0) - l.accel * dt_);
    out.command(1) = 0.0;
    if (guard_allows(out)) tick = Tick::Back;  // the stop check, as for every command
    else why = "stop_check";
  }  // else, with nothing against the back-off: the hold brakes the base or stops the arm first
  if (!why.empty()) {
    // The back-off's command is refused. By a worker or an obstacle, base at rest and the arm at rest or swinging:
    // the swing (B6-B9). Else the hold, until base and arm are at rest, and then the end.
    std::string no_swing;
    if (swing_answers && swing_radps > 0.0 && swing_max_rad > 0.0 && base_at_rest && (swinging || arm_at_rest)) {
      // what is sent is a plan of `stages` at the rate and the stream's braking tail (the arm's stop, at least
      // kArmHoldMinS): the rate is kept to what stops in that tail, and the checks look as far as that goes
      const double rate_max = std::min({swing_radps, mmm::kArmHoldMinS * l.qdd_max(0), l.qd_max(0)});
      const auto stop_rad = [&](double rate) { return 0.5 * rate * std::max(mmm::kArmHoldMinS, rate / l.qdd_max(0)); };
      const int stages = std::max(1, static_cast<int>(std::floor(0.5 * kLookS / b5_config_.dt + 1e-9)));
      const double look = std::max(rate_max * kLookS, rate_max * stages * b5_config_.dt + stop_rad(rate_max));
      const auto swung_to = [&](double dq) {
        mmm::State at = x;
        at(3) += dq;
        return at;
      };
      if (backoff_swing_side_ == 0) {  // the side on which the distance to what refused the back-off grows
        const auto least = [&](const mmm::State & at) {
          double d = std::numeric_limits<double>::infinity();
          for (const mmm::NearestPair & pair : clearance_.nearest_each(at, what)) d = std::min(d, pair.distance);
          return d;
        };
        const double here = least(x), left = least(swung_to(look)), right = least(swung_to(-look));
        if (std::max(left, right) > here + kCloserM) backoff_swing_side_ = left > right ? 1 : -1;
      }
      const double side = backoff_swing_side_;
      const mmm::State there = swung_to(side * look);
      if (backoff_swing_spent_) {
        no_swing = "limit";
      } else if (backoff_swing_side_ == 0) {
        no_swing = "no side";
      } else if (there(3) < l.q_min(0) || there(3) > l.q_max(0)) {
        no_swing = "joint limit";
      } else if (!(no_swing = refusal(there, look * kArmReachM, nullptr)).empty()) {
      } else if (const double base_then = clearance_.panel_base_distance(there);
                 base_then < kNearM && base_then < clearance_.panel_base_distance(x) - kCloserM) {
        no_swing = "base: " + std::to_string(base_then);
      } else {
        // on towards the swing's rate, or as it is: the faster that the rest of the limit still stops, the joint's
        // travel so far and the arm's stop from that rate counted (I-2: the joint, not this stepper's commands)
        const double before = std::abs(backoff_swing_rate_), swung = std::abs(x(3) - backoff_swing_from_);
        double rate = 0.0;
        for (const double candidate : {std::abs(ramped(side * rate_max)), before})
          if (candidate > 0.0 && swung + candidate * dt_ + stop_rad(candidate) <= swing_max_rad) {
            rate = candidate;
            break;
          }
        if (rate > 0.0) {
          // The realistic plant's arm follows a streamed plan, never the command's joint velocities: the swing goes
          // out as a hold whose arm part is a short plan at the swing's rate from the joints now
          mmm::CycleOutput swing = hold;
          swing.command.tail<6>().setZero();
          swing.command(2) = side * rate;
          swing.stream_arm_plan = true;
          swing.plan = mmm::Plan{};
          mmm::Control stage = mmm::Control::Zero();
          stage(2) = side * rate;
          mmm::State at = x;
          swing.plan.x.push_back(at);
          for (int k = 0; k < stages; ++k) {
            at(3) += side * rate * b5_config_.dt;
            swing.plan.u.push_back(stage);
            swing.plan.x.push_back(at);
          }
          if (guard_allows(swing)) {
            tick = Tick::Swing;
            swing_rate = side * rate;
            out = swing;
          } else {
            no_swing = "stop_check";
          }
        } else {
          no_swing = "limit";
          backoff_swing_spent_ = true;  // no further swing in this back-off (not a creep up to the limit in bursts)
        }
      }
    }
    if (tick != Tick::Swing) {
      out = hold;
      if (base_at_rest && arm_at_rest) {
        tick = Tick::Refused;
        if (!no_swing.empty()) why += "; no swing: " + no_swing;
      } else {
        tick = Tick::Stop;
      }
    }
  }
  if (tick == Tick::Stop) out = hold;
  if (tick == Tick::Back) ++backoff_way_ticks_;
  backoff_swing_rate_ = swing_rate;
  if ((tick == Tick::Stop || tick == Tick::Refused) && o_.hold_observer) o_.hold_observer(t, plant_.state());
  backing_off_ = tick != Tick::Refused;
  backoff_refusal_ = backing_off_ ? "" : why;
  last_status_ = out.status;
  last_command_ = out.command;
  plant_.step(out.command, out, t, dt_);
  backoff_swung_ = std::abs(plant_.state()(3) - backoff_swing_from_);  // B10: the joint's travel
  b5_.record_external_command(t, out.command);
  if (o_.on_cycle) o_.on_cycle(t, plant_.state());
  account_safety(t, false);
  ++k_;
  return true;
}

void ClosedLoopStepper::account_safety(double t, bool goal_local)
{
  const auto truth = plant_.true_min_clearance();
  const bool contact = plant_.contacts() > 0;
  const auto nearest = clearance_.nearest(plant_.state(), world_.at(0.0, t));
  ++safety_.ticks;
  safety_.plant_contact_ticks += contact;
  if (truth) safety_.plant_min_clearance_m = std::min(safety_.plant_min_clearance_m, *truth);
  if (nearest) safety_.min_clearance_m = std::min(safety_.min_clearance_m, nearest->distance);
  if (!goal_local) return;
  if (truth) r_.plant_min_clearance_m = std::min(r_.plant_min_clearance_m, *truth);
  r_.plant_contacts += contact;
  if (nearest) r_.min_clearance_m = std::min(r_.min_clearance_m, nearest->distance);
}

void ClosedLoopStepper::adopt_route(const mmm::Route & route, const mobile_manipulator_navigation::Pose2 & goal,
                                    uint64_t route_id, bool new_goal, double absolute_deadline)
{
  if (!new_goal && (done_ || route_id <= route_id_))
    throw std::invalid_argument("ClosedLoopStepper::adopt_route: a same-goal route needs a running goal and a newer route_id");
  const double t = time();
  active_ = route;
  goal_ = goal;
  active_goal_s_ = active_.project(Eigen::Vector2d(goal_[0], goal_[1]), active_.length(), 1.0).s;
  route_id_ = route_id;
  if (!new_goal) {
    b5_.update_goal(active_, goal_, {});
    ++r_.route_updates;
    if (o_.medium) {
      sw_.route_changed(b5_);
      const uint64_t carried_from = medium_.last_plan().plan_id;
      if (medium_.set_route(active_, goal_, route_id_)) {  // the incumbent carries on under the new route_id
        const PlanOutput & carried = medium_.last_plan();
        carry_plan_stop(carried_from, carried.plan_id);
        const double at = std::max(t + dt_, pending_.empty() ? 0.0 : pending_.back().at);
        Delivery d{at, {}, carried.splice_s, carried.planned_at, carried.plan_id, carried.route_id,
                   mmm::medium_plan_feasibility(carried.status, carried.feasible_b5, b5_config_.medium_feasibility)};
        for (const auto & smp : carried.samples) d.samples.push_back({smp.s, smp.x, smp.y, smp.yaw, smp.speed, smp.q, smp.t});
        infeasible_[carried.plan_id] = carried.status == "infeasible";
        pending_.push_back(std::move(d));
      }
    }
    return;
  }
  b5_.start(active_, goal_, {}, posture_);  // clears B5's pointer into the switch's plan before the switch is replaced
  sw_ = mmm::MediumSwitch(b5_config_);
  worker_plan_stops_.clear();  // phase 5C: no plan is followed any more
  followed_stop_.reset();
  deep_latched_.clear();
  pending_.clear();
  infeasible_.clear();
  followed_infeasible_.clear();
  sides_ = SideTracker{};
  if (o_.medium) medium_.set_route(active_, goal_, route_id_, true);  // fresh F2 planning, even at the same coordinates
  next_medium_ = t;
  next_update_ = t + o_.route_update_period_s;
  goal_started_at_ = t;
  absolute_deadline_ = absolute_deadline;
  r_ = ClosedLoopResult{};
  r_.end_status = "timeout";
  done_ = false;
  timed_out_ = false;
}

ClosedLoopResult ClosedLoopStepper::snapshot() const
{
  ClosedLoopResult r = r_;
  if (done_) return r;  // finish() materialized them; a later goal's trackers start empty
  r.final_state = plant_.state();
  r.first_side = sides_.first;
  r.homotopy_switches_after_first = sides_.switches;
  r.side_sequence = sides_.sequence;
  r.followed_infeasible_plans = static_cast<int>(followed_infeasible_.size());
  return r;
}

void ClosedLoopStepper::continue_with(const mmm::Route & route, const mobile_manipulator_navigation::Pose2 & goal,
                                      uint64_t route_id)
{
  if (!done_ || !r_.reached || timed_out_)
    throw std::invalid_argument("ClosedLoopStepper::continue_with: the current leg must have reached its goal");
  const double t = time();
  active_ = route;
  goal_ = goal;
  active_goal_s_ = active_.project(Eigen::Vector2d(goal_[0], goal_[1]), active_.length(), 1.0).s;
  route_id_ = route_id;
  b5_.start(active_, goal_, {}, posture_);
  b5_.record_external_command(t, last_command_);  // the command in effect, not the leg's unsent goal-reached output
  sw_ = mmm::MediumSwitch(b5_config_);
  worker_plan_stops_.clear();  // phase 5C: no plan is followed any more
  followed_stop_.reset();
  deep_latched_.clear();
  pending_.clear();
  if (o_.medium) medium_.set_route(active_, goal_, route_id_, true);
  next_medium_ = t;
  next_update_ = t + o_.route_update_period_s;
  r_.reached = false;
  r_.end_status = "timeout";
  done_ = false;
}

void ClosedLoopStepper::finish()
{
  done_ = true;
  r_.final_state = plant_.state();
  r_.first_side = sides_.first;
  r_.homotopy_switches_after_first = sides_.switches;
  r_.side_sequence = sides_.sequence;
  r_.followed_infeasible_plans = static_cast<int>(followed_infeasible_.size());
}

ClosedLoopResult run_closed_loop(mmm::Controller & b5, MediumPlanner & medium, const mmm::MpcConfig & b5_config,
                                 const mmm::PostureTargets & posture, const mmm::Route & route,
                                 const mobile_manipulator_navigation::Pose2 & goal, mmm::ClosedLoopPlant & plant,
                                 mmm::World world, const std::vector<mobile_manipulator_geometry::Primitive> & primitives,
                                 const ClosedLoopOptions & o)
{
  ClosedLoopStepper stepper(b5, medium, b5_config, posture, route, goal, plant, std::move(world), primitives, o);
  while (stepper.step()) {
  }
  return stepper.result();
}
}  // namespace mobile_manipulator_medium
