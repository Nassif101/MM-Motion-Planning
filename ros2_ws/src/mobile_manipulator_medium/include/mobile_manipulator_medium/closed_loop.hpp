#pragma once
// The closed-loop kinematic bench (Phase 5A spec Section 6.2, plan Task 12): B5's controller at its rate on the
// kinematic plant (ideal actuators with the base's static friction), the medium planner at its rate from the plant's
// state, each plan visible to B5 (MediumSwitch, reference_source medium) at its start time plus its measured compute
// time rounded up to the next B5 cycle. Without the medium layer the same loop is the frozen B5 on the plant.
#include <deque>
#include <functional>
#include <limits>
#include <optional>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "mobile_manipulator_geometry/robot_model.hpp"
#include "mobile_manipulator_medium/planner.hpp"
#include "mobile_manipulator_mpc/closed_loop_plant.hpp"
#include "mobile_manipulator_mpc/controller.hpp"
#include "mobile_manipulator_mpc/medium_switch.hpp"
#include "mobile_manipulator_mpc/statics.hpp"
#include "mobile_manipulator_mpc/references.hpp"

namespace mobile_manipulator_medium
{
class ClosedLoopStepper;

struct ClosedLoopOptions
{
  double b5_rate_hz = 50.0;
  double timeout_s = 120.0;
  bool medium = true;  // false: B5 alone on the same plant
  // A plan's latency (s, rounded up to the next B5 cycle) instead of its measured compute time; NaN: measured. With
  // a planner cap above every cycle's compute the loop is then independent of the host's load (the gtests).
  double fixed_latency_s = std::numeric_limits<double>::quiet_NaN();
  // Called right before every medium plan with its cycle time and the stepper (medium diagnosis Task 4: the fork
  // changes a setting there).
  std::function<void(double, ClosedLoopStepper &)> before_plan;
  // Called with every medium plan, its cycle time and the plant's state (the bench's --trace).
  std::function<void(double, const mobile_manipulator_mpc::State &, const PlanOutput &)> on_plan;
  // Called after every B5 cycle's plant step with the cycle's time and the plant's new state (the MuJoCo plant's
  // equivalence and determinism checks, its run log).
  std::function<void(double, const mobile_manipulator_mpc::State &)> on_cycle;
  // Nav2's replans of the same goal (0: none): every this many seconds B5 takes a new route from the plant's position
  // along the rest of the route (update_goal) and announces it with the next route_id, as the live node does.
  double route_update_period_s = 0.0;
  // The first cycle's time: a mission's next goal continues the plant's clock (its commands are stamped with it); the
  // timeout counts from it.
  double start_time_s = 0.0;
  // The command in effect when the stepper starts (a continuing run's last sent command): the base brake and the arm
  // hold start from it. B5's own history is the caller's (record_external_command).
  mmm::Control initial_command = mmm::Control::Zero();
  // Last command-boundary check. False (or an exception) replaces any proposed output with a
  // controlled base/arm hold; the held command still advances the plant and simulation clock.
  std::function<bool(double, const mmm::State &, const mmm::CycleOutput &)> command_guard;
  // Perception plan Task 7 (review I2): called on every cycle step_holding() holds (no command is proposed), with the
  // time and the state after the world's update, before the hold is sent; it cannot change the hold. Phase 5C: also on
  // every cycle held for a worker (the hold replaces the command before the guard sees it).
  std::function<void(double, const mmm::State &)> hold_observer;
};

// The swing sides of a run's ok plans (homotopy labels): the first, the sequence of side changes and the switches after
// the first (a plan without a side, comfort or lowered, keeps the last side: right -> lowered -> left is a switch).
struct SideTracker
{
  std::string first, last;
  std::vector<std::string> sequence;
  int switches = 0;
  void observe(const std::string & homotopy);
};

// Safety evidence over every physics tick the stepper ran, goal or no goal: tracking, guard refusals, planning,
// idle and completion holds (Task 7 review I3). ClosedLoopResult's clearance and contact fields cover a goal's
// tracking ticks only.
struct RunSafety
{
  int plant_contact_ticks = 0;  // ticks with at least one plant contact
  double plant_min_clearance_m = std::numeric_limits<double>::infinity();
  double min_clearance_m = std::numeric_limits<double>::infinity();  // the executor's model clearance
  int ticks = 0;
};

struct ClosedLoopResult
{
  bool reached = false;
  std::string end_status;  // B5's last status (goal_reached, failed, ...) or "timeout"
  double time_s = 0.0;
  mmm::State final_state = mmm::State::Zero();
  int b5_cycles = 0, following_cycles = 0, route_updates = 0;
  std::map<std::string, int> fallbacks;  // B5 cycles by fallback reason (MediumSwitch)
  // B5 cycles that executed a plan (Ok) whose collision slack exceeded 1 mm, and the largest such slack
  int executed_slack_plans = 0;
  double max_executed_slack_m = 0.0;
  double min_clearance_m = std::numeric_limits<double>::infinity();  // true 3D, every primitive and box
  double max_torque_ratio = 0.0;  // largest |static torque| / limit over the plant's joints
  int medium_cycles = 0, medium_capped = 0, medium_infeasible = 0;
  std::vector<double> medium_solve_s;
  std::string first_side;  // the first swing side a plan chose ("" if none)
  int homotopy_switches_after_first = 0;  // SideTracker::switches
  std::vector<std::string> side_sequence;
  // B5 cycles that followed a medium plan published as infeasible (spec 3.5: B5 takes it, its own rows still hold), and
  // how many such plans it followed
  int followed_infeasible_cycles = 0, followed_infeasible_plans = 0;
  // The plant's ground truth, when it has one (the MuJoCo plant): the smallest true clearance and the B5 cycles that
  // ended with a contact.
  double plant_min_clearance_m = std::numeric_limits<double>::infinity();
  int plant_contacts = 0;
  std::string fallback_summary() const;
};

// The loop one B5 cycle at a time (the MuJoCo plant's session, plan Task 8): the constructor starts the goal on both
// (as run_closed_loop), step() runs one cycle and returns false once the run has ended (goal reached, failed or timed
// out; the cycle that ends it is counted), result() is the run so far. run_closed_loop is this stepped to the end.
class ClosedLoopStepper
{
public:
  ClosedLoopStepper(mmm::Controller & b5, MediumPlanner & medium, const mmm::MpcConfig & b5_config,
                    const mmm::PostureTargets & posture, const mmm::Route & route,
                    const mobile_manipulator_navigation::Pose2 & goal, mmm::ClosedLoopPlant & plant, mmm::World world,
                    const std::vector<mobile_manipulator_geometry::Primitive> & primitives, const ClosedLoopOptions & options);
  bool step();
  // Spec 2 Task 7: install an accepted route without recreating the plant/controller/executor, at the next cycle's
  // time(). Same-goal updates (the goal still running; route_id above the current one, else std::invalid_argument)
  // keep the goal's statistics, deadline and pending medium deliveries, as a route update does. A new goal rearms a
  // terminal executor and resets everything goal-local (result, deadline, medium deliveries and incumbent, switch,
  // side tracking); the plant, B5's command/tracking history and the clock continue. A finite absolute deadline
  // (the goal manager's: it includes time already spent planning) replaces timeout_s from now.
  void adopt_route(const mmm::Route & route, const mobile_manipulator_navigation::Pose2 & goal,
                   uint64_t route_id, bool new_goal,
                   double absolute_deadline = std::numeric_limits<double>::quiet_NaN());
  // Spec 2 (Task 9 review I1, I2): the next leg of the same goal after this leg reached (a turn in place, then the
  // drive). The goal's result keeps accumulating (cycles, fallbacks, extrema, side and infeasible tracking) and its
  // timeout window and deadline stay; B5 starts on the new route with the command actually in effect as its last
  // command, so its rate limits continue from what the plant received (the leg's goal-reached output was never sent).
  // std::invalid_argument unless the current leg ended reached.
  void continue_with(const mmm::Route & route, const mobile_manipulator_navigation::Pose2 & goal, uint64_t route_id);
  // One solver-free holding tick (planning, idle, or after the goal ended): the base brakes at the envelope's limits
  // from the command sent last, the arm's velocities ramp to zero (B5's braking hold), status Holding for the plant
  // (the realistic arm path sends its one braking hold). B5 records the sent command (record_external_command). The
  // goal's result is unchanged; time(), the plant and the last-cycle diagnostics advance. Returns true.
  bool step_holding();
  bool holding() const { return holding_; }  // the last tick sent the executor's hold (step_holding or the guard)
  // The back-off amendment (docs/superpowers/specs/2026-12-09-phase5c-back-off-amendment.md, B2, B3): one cycle of a
  // straight back-off at `speed_mps` (> 0) in place of a hold: the base straight back within the envelope's rates, no
  // turn, the arm as in a hold, no B5 solve. Sent only when the command, held for 0.5 s, does not take the robot
  // nearer to a worker than it stood when the back-off began, within their reserved box's reach (the worker: the box
  // the reserved one was grown from and what stands in the reserved box; the distance the least over the robot's
  // parts), brings it no nearer to anything then closer than 0.10 m, the robot is in no walking worker's path (G3),
  // and the command guard allows it; else the hold is sent. A base still moving forward or turning is braked first
  // (the hold). A back-off is the run of these ticks since the last step or hold.
  // The swing (B6-B9): with swing_radps > 0 and swing_max_rad > 0, a back-off command refused by the worker check or
  // the 0.10 m check is answered, base and arm at rest, by turning the arm's first joint at swing_radps to the side
  // on which the distance to what refused it grows, under the same checks, the joint's limits and the panel's
  // distance to the base, at most swing_max_rad per back-off (the ticks since the last step or hold; the joint's
  // travel, the arm's stop after the swing included). The base stands while the arm swings and the arm while the base
  // backs: at rest is what the plant's arm does (previous_arm_velocity(), where the plant streams the arm) and the
  // hold's checked stop. backing_off(): the back-off goes on (backing, swinging, or the hold that brakes the base or
  // stops the arm for the other); false once it is refused, which is said only with base and arm at rest.
  bool step_backing_off(double speed_mps, double swing_radps = 0.0, double swing_max_rad = 0.0);
  bool backing_off() const { return backing_off_; }
  double backoff_swung() const { return backoff_swung_; }  // rad the first joint has turned in this back-off (the plant's)
  // Why the back-off ended refused: "" (it goes on), "worker path: <reserved strip>", "worker: <reserved box> (<robot
  // link>)", "obstacle: <name> (<robot link>)", "stop_check", "stalled" (commanded back for 1 s without a centimetre of way) or "no speed"; with the swing on, a worker's or an
  // obstacle's is followed by "; no swing: <limit | no side | joint limit | base: <m> | worker: ... | obstacle: ... | stop_check>".
  const std::string & backoff_refusal() const { return backoff_refusal_; }
  uint64_t route_id() const { return route_id_; }
  bool done() const { return done_; }
  bool timed_out() const { return timed_out_; }  // ended by the timeout (result().end_status keeps B5's last status)
  double time() const { return o_.start_time_s + static_cast<double>(k_) * dt_; }  // the next cycle's time
  const ClosedLoopResult & result() const { return r_; }
  // result() with the live side and followed-infeasible summaries materialized, as finish() would, without ending the
  // goal: for archiving a goal that is superseded or expired while running (Task 7 review I6)
  ClosedLoopResult snapshot() const;
  const RunSafety & run_safety() const { return safety_; }
  // The last cycle's B5 status and, with the medium layer, its fallback reason ("" while following a plan).
  mmm::CycleStatus last_status() const { return last_status_; }
  const std::string & last_fallback() const { return last_fallback_; }
  // Spec 4B-2: the medium plan B5 follows this cycle, 0 while it does not follow one
  uint64_t following_plan_id() const { return sw_.following() ? sw_.plan_id() : 0; }
  // B5's medium_max_infeasible_s in this stepper's switch from now on (-1: off; medium diagnosis Task 4).
  void set_b5_max_infeasible_s(double seconds) { sw_.set_max_infeasible_s(seconds); }
  // B5's medium_speed_index in this stepper from now on (Phase 5B Task 2, the fork): the plans it receives and the one
  // it follows are read by it.
  void set_b5_medium_speed_index(mmm::MediumSpeedIndex index)
  {
    b5_config_.medium_speed_index = index;
    sw_.set_medium_speed_index(index);
  }
  // Review-fixes mouth investigation (the fork): how B5 judges the plans it receives from now on (status: F2's status;
  // b5: feasible at B5's own margins, feasible_b5), and B5's heading weight (Controller::set_heading_weight).
  void set_b5_medium_feasibility(mmm::MediumFeasibility mode) { b5_config_.medium_feasibility = mode; }
  void set_b5_heading_weight(double weight) { b5_.set_heading_weight(weight); }
  // The last B5 cycle's slack gate (CycleOutput's gate_slack, gate_violation, gate_unsafe): diagnostics only.
  struct Gate
  {
    double slack = 0.0, violation = 0.0;
    bool unsafe = false;
    bool dwell = false;  // holding with a passing plan inside the resume dwell (E1's decision trace)
    // E1 Task 9: the deepest gated pair's violation, its stage-1 prediction, the plan's linearization error (NaN
    // without B5's diagnostics or without a solve)
    double depth = 0.0, depth_stage1 = 0.0, lin_error = std::numeric_limits<double>::quiet_NaN();
    bool guard_tripped = false;  // E1 CP3: the measured-depth guard held
    double guard_depth = 0.0;
    // E2 Task 1 (B5's diagnostics only, empty / zero otherwise): the deepest pair and its distance gradient
    std::string pair;
    Eigen::Matrix<double, 9, 1> gradient = Eigen::Matrix<double, 9, 1>::Zero();
    Eigen::Matrix<double, 9, 1> kink = Eigen::Matrix<double, 9, 1>::Zero();  // forward minus backward slope
    // E2 Task 4b, the nearest-pair probe (CycleOutput::probe_*)
    std::string probe_link, probe_obstacle;
    double probe_distance = 0.0;
    bool probe_in_stage1 = false, probe_in_rows = false;
    int probe_dropped = 0;
    // E2 Task 7: the tracking model the cycle planned with, g_inf, g_0, sideslip k (CycleOutput::tracking)
    Eigen::Vector3d tracking = Eigen::Vector3d(1.0, 1.0, 0.0);
  };
  const Gate & last_gate() const { return last_gate_; }
  // The command B5 sent the plant in the last stepped cycle (zero before the first): E2's diagnostics.
  const mmm::Control & last_command() const { return last_command_; }
  // E2 Task 9 (T7): the last B5 cycle's timing and the B5 cycles stepped so far
  const mmm::CycleTiming & last_b5_timing() const { return last_b5_timing_; }
  long b5_cycles_stepped() const { return b5_cycles_stepped_; }
  // The first control of B5's plan in that cycle (before the output stage: rate band, boxes, breakaway boost; zero
  // without a plan): E2's diagnostics.
  const mmm::Control & last_planned() const { return last_planned_; }
  // E3 Task 1: the last B5 cycle's row trace (CycleOutput::row_trace, row_trace_x, row_trace_u; empty when untraced)
  const std::vector<mmm::RowTrace> & last_row_trace() const { return last_row_trace_; }
  const std::vector<mmm::State> & last_row_trace_x() const { return last_row_trace_x_; }
  const std::vector<mmm::Control> & last_row_trace_u() const { return last_row_trace_u_; }
  const mmm::World & world() const { return world_; }
  // Phase 5C Task 4 (design D3): what the worker policy hands F2. With inputs, every medium plan from now on is made
  // in a copy of the world with the reserved boxes as zero-velocity movers (fit_reservations: a strip the robot is
  // already in is left out; a stop box it is in is shrunk) and with the slow zones. B5, the stop check and the arm
  // hold keep the stepper's own world. The stepper refuses B5's command and sends the braking hold, as for a refusal
  // of the command guard (status Blocked), while the robot is inside a walking worker's strip (too late to stop
  // short of it, G3) and for kWorkerHoldS after; when it has reached the end of a plan that stops at a reserved box;
  // and, deep inside the clearance of a standing worker (G8) or within kWorkerHoldS of it, for every command that
  // would bring it closer to that worker or drive forward while the worker is still to be passed (the others pass:
  // a turn away, driving on from a worker level with the robot's side or behind it). Such a hold's arm stop is
  // checked with the workers' stop boxes in the world. nullopt (the default): as before.
  void set_worker_inputs(std::optional<WorkerPlanInputs> inputs);
  // The route B5 follows now (the given one, then each re-plan's).
  const mmm::Route & route() const { return active_; }
  // The cycles held because the robot was inside a walking worker's strip, over the stepper's life.
  long worker_hold_cycles() const { return worker_hold_cycles_; }
  bool last_worker_hold() const { return last_worker_hold_; }  // the last stepped cycle was such a hold

private:
  void finish();
  void account_safety(double t, bool goal_local);  // after each plant step
  // The executor's hold for this tick from the command sent last (starts the arm's ramp on the first held tick).
  mmm::CycleOutput holding_output(const mmm::CycleStatus status, const mmm::TrackingModel & model);
  void clear_cycle_diagnostics();

  struct Delivery
  {
    double at;
    std::vector<mmm::MediumSample> samples;
    double splice_s, stamp;
    uint64_t plan_id, route_id;
    std::optional<bool> feasible = true;  // the status is not infeasible; nullopt for stale_reused (E1)
  };
  mmm::Controller & b5_;
  MediumPlanner & medium_;
  mmm::MpcConfig b5_config_;
  mmm::PostureTargets posture_;
  mobile_manipulator_navigation::Pose2 goal_;
  mmm::ClosedLoopPlant & plant_;
  mmm::World world_;
  std::optional<WorkerPlanInputs> worker_inputs_;  // phase 5C Task 4
  long worker_hold_cycles_ = 0;
  bool last_worker_hold_ = false;
  bool backing_off_ = false;
  bool backoff_begun_ = false;  // a back-off's ticks run since the last step or hold
  std::string backoff_refusal_;
  double backoff_swung_ = 0.0;
  double backoff_swing_rate_ = 0.0;  // the swing's rate sent last (signed), 0 when the arm is not swinging
  int backoff_swing_side_ = 0;       // the side chosen for this back-off's swing (0: not yet)
  double backoff_swing_from_ = 0.0;  // the first joint when the back-off began
  bool backoff_swing_spent_ = false; // the swing was stopped for its limit: no further swing in this back-off
  Eigen::Vector2d backoff_way_from_ = Eigen::Vector2d::Zero();  // where the base last made a centimetre of way ...
  int backoff_way_ticks_ = 0;                                   // ... and the ticks it was commanded back since
  std::map<std::string, double> backoff_stood_;  // per reserved box: the distance to its worker when the back-off began
  double worker_hold_until_ = -std::numeric_limits<double>::infinity();
  // The command must not be sent: the robot is in a walking worker's strip (or was within kWorkerHoldS), or at the
  // end of a plan that stops at a reserved box, or deep inside a standing worker's clearance and `command` would
  // bring it closer or drive on past it.
  bool worker_hold(double t, const mmm::Control & command);
  // A medium plan that ends at a worker's reserved box (it goes no further because of it): where, and the direction
  // it arrives in. B5 reads the
  // end of a medium plan as "continue on the route" (MediumReference::beyond_samples), so a robot that inches past the
  // end of such a plan would drive on into a box only F2 knows: once it reaches the end of the plan it follows, the
  // stepper holds (checkpoint 1's finding). Per plan id until delivered; the one of the plan followed now.
  struct PlanStop
  {
    Eigen::Vector2d at, direction;
  };
  // The stop boxes the robot was deep inside within kWorkerHoldS, as last seen deep, and until when each counts (the
  // second review: a box that is not deep for a cycle must not release B5 at full command); the stop boxes as fitted
  // this cycle, for the world a worker hold's arm stop is checked in.
  std::map<std::string, std::pair<mmm::ObstacleBox, double>> deep_latched_;
  std::vector<mmm::ObstacleBox> hold_boxes_;
  std::map<uint64_t, PlanStop> worker_plan_stops_;
  void carry_plan_stop(uint64_t from, uint64_t to);  // a plan carried on under a new id keeps its stop
  std::optional<PlanStop> followed_stop_;
  ClosedLoopOptions o_;
  double dt_, medium_period_;
  Joints torque_limits_;
  mmm::CollisionModel clearance_;
  mmm::GeneratedStaticTorque statics_;
  mmm::MediumSwitch sw_;
  std::deque<Delivery> pending_;
  std::map<uint64_t, bool> infeasible_;  // plan_id -> published infeasible
  std::set<uint64_t> followed_infeasible_;
  SideTracker sides_;
  RunSafety safety_;
  mmm::Route active_;  // B5's Nav2 route: the given one, then each replan's
  double active_goal_s_;
  uint64_t route_id_ = 1;
  double next_medium_, next_update_;
  double goal_started_at_ = 0.0, absolute_deadline_ = std::numeric_limits<double>::quiet_NaN();
  bool holding_ = false;
  Joints hold_v0_ = Joints::Zero();  // the arm velocities sent when the hold started
  double hold_duration_s_ = 0.0, hold_elapsed_s_ = 0.0;
  bool hold_emergency_ = false;  // safe_arm_hold chose the emergency stop
  Joints hold_q0_ = Joints::Zero();  // the joints when the hold started (its stop's origin)
  mmm::TrackingModel last_model_{};  // the last B5 cycle's tracking model (the realistic arm hold's base braking)
  long k_ = 0;
  bool done_ = false, timed_out_ = false;
  mmm::CycleStatus last_status_ = mmm::CycleStatus::Holding;
  std::string last_fallback_;
  Gate last_gate_;
  mmm::Control last_command_ = mmm::Control::Zero();
  mmm::CycleTiming last_b5_timing_;
  long b5_cycles_stepped_ = 0;
  mmm::Control last_planned_ = mmm::Control::Zero();
  std::vector<mmm::RowTrace> last_row_trace_;
  std::vector<mmm::State> last_row_trace_x_;
  std::vector<mmm::Control> last_row_trace_u_;
  ClosedLoopResult r_;
};

// `b5` built for b5_config at o.b5_rate_hz (replay.hpp build_controller), `medium` the planner (its config's rate),
// `posture` B5's posture targets, `primitives` the robot's (true clearance). Starts the goal on both.
ClosedLoopResult run_closed_loop(mmm::Controller & b5, MediumPlanner & medium, const mmm::MpcConfig & b5_config,
                                 const mmm::PostureTargets & posture, const mmm::Route & route,
                                 const mobile_manipulator_navigation::Pose2 & goal, const mmm::State & start,
                                 const mmm::World & world, const std::vector<mobile_manipulator_geometry::Primitive> & primitives,
                                 const ClosedLoopOptions & options);

// The same on any plant (its state at the start is the run's start); the world gets the plant's movers every cycle.
ClosedLoopResult run_closed_loop(mmm::Controller & b5, MediumPlanner & medium, const mmm::MpcConfig & b5_config,
                                 const mmm::PostureTargets & posture, const mmm::Route & route,
                                 const mobile_manipulator_navigation::Pose2 & goal, mmm::ClosedLoopPlant & plant,
                                 mmm::World world, const std::vector<mobile_manipulator_geometry::Primitive> & primitives,
                                 const ClosedLoopOptions & options);
}  // namespace mobile_manipulator_medium
