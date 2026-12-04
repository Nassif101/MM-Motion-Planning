#include "mobile_manipulator_mpc/stop_check.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>

#include "mobile_manipulator_mpc/model.hpp"

namespace mobile_manipulator_mpc
{
namespace
{
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNotWorse = 1e-6;  // a sweep this close to the present clearance does not reduce it

// One obstacle over the sweep: its distance now, its smallest, its last, and the robot link at the smallest.
struct Trace
{
  double present = kInf, smallest = kInf, last = kInf;
  bool at_present = false;  // it existed at the present state
  std::string link;
};
}  // namespace

StopCheck::StopCheck(const CollisionModel & collision, StopCheckConfig config) : collision_(collision), config_(config)
{
  if (!(config_.delay_s >= 0.0) || !(config_.base_decel > 0.0) || !(config_.yaw_decel > 0.0) ||
      !(config_.arm_decel.array() > 0.0).all() || !(config_.margin_m >= 0.0) || !(config_.step_s > 0.0) ||
      !(config_.reach_m > 0.0) || !(config_.max_sample_travel_m > 0.0) || !(config_.lever_m > 0.0) ||
      !(config_.retreat_m >= 0.0) || !(config_.arm_hold_min_s >= 0.0))
    throw std::invalid_argument("StopCheck: delay, margin, retreat, hold >= 0; decelerations, step, reach, travel, lever > 0");
}

StopCheck::Verdict StopCheck::sweep(const State & x, const Control & start, const World & world, double now) const
{
  Eigen::Matrix<double, kNu, 1> decel;
  decel << config_.base_decel, config_.yaw_decel, config_.arm_decel;

  // the known and perceived boxes the sweep can reach: within the robot's reach plus the base's travel
  const double v = std::abs(start(0));
  const double radius = config_.reach_m + v * config_.delay_s + v * v / (2.0 * config_.base_decel);
  std::vector<ObstacleBox> statics;
  const auto & boxes = world.statics();
  const auto & bounds = world.static_bounds();
  for (std::size_t i = 0; i < boxes.size(); ++i) {
    if (bounds[i].lo.x() > x(0) + radius || bounds[i].hi.x() < x(0) - radius || bounds[i].lo.y() > x(1) + radius ||
        bounds[i].hi.y() < x(1) - radius)
      continue;
    statics.push_back(boxes[i]);
  }

  std::map<std::string, Trace> traces;  // by obstacle name; "floor" and "self" beside the world's
  const auto note = [&](const std::string & name, double distance, const std::string & link, bool present) {
    Trace & trace = traces[name];
    if (present) {
      trace.present = distance;
      trace.at_present = true;
    }
    if (distance < trace.smallest) {
      trace.smallest = distance;
      trace.link = link;
    }
    trace.last = distance;
  };
  const auto look = [&](const State & at, double t, bool present) {
    std::vector<ObstacleBox> obstacles = statics;
    for (auto & mover : world.movers_at(t, now)) obstacles.push_back(std::move(mover));
    for (const NearestPair & pair : collision_.nearest_each(at, obstacles)) note(pair.obstacle, pair.distance, pair.link, present);
    const double floor = collision_.floor_distance(at);
    if (std::isfinite(floor)) note("floor", floor, "panel", present);
    if (const auto self = collision_.nearest_self(at)) note("self", self->distance, self->obstacle, present);
  };
  // a time step short enough that no point of the robot travels more than max_sample_travel_m at velocities u
  const auto step_for = [&](const Control & u) {
    const double speed = std::abs(u(0)) + (std::abs(u(1)) + u.tail<6>().cwiseAbs().sum()) * config_.lever_m;
    return speed > 0.0 ? std::min(config_.step_s, config_.max_sample_travel_m / speed) : config_.step_s;
  };

  State at = x;
  Control u = start;
  const bool moves = (start.array() != 0.0).any();
  double t = 0.0;
  look(at, t, true);
  // the command acts for the delay
  while (t < config_.delay_s - 1e-12) {
    const double dt = std::min(step_for(u), config_.delay_s - t);
    at = discrete_step(at, u, dt, config_.tracking).x_next;
    t += dt;
    look(at, t, false);
  }
  // then every axis brakes to rest: the base's axes at their limits, the arm's joints together as B5's hold stops them
  // (each at the constant deceleration that stops it within the same T)
  if (!u.tail<6>().isZero()) {
    double hold = config_.arm_hold_min_s;
    for (int j = 0; j < 6; ++j) hold = std::max(hold, std::abs(u(2 + j)) / config_.arm_decel(j));
    for (int j = 0; j < 6; ++j) decel(2 + j) = std::max(std::abs(u(2 + j)) / hold, 1e-9);
  }
  while ((u.array() != 0.0).any()) {
    const double dt = step_for(u);
    Control mean;
    for (int i = 0; i < kNu; ++i) {
      const double speed = std::abs(u(i)), drop = decel(i) * dt;
      // the axis's mean velocity over the step: it travels speed^2 / (2 a) when it comes to rest within it
      const double travelled = speed > drop ? (speed - drop / 2.0) * dt : speed * speed / (2.0 * decel(i));
      mean(i) = std::copysign(travelled / dt, u(i));
      u(i) = speed > drop ? std::copysign(speed - drop, u(i)) : 0.0;
    }
    at = discrete_step(at, mean, dt, config_.tracking).x_next;
    t += dt;
    look(at, t, false);
  }

  Verdict verdict;
  verdict.duration = t;
  verdict.min_distance = kInf;
  double worst = kInf;  // of the failing obstacles: the one deepest below what it must keep
  for (const auto & [name, trace] : traces) {
    if (trace.at_present && trace.present < 0.0) verdict.intrusion = true;
    bool passes;
    if (trace.smallest >= config_.margin_m) {
      passes = true;
    } else if (trace.at_present && trace.present < config_.margin_m) {
      // already inside the margin: never closer than now, and a moving sweep ends farther away
      passes = trace.smallest >= trace.present - kNotWorse && (!moves || trace.last >= trace.present + config_.retreat_m);
    } else {
      passes = false;  // it would enter the margin
    }
    if (!passes) {
      verdict.clear = false;
      if (trace.smallest < worst) {
        worst = trace.smallest;
        verdict.link = trace.link;
        verdict.obstacle = name;
        verdict.min_distance = trace.smallest;
      }
    } else if (verdict.clear && trace.smallest < verdict.min_distance) {
      verdict.link = trace.link;
      verdict.obstacle = name;
      verdict.min_distance = trace.smallest;
    }
  }
  return verdict;
}

StopCheckResult StopCheck::check(const State & x, const Control & command, const Control & executed, const World & world,
                                 double now) const
{
  StopCheckResult result;
  if (!x.allFinite() || !command.allFinite() || !executed.allFinite() || !std::isfinite(now)) {
    result.ok = false;
    result.reason = "invalid";
    return result;
  }
  // per axis the larger of the two in magnitude; where they oppose, the motion the robot has (it must stop first) and,
  // in a second sweep, the commanded one (the robot follows it once the first has stopped): both must pass
  Control start, reversed;
  bool opposes = false;
  for (int i = 0; i < kNu; ++i) {
    const bool opposite = command(i) * executed(i) < 0.0;
    opposes |= opposite;
    start(i) = opposite || std::abs(executed(i)) > std::abs(command(i)) ? executed(i) : command(i);
    reversed(i) = opposite ? command(i) : start(i);
  }
  Verdict proposed = sweep(x, start, world, now);
  if (opposes && proposed.clear) {
    const Verdict other = sweep(x, reversed, world, now);
    if (!other.clear || other.min_distance < proposed.min_distance) proposed = other;
  }
  result.ok = proposed.clear;
  result.link = proposed.link;
  result.obstacle = proposed.obstacle;
  result.min_distance_m = proposed.min_distance;
  result.stop_time_s = proposed.duration;
  if (proposed.intrusion) {
    result.incident = true;
    result.reason = "intrusion";
  } else if (!result.ok) {
    // would refusing the command be enough? the hold brakes from the executed velocities, after the same delay
    const bool room = sweep(x, executed, world, now).clear;
    result.incident = !room;
    result.reason = room ? "would_collide" : "no_stopping_room";
  }
  return result;
}

StopCheckConfig stop_check_config(const MpcConfig & config, const Limits & limits, double control_period_s,
                                  double command_delay_s)
{
  if (!(control_period_s > 0.0) || !(command_delay_s >= 0.0))
    throw std::invalid_argument("stop_check_config: a positive control period and a delay >= 0");
  StopCheckConfig bounds;
  bounds.delay_s = control_period_s + command_delay_s;
  bounds.base_decel = limits.decel;
  bounds.yaw_decel = limits.yaw_decel;
  bounds.arm_decel = limits.qdd_max;
  bounds.tracking = config.tracking;
  return bounds;
}
}  // namespace mobile_manipulator_mpc
