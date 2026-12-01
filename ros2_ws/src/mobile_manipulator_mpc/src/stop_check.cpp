#include "mobile_manipulator_mpc/stop_check.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "mobile_manipulator_mpc/model.hpp"

namespace mobile_manipulator_mpc
{
namespace
{
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNotWorse = 1e-6;  // a sweep this close to the present clearance does not reduce it
}  // namespace

StopCheck::StopCheck(const CollisionModel & collision, StopCheckConfig config) : collision_(collision), config_(config)
{
  if (!(config_.delay_s >= 0.0) || !(config_.base_decel > 0.0) || !(config_.yaw_decel > 0.0) ||
      !(config_.arm_decel.array() > 0.0).all() || !(config_.margin_m >= 0.0) || !(config_.step_s > 0.0) ||
      !(config_.reach_m > 0.0))
    throw std::invalid_argument("StopCheck: delay >= 0, decelerations, step and reach > 0, margin >= 0");
}

StopCheck::Sweep StopCheck::sweep(const State & x, const Control & start, const World & world, double now) const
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

  Sweep out{kInf, kInf, 0.0, "", ""};
  const auto look = [&](const State & at, double t) {
    std::vector<ObstacleBox> obstacles = statics;
    for (auto & mover : world.movers_at(t, now)) obstacles.push_back(std::move(mover));
    const auto nearest = collision_.nearest(at, obstacles);
    const double distance = nearest ? nearest->distance : kInf;
    if (t == 0.0) out.present_distance = distance;
    if (nearest && distance < out.min_distance) {
      out.min_distance = distance;
      out.link = nearest->link;
      out.obstacle = nearest->obstacle;
    }
  };

  State at = x;
  Control u = start;
  double t = 0.0;
  look(at, t);
  // the command acts for the delay
  while (t < config_.delay_s - 1e-12) {
    const double dt = std::min(config_.step_s, config_.delay_s - t);
    at = discrete_step(at, u, dt).x_next;
    t += dt;
    look(at, t);
  }
  // then every axis brakes at its limit to rest
  while ((u.array() != 0.0).any()) {
    const double dt = config_.step_s;
    Control mean;
    for (int i = 0; i < kNu; ++i) {
      const double speed = std::abs(u(i)), drop = decel(i) * dt;
      // the axis's mean velocity over the step: it travels speed^2 / (2 a) when it comes to rest within it
      const double travelled = speed > drop ? (speed - drop / 2.0) * dt : speed * speed / (2.0 * decel(i));
      mean(i) = std::copysign(travelled / dt, u(i));
      u(i) = speed > drop ? std::copysign(speed - drop, u(i)) : 0.0;
    }
    at = discrete_step(at, mean, dt).x_next;
    t += dt;
    look(at, t);
  }
  out.duration = t;
  return out;
}

StopCheckResult StopCheck::check(const State & x, const Control & command, const Control & executed, const World & world,
                                 double now) const
{
  Control start;
  for (int i = 0; i < kNu; ++i) start(i) = std::abs(command(i)) >= std::abs(executed(i)) ? command(i) : executed(i);
  const Sweep proposed = sweep(x, start, world, now);
  const auto keeps_clear = [&](const Sweep & s) {
    return s.min_distance >= config_.margin_m || s.min_distance >= s.present_distance - kNotWorse;
  };
  StopCheckResult result;
  result.ok = keeps_clear(proposed);
  result.link = proposed.link;
  result.obstacle = proposed.obstacle;
  result.min_distance_m = proposed.min_distance;
  result.stop_time_s = proposed.duration;
  if (proposed.present_distance < 0.0) {
    result.incident = true;
    result.reason = "intrusion";
  } else if (!result.ok) {
    // would refusing the command be enough? the hold brakes from the executed velocities, after the same delay
    const bool room = keeps_clear(sweep(x, executed, world, now));
    result.incident = !room;
    result.reason = room ? "would_collide" : "no_stopping_room";
  }
  return result;
}

StopCheckConfig stop_check_config(const MpcConfig & config, const Limits & limits)
{
  StopCheckConfig bounds;
  bounds.delay_s = config.dt + std::max(config.tracking.base_delay_s, config.tracking.arm_delay_s);
  bounds.base_decel = limits.decel;
  bounds.yaw_decel = limits.yaw_decel;
  bounds.arm_decel = limits.qdd_max;
  return bounds;
}
}  // namespace mobile_manipulator_mpc
