#pragma once
// The whole-body stop check (perception design "Stop check"; plan 2026-12-01 Task 6): one check outside the
// optimizer, in front of every command. It asks whether the robot, its arm and the carried panel can still come to
// rest clear of the world if the proposed command is sent now: the command acts for the delay (the cycle until the
// next check plus the command's transport delay), then every axis brakes at its limit. Each step of that sweep is
// checked with the collision model's exact distances against the known boxes, the perceived boxes and the movers and
// tracks predicted to the step's time. It replaces a base-only command guard and a separate 3D safety check.
#include <string>

#include "mobile_manipulator_mpc/collision.hpp"
#include "mobile_manipulator_mpc/formulation.hpp"
#include "mobile_manipulator_mpc/world.hpp"

namespace mobile_manipulator_mpc
{
struct StopCheckConfig
{
  double delay_s = 0.05;       // the command acts this long before braking can begin
  double base_decel = 0.5;     // m/s^2
  double yaw_decel = 1.0;      // rad/s^2
  Eigen::Matrix<double, 6, 1> arm_decel = Eigen::Matrix<double, 6, 1>::Constant(1.0);  // rad/s^2 per joint
  double margin_m = 0.01;      // the sweep must keep this clearance
  double step_s = 0.04;        // the sweep's time step
  double reach_m = 2.5;        // obstacles farther than this plus the sweep's travel from the base are left out
};

struct StopCheckResult
{
  bool ok = true;         // the command may be sent
  bool incident = false;  // an intrusion at the present state, or no stopping room even braking now
  std::string reason;     // empty when ok and no incident; "would_collide", "no_stopping_room", "intrusion"
  std::string link, obstacle;  // the closest pair of the sweep (empty without an obstacle in reach)
  double min_distance_m = 0.0;  // over the sweep; +infinity without an obstacle in reach
  double stop_time_s = 0.0;     // the sweep's length
};

class StopCheck
{
public:
  StopCheck(const CollisionModel & collision, StopCheckConfig config);
  // `x`: the measured state; `command`: the proposed command; `executed`: the velocities the robot has now (per
  // axis the sweep starts from the larger of the two in magnitude: a robot already moving faster than the command
  // needs its own stopping room). A command passes when the sweep keeps margin_m, or when it does not reduce the
  // present clearance (a retreat from an obstacle already inside the margin stays possible).
  StopCheckResult check(const State & x, const Control & command, const Control & executed, const World & world,
                        double now) const;
  const StopCheckConfig & config() const { return config_; }

private:
  struct Sweep
  {
    double min_distance;
    double present_distance;
    double duration;
    std::string link, obstacle;
  };
  Sweep sweep(const State & x, const Control & start, const World & world, double now) const;
  CollisionModel collision_;
  StopCheckConfig config_;
};

// The check's bounds from the active profile: the delay is one control period plus the larger command delay of the
// tracking model; the decelerations are the operating envelope's.
StopCheckConfig stop_check_config(const MpcConfig & config, const Limits & limits);
}  // namespace mobile_manipulator_mpc
