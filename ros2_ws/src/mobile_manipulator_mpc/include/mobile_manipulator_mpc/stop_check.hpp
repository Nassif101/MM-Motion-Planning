#pragma once
// The whole-body stop check (perception design "Stop check"; plan 2026-12-01 Task 6; revised after the Task 6a
// review): one check outside the optimizer, in front of every command. It asks whether the robot, its arm and the
// carried panel can still come to rest clear of the world if the proposed command is sent now: the command acts for
// the delay (the control period until the next check plus the command's transport delay), then every axis brakes at
// its limit. The sweep follows B5's own base model (the tracking model's turn map) and is sampled so that no point of
// the robot travels more than max_sample_travel_m between samples. At every sample each obstacle's own distance is
// taken with the collision model's exact distances: the known and perceived boxes within reach, the movers and tracks
// predicted to the sample's time, the floor and the robot itself (the panel against its own links). It replaces a
// base-only command guard and a separate 3D safety check.
#include <string>

#include "mobile_manipulator_mpc/collision.hpp"
#include "mobile_manipulator_mpc/formulation.hpp"
#include "mobile_manipulator_mpc/tracking_model.hpp"
#include "mobile_manipulator_mpc/world.hpp"

namespace mobile_manipulator_mpc
{
struct StopCheckConfig
{
  double delay_s = 0.05;       // the command acts this long before braking can begin
  double base_decel = 0.5;     // m/s^2
  double yaw_decel = 1.0;      // rad/s^2
  Eigen::Matrix<double, 6, 1> arm_decel = Eigen::Matrix<double, 6, 1>::Constant(1.0);  // rad/s^2 per joint
  // The arm stops as B5's hold stops it (safe_arm_hold): all joints together over T = max(arm_hold_min_s, the
  // largest |v_j| / arm_decel_j), each at constant deceleration (a joint travels v T / 2). The slowest stop the hold
  // chooses; its faster variants travel less.
  double arm_hold_min_s = 0.5;  // kArmHoldMinS
  double margin_m = 0.01;      // the sweep must keep this clearance to every obstacle
  double step_s = 0.04;        // the sweep's longest time step
  double reach_m = 2.5;        // boxes farther than this plus the sweep's travel from the base are left out
  // No point of the robot moves farther than this between two samples: the step shrinks with the speed, a point's
  // speed bounded by |v| + (|omega| + the joint speeds' sum) x lever_m.
  double max_sample_travel_m = 0.02;
  double lever_m = 1.6;        // the farthest point of the robot and the panel from the base frame's origin
  // Inside the margin a moving sweep must end at least this much farther from the obstacle than it began.
  double retreat_m = 0.001;
  TrackingModel tracking;      // the base's map from command to motion (B5's own; identity: the unicycle)
};

struct StopCheckResult
{
  bool ok = true;         // the command may be sent
  bool incident = false;  // an intrusion at the present state, or no stopping room even braking now
  // empty when ok and no incident; "would_collide", "no_stopping_room", "intrusion", "invalid" (a value not finite)
  std::string reason;
  std::string link, obstacle;   // the pair that fails the check, else the closest pair of the sweep
  double min_distance_m = 0.0;  // that pair's smallest distance over the sweep; +infinity without an obstacle in reach
  double stop_time_s = 0.0;     // the sweep's length
};

class StopCheck
{
public:
  StopCheck(const CollisionModel & collision, StopCheckConfig config);
  // `x`: the measured state; `command`: the proposed command; `executed`: the velocities the robot has now. Per axis
  // the sweep starts from the larger of the two in magnitude; on an axis where they point opposite ways both are swept
  // (the executed motion, which must stop first, and the commanded one) and both must pass. Every obstacle is judged on its own distance: the sweep must
  // keep margin_m to it; to an obstacle already inside the margin it must never come closer than it is now and, if
  // it moves at all, end at least retreat_m farther away (standing still and retreating stay possible, sliding along
  // it does not). A value that is not finite fails the check.
  StopCheckResult check(const State & x, const Control & command, const Control & executed, const World & world,
                        double now) const;
  const StopCheckConfig & config() const { return config_; }

private:
  struct Verdict
  {
    bool clear = true;       // every obstacle passes
    bool intrusion = false;  // some obstacle is penetrated at the present state
    std::string link, obstacle;
    double min_distance = 0.0;
    double duration = 0.0;
  };
  Verdict sweep(const State & x, const Control & start, const World & world, double now) const;
  CollisionModel collision_;
  StopCheckConfig config_;
};

// The check's bounds from the active profile: the delay is the control period plus the command's transport delay
// (the larger of the base's and the arm's in the plant profile); the decelerations are the operating envelope's;
// the base's map is the MPC configuration's tracking model. std::invalid_argument for a period that is not positive
// or a negative delay.
StopCheckConfig stop_check_config(const MpcConfig & config, const Limits & limits, double control_period_s,
                                  double command_delay_s);
}  // namespace mobile_manipulator_mpc
