#pragma once
// Spec 3 Task 2: the bridge's pacing. Sim time runs at a set real-time factor against the wall clock; when the wall
// clock is already past a step's due time (the stack fell behind), the step goes at once and the lag is recorded, so
// a slow run is visible instead of hidden. A step more than kLateS late counts as late; one more than kStallS late is a
// stall, after which the schedule restarts from now rather than sprinting sim time to catch up (the review of Tasks
// 1-3, I3: a sprint gives Nav2 less wall time per sim second and hides the stall from the achieved factor). Sim time
// itself never goes back.

#include <functional>

namespace mobile_manipulator_plant_ros
{
class Pacer
{
public:
  // `wall_now`: the wall clock in seconds; `sleep_until`: blocks until that wall time. The pacing starts at the wall
  // time of construction.
  Pacer(double real_time_factor, std::function<double()> wall_now, std::function<void(double)> sleep_until);
  // Returns once the wall clock reaches the start + sim_t / real_time_factor.
  void wait_for(double sim_t);
  double max_lag_s() const { return max_lag_s_; }
  long steps() const { return steps_; }
  long late_steps() const { return late_steps_; }
  long stalls() const { return stalls_; }
  static constexpr double kLateS = 0.02, kStallS = 0.1;
  // Sim time over the wall time since the start (0 before any wall time has passed).
  double achieved_factor(double sim_t) const;

private:
  double factor_;
  std::function<double()> wall_now_;
  std::function<void(double)> sleep_until_;
  double origin_ = 0.0, start_ = 0.0, max_lag_s_ = 0.0;  // origin_: the wall time of construction
  long steps_ = 0, late_steps_ = 0, stalls_ = 0;
};
}  // namespace mobile_manipulator_plant_ros
