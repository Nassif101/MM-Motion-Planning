#pragma once
// Spec 3 Task 2: the bridge's pacing. Sim time runs at a set real-time factor against the wall clock; when the wall
// clock is already past a step's due time (the stack fell behind), the step goes at once and the lag is recorded, so
// a slow run is visible instead of hidden. Sim time itself never goes back.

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
  // Sim time over the wall time since the start (0 before any wall time has passed).
  double achieved_factor(double sim_t) const;

private:
  double factor_;
  std::function<double()> wall_now_;
  std::function<void(double)> sleep_until_;
  double start_ = 0.0, max_lag_s_ = 0.0;
};
}  // namespace mobile_manipulator_plant_ros
