// Spec 3 Task 2: the last /cmd_vel as the plant's base command, stamped at its receipt.
#include "mobile_manipulator_plant_ros/base_command_latch.hpp"

#include <cmath>

namespace mobile_manipulator_plant_ros
{
void BaseCommandLatch::receive(double v, double omega, double t_receipt)
{
  // the whole-branch review, I6: a non-finite command is dropped (Unity's base controller ignored it), the previous one
  // and its stamp stay, so it never reaches MuJoCo
  if (!std::isfinite(v) || !std::isfinite(omega)) return;
  v_ = v;
  omega_ = omega;
  stamp_ = t_receipt;
}

mobile_manipulator_plant::PlantCommand BaseCommandLatch::command() const
{
  mobile_manipulator_plant::PlantCommand c;
  c.stamp = stamp_;
  c.v = v_;
  c.omega = omega_;
  return c;
}
}  // namespace mobile_manipulator_plant_ros
