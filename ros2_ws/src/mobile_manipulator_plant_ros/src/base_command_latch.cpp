// Spec 3 Task 2: the last /cmd_vel as the plant's base command, stamped at its receipt.
#include "mobile_manipulator_plant_ros/base_command_latch.hpp"

namespace mobile_manipulator_plant_ros
{
void BaseCommandLatch::receive(double v, double omega, double t_receipt)
{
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
