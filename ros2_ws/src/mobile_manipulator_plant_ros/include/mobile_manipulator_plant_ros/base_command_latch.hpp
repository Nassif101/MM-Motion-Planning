#pragma once
// Spec 3 Task 2: the last /cmd_vel as the plant's base command. It keeps the sim time it arrived at as its stamp, so
// the plant's command watchdog (Unity's) ages it from there and stops the base when commands stop coming.

#include "mobile_manipulator_plant/types.hpp"

namespace mobile_manipulator_plant_ros
{
class BaseCommandLatch
{
public:
  void receive(double v, double omega, double t_receipt);  // a non-finite v or omega is ignored
  // The latest command (stamp 0, zero twist before any): the arm part empty.
  mobile_manipulator_plant::PlantCommand command() const;

private:
  double v_ = 0.0, omega_ = 0.0, stamp_ = 0.0;
};
}  // namespace mobile_manipulator_plant_ros
