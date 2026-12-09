// Spec 3 Task 4: the process-wide link between the bridge's plant and the arm's hardware plugin.
#include "mobile_manipulator_plant_ros/arm_link.hpp"

namespace mobile_manipulator_plant_ros
{
ArmLink & arm_link()
{
  static ArmLink link;
  return link;
}
}  // namespace mobile_manipulator_plant_ros
