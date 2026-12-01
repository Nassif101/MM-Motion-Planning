#pragma once
// The self-filter (plan Task 2): the robot's and the carried panel's own lidar returns are removed geometrically,
// from the collision primitives posed at each acquisition batch's measured configuration (the base pose and the joint
// encoders at that batch's time). No simulator hit classes.
#include <array>
#include <memory>
#include <string>
#include <vector>

#include "mobile_manipulator_geometry/footprint_projection.hpp"
#include "mobile_manipulator_geometry/robot_model.hpp"
#include "mobile_manipulator_perception/types.hpp"

namespace mobile_manipulator_perception
{
class SelfFilter
{
public:
  // `primitives`: mobile_manipulator_geometry::load_primitives (the payload box included when carried);
  // `kinematics`: the same URDF and payload; `joint_names`: the arm joints in RobotConfiguration::q's order.
  SelfFilter(std::vector<mobile_manipulator_geometry::Primitive> primitives,
             std::shared_ptr<const mobile_manipulator_geometry::FootprintProjector> kinematics,
             std::array<std::string, 6> joint_names, double tolerance_m);
  // Removes the points inside any primitive, grown by the tolerance, posed at the point's batch configuration
  // (`points.batch` indexes `observation.batches`); returns the count removed. std::invalid_argument when a point's
  // batch index is outside the observation.
  std::size_t apply(const mobile_manipulator_routing::LidarObservation & observation, ScanPoints & points) const;

private:
  std::vector<mobile_manipulator_geometry::Primitive> primitives_;
  std::shared_ptr<const mobile_manipulator_geometry::FootprintProjector> kinematics_;
  std::array<std::string, 6> joint_names_;
  double tolerance_;
  std::vector<std::string> links_;        // the primitives' distinct links
  std::vector<std::size_t> link_of_;      // per primitive: its link's index in links_
  std::vector<double> radius_;            // per primitive: its bounding sphere's radius, the tolerance included
};
}  // namespace mobile_manipulator_perception
