#pragma once
// The known collision world shared by MoveIt (B3) and the whole-body MPC: the boxes
// exported from Unity plus the scenario's unmapped obstacles. No ROS graph, no MoveIt.
#include <string>
#include <vector>

#include <Eigen/Core>

#include "mobile_manipulator_navigation/yaml_json.hpp"

namespace mobile_manipulator_navigation
{
// Box in the map frame: centre, full size along its own axes, and the orientation of those axes as fixed-axis
// roll, pitch, yaw (rad): R = Rz(yaw) Ry(pitch) Rx(roll), the box turned about its centre. A site's boxes and most
// scenario obstacles are upright (roll = pitch = 0); the campaign revision's tilted passages are not.
struct Box
{
  std::string name;
  Eigen::Vector3d center;
  Eigen::Vector3d size;
  double yaw = 0.0;
  double roll = 0.0, pitch = 0.0;
};

// Whether the box leaves the upright (roll or pitch set). Consumers keep their yaw-only arithmetic for upright
// boxes, so those boxes' numbers do not change.
bool tilted(const Box & box);

// The box's axes in the map frame. Upright: exactly AngleAxisd(yaw, UnitZ), as the planner's world computed it
// before roll and pitch existed (the consumers with their own yaw arithmetic keep it for an upright box); tilted:
// Rz(yaw) Ry(pitch) Rx(roll).
Eigen::Matrix3d rotation(const Box & box);

// The box's axis-aligned half size in the map frame: |R| size / 2.
Eigen::Vector3d half_extent(const Box & box);

// A scenarios.yaml obstacle {name, x, y, size_x, size_y, height[, z][, roll][, pitch][, yaw]}: before it is turned
// the box bottom is at `z` (default 0, on the ground), so center.z = z + height / 2; it turns about that centre.
Box scenario_box(const Json & obstacle);

// Boxes of a site's maps/<site>.boxes.yaml.
std::vector<Box> load_boxes(const std::string & yaml_path);

// The map boxes plus the scenario's obstacles (null scenario: map boxes only). Movers are
// excluded: they are not known in advance.
std::vector<Box> known_boxes(const std::string & boxes_file, const Json * scenario);
}  // namespace mobile_manipulator_navigation
