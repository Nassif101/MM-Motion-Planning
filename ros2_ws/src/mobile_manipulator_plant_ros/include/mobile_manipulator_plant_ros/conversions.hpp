#pragma once
// The plant's state and scans in the messages Unity published to the ROS stack (spec 3, design 5.1): the same names,
// frames and layouts, so Nav2, MoveIt and the collision monitor see the plant as they saw Unity.

#include <array>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "mobile_manipulator_plant/lidar.hpp"
#include "mobile_manipulator_plant/types.hpp"

namespace mobile_manipulator_plant_ros
{
// Unity's /joint_states order (MobileManipulatorRosSetup.cs): the four wheels, then the arm.
extern const std::array<std::string, 10> kJointNames;

rosgraph_msgs::msg::Clock to_clock(double t);

// The base as Unity's GroundTruthBaseTfPublisher gave it: odom -> base_footprint, the twist in the base frame, a
// diagonal covariance of 1e-6 (ground truth; consumers that invert it stay finite).
nav_msgs::msg::Odometry to_odometry(const mobile_manipulator_plant::PlantState & s);
geometry_msgs::msg::TransformStamped to_base_transform(const mobile_manipulator_plant::PlantState & s);

// The wheel angles robot_state_publisher needs: the skid-steer wheel speeds of the measured twist, integrated. Order
// front left, front right, rear left, rear right; the left wheels turn at wheel_speeds' first component.
class WheelOdometer
{
public:
  WheelOdometer(double effective_track_m, double wheel_radius_m);
  void advance(double v, double omega, double dt);
  std::array<double, 4> angles() const { return angles_; }
  std::array<double, 4> speeds() const { return speeds_; }  // the last advance's wheel speeds (rad/s)

private:
  double track_, radius_;
  std::array<double, 4> angles_{}, speeds_{};
};

// Positions and velocities, as Unity's MobileManipulatorJointStatePublisher sent them (no efforts).
sensor_msgs::msg::JointState to_joint_state(double t, const std::array<double, 4> & wheels,
                                            const std::array<double, 4> & wheel_speeds,
                                            const mobile_manipulator_plant::Vec6 & q,
                                            const mobile_manipulator_plant::Vec6 & qd);

// UnitySensors' PointXYZI layout (y@0, z@4, x@8, intensity@12, FLOAT32, point_step 16), one slot per ray of the scan,
// rays without a hit all zeros as Unity wrote them, intensity 0, in livox_frame, stamped at the scan's end.
sensor_msgs::msg::PointCloud2 to_point_cloud(const mobile_manipulator_plant::PlantScan & scan);

struct MoverPose
{
  std::string name;
  double x = 0.0, y = 0.0, z = 0.0;
};
// Unity's /scenario/movers: box centres in the map frame, sorted by name.
geometry_msgs::msg::PoseArray to_movers(double t, std::vector<MoverPose> movers);

// Spec 3 Task 6: an arm stream as wholebody_mpc_node sends it to the JTC on /arm_controller/joint_trajectory: the arm
// joints in the plant's order, stamped 0 (the JTC starts it on receipt), each point's positions, velocities and time
// from the start.
trajectory_msgs::msg::JointTrajectory to_joint_trajectory(const mobile_manipulator_plant::ArmReference & stream,
                                                          const std::array<std::string, 6> & joints);
}  // namespace mobile_manipulator_plant_ros
