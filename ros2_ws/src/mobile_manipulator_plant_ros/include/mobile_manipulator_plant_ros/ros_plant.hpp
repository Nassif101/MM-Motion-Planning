#pragma once
// Spec 3 Task 6 (design 5.4): the session's plant through ROS, on the plant bridge. The same session code as in process
// (F2, B5, the router, perception, the worker policy, the stop check) runs against the bridge's topics:
//   in:  /odom and /joint_states (the state; their stamps are the session's time, counted from the reset), /clock (how
//        late a step is called), /livox/lidar (scans, each one cast batch at its stamp, with the robot state at that
//        stamp), /scenario/movers (the movers' true positions at their own stamps, for the given condition);
//   out: /cmd_vel (the base command, straight to the bridge: no collision monitor, as in process, where the session runs
//        its own stop check) and /arm_controller/joint_trajectory (the arm stream, from the same ArmCommandPath that
//        models wholebody_mpc_node's stream in process).
// step() publishes the command, then waits for the state at the step's end (std::runtime_error when it does not come
// within the wall timeout, the bridge being gone, or when ROS shuts down). There is no ground truth here: the bridge
// records it. The subscriptions run on the plant's own callback group and thread, joined before it is destroyed.
#include <atomic>
#include <condition_variable>
#include <deque>
#include <thread>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "mobile_manipulator_campaign/arm_command_path.hpp"
#include "mobile_manipulator_campaign/session_plant.hpp"
#include "mobile_manipulator_plant_ros/spin_thread.hpp"

namespace mobile_manipulator_plant_ros
{
class RosPlant : public mobile_manipulator_campaign::SessionPlant
{
public:
  struct Timing
  {
    long steps = 0, late_steps = 0;  // late: sim time was already past the step's end when it was called
    double max_late_s = 0.0;
    // how far sim time had run past the step's start when the session called it (its compute in sim time; read from
    // /clock, so in steps of its 10 ms: a smaller lag shows as 0)
    double max_entry_lag_s = 0.0, sum_entry_lag_s = 0.0;
  };
  // `timing` (optional) outlives the plant: the framework node writes it after the run.
  RosPlant(rclcpp::Node::SharedPtr node, mobile_manipulator_plant::RobotProfile profile, double wall_timeout_s = 10.0,
           std::shared_ptr<Timing> timing = nullptr);
  ~RosPlant() override;

  // ClosedLoopPlant
  const mobile_manipulator_mpc::State & state() const override { return x_; }
  const mobile_manipulator_mpc::Control & executed() const override { return executed_; }
  bool at_rest() const override;
  void step(const mobile_manipulator_mpc::Control & command, const mobile_manipulator_mpc::CycleOutput & cycle, double t,
            double dt) override;
  void update_world(mobile_manipulator_mpc::World & world, double t) override;
  std::optional<Eigen::Matrix<double, 6, 1>> previous_arm_velocity() const override;

  // SessionPlant
  void configure_arm_path(const mobile_manipulator_mpc::Limits & limits, const mobile_manipulator_mpc::MpcConfig & config,
                          const std::vector<mobile_manipulator_geometry::Primitive> & primitives) override;
  // Waits for the first /clock, /odom and /joint_states; the session's time starts here. Warns when the robot stands
  // more than 0.01 m from `start` (the bridge builds the cell from the same seed).
  void reset(const mobile_manipulator_plant::ScenarioSetup & scenario, const mobile_manipulator_mpc::State & start,
             uint64_t seed) override;
  void set_feed_movers(bool feed) override { feed_movers_ = feed; }
  void set_movers_yield(bool yield) override;
  void enable_lidar() override { lidar_.store(true); }
  void set_perception_feed(mobile_manipulator_campaign::PerceptionFeed * feed) override { perception_feed_ = feed; }
  const mobile_manipulator_plant::PlantState & true_state() const override { return truth_state_; }
  const mobile_manipulator_plant::GroundTruth & truth() const override { return no_truth_; }
  double run_min_self_clearance_m() const override { return std::numeric_limits<double>::infinity(); }
  long substep_contacts() const override { return 0; }
  std::optional<mobile_manipulator_plant::PlantScan> scan() override;
  const mobile_manipulator_plant::RobotProfile & profile() const override { return profile_; }
  std::vector<std::pair<std::string, Eigen::Vector2d>> mover_positions() const override;
  std::vector<mobile_manipulator_plant::Plant::MoverStatus> mover_status() const override;
  // one per mover in mover_status()'s order, the distances infinite (no ground truth over ROS)
  std::vector<mobile_manipulator_plant::MoverClearance> mover_clearances() const override;
  std::vector<std::pair<std::string, int>> mover_geoms() const override;
  int scenario_geom(const std::string &) const override { return -1; }
  std::vector<mobile_manipulator_plant::Plant::BodyPose> reserved_positions() const override { return {}; }
  void move_body(const std::string & name, const Eigen::Vector3d & center, double yaw) override;
  double last_step_wall_s() const override { return 0.0; }
  std::string site_checksum() const override { return ""; }

private:
  void refresh();  // the state from the latest /odom and /joint_states, the session's time their stamp
  bool state_reached(double until) const;  // under mutex_: /odom and /joint_states stamped at `until` or later
  bool stopping() const;                   // under mutex_: the context shut down (or is shutting down)
  struct MoverSample
  {
    double stamp = 0.0;  // absolute
    std::vector<std::pair<std::string, Eigen::Vector2d>> positions;
  };
  MoverSample movers_snapshot() const;  // the names, positions and stamp of one sample, read together
  std::optional<mobile_manipulator_plant::PlantScan> to_scan(const sensor_msgs::msg::PointCloud2 & cloud);

  rclcpp::Node::SharedPtr node_;
  mobile_manipulator_plant::RobotProfile profile_;
  double wall_timeout_s_;
  std::shared_ptr<Timing> timing_;
  std::unique_ptr<mobile_manipulator_campaign::ArmCommandPath> path_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  mutable std::mutex mutex_;  // everything the callbacks write
  std::condition_variable clock_cv_;
  std::optional<double> clock_;
  std::optional<nav_msgs::msg::Odometry> odom_;
  std::optional<sensor_msgs::msg::JointState> joints_;
  std::deque<nav_msgs::msg::Odometry> odom_history_;        // the last second, for a scan's robot state
  std::deque<sensor_msgs::msg::JointState> joints_history_;
  std::deque<sensor_msgs::msg::PointCloud2> clouds_;
  std::vector<Eigen::Vector3d> mover_poses_;
  double mover_stamp_ = -std::numeric_limits<double>::infinity();  // the movers' sample time (absolute)
  double last_scan_stamp_ = -std::numeric_limits<double>::infinity();
  uint32_t scan_seq_ = 0;
  bool shutting_down_ = false;

  double t0_ = 0.0;  // the clock at reset: the session's time is the clock minus this
  std::atomic<bool> lidar_{false};
  bool feed_movers_ = true;
  mobile_manipulator_campaign::PerceptionFeed * perception_feed_ = nullptr;
  mobile_manipulator_plant::ScenarioSetup scenario_;
  std::vector<std::string> mover_names_;  // sorted, as /scenario/movers orders them (under mutex_)
  mobile_manipulator_mpc::State measured_ = mobile_manipulator_mpc::State::Zero();
  mobile_manipulator_mpc::State x_ = mobile_manipulator_mpc::State::Zero();
  mobile_manipulator_mpc::Control executed_ = mobile_manipulator_mpc::Control::Zero();
  mobile_manipulator_plant::PlantState truth_state_;
  mobile_manipulator_plant::GroundTruth no_truth_;
  mobile_manipulator_plant::ArmReference last_arm_;
  const mobile_manipulator_mpc::World * world_ = nullptr;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr arm_pub_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr movers_sub_;
  rclcpp::OnShutdownCallbackHandle shutdown_handle_;
  // the subscriptions' own group and thread (declared last; the destructor joins the thread first)
  rclcpp::CallbackGroup::SharedPtr group_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::unique_ptr<SpinThread> spin_;
};
}  // namespace mobile_manipulator_plant_ros
