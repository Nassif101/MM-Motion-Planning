// Spec 3 Task 2: the plant bridge's executable. Parameters: cell, seed (1), real_time_factor (1.0), clock_hz (100),
// run_dir, arm_control (false). The bridge is the clock: its own node runs on wall time.
#include <rclcpp/rclcpp.hpp>

#include "mobile_manipulator_plant_ros/bridge.hpp"
#include "mobile_manipulator_plant_ros/spin_thread.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("plant_bridge");
  mobile_manipulator_plant_ros::BridgeConfig config;
  config.cell = node->declare_parameter<std::string>("cell", "");
  config.seed = static_cast<uint64_t>(node->declare_parameter<int64_t>("seed", 1));
  config.real_time_factor = node->declare_parameter<double>("real_time_factor", 1.0);
  config.clock_hz = node->declare_parameter<double>("clock_hz", 100.0);
  config.run_dir = node->declare_parameter<std::string>("run_dir", "/tmp/plant_bridge");
  config.arm_control = node->declare_parameter<bool>("arm_control", false);
  int status = 0;
  try {
    // the bridge outlives the spin thread; an exception from run() stops the thread, then the bridge writes its
    // ground truth unfinished, then the catch below logs it
    mobile_manipulator_plant_ros::PlantBridge bridge(node, config);
    mobile_manipulator_plant_ros::SpinThread spin(node);
    RCLCPP_INFO(node->get_logger(), "plant_bridge: %s, seed %lu, real-time factor %.3f", config.cell.c_str(),
                static_cast<unsigned long>(config.seed), config.real_time_factor);
    bridge.run();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "plant_bridge: %s", e.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
