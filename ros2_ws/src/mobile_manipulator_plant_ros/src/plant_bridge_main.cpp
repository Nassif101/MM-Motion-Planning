// Spec 3 Task 2: the plant bridge's executable. Parameters: cell, seed (1), real_time_factor (1.0), clock_hz (100),
// run_dir, arm_control (false). The bridge is the clock: its own node runs on wall time.
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "mobile_manipulator_plant_ros/bridge.hpp"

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
    mobile_manipulator_plant_ros::PlantBridge bridge(node, config);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner([&executor] { executor.spin(); });
    RCLCPP_INFO(node->get_logger(), "plant_bridge: %s, seed %lu, real-time factor %.3f", config.cell.c_str(),
                static_cast<unsigned long>(config.seed), config.real_time_factor);
    bridge.run();
    executor.cancel();
    spinner.join();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "plant_bridge: %s", e.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
