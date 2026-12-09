// Spec 3 Task 6 (design 5.4): the framework's ROS node. It takes plant_campaign's options and runs the same session
// code (F2, B5, the router, perception, the worker policy, the stop check) on a RosPlant, against the plant bridge:
//   ros2 run mobile_manipulator_plant_ros framework_node --scenario CELL --mode realistic --routes lattice --stop-check
//       [--perception perceived --lidar --scan-decimation 100] --seed N --out DIR
// It writes DIR/summary.json and DIR/run.mmlog as plant_campaign does, and DIR/ros_timing.json (the steps, the late
// ones and the largest lateness). Ground truth comes from the bridge's plant_truth.json.
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>

#include "mobile_manipulator_campaign/campaign_args.hpp"
#include "mobile_manipulator_plant_ros/ros_plant.hpp"
#include "mobile_manipulator_plant_ros/spin_thread.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmp = mobile_manipulator_plant;
namespace mpr = mobile_manipulator_plant_ros;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::vector<std::string> plain = rclcpp::remove_ros_arguments(argc, argv);
  std::vector<char *> plain_argv;
  for (auto & a : plain) plain_argv.push_back(a.data());
  int status = 0;
  try {
    auto node = std::make_shared<rclcpp::Node>("framework_node",
                                               rclcpp::NodeOptions().parameter_overrides({{"use_sim_time", true}}));
    mpr::SpinThread spin(node);
    mmc::CampaignArgs args = mmc::parse_campaign_args(static_cast<int>(plain_argv.size()), plain_argv.data());
    if (args.config.mode != mmp::PlantMode::Realistic) throw std::invalid_argument("framework_node: --mode realistic");
    auto timing = std::make_shared<mpr::RosPlant::Timing>();
    args.config.plant_factory = [&](const mmp::RobotProfile & profile, const std::string &, mmp::PlantMode) {
      return std::unique_ptr<mmc::SessionPlant>(std::make_unique<mpr::RosPlant>(node, profile, 30.0, timing));
    };
    status = mmc::run_campaign(args);
    std::ofstream(args.out + "/ros_timing.json")
      << nlohmann::json{{"steps", timing->steps}, {"late_steps", timing->late_steps}, {"max_late_s", timing->max_late_s}}.dump(1)
      << "\n";
  } catch (const std::exception & e) {
    std::cerr << "framework_node: " << e.what() << "\n";
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
