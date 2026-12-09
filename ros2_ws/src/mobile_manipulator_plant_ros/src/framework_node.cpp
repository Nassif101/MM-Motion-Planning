// Spec 3 Task 6 (design 5.4): the framework's ROS node. It takes plant_campaign's options and runs the same session
// code (F2, B5, the router, perception, the worker policy, the stop check) on a RosPlant, against the plant bridge:
//   ros2 run mobile_manipulator_plant_ros framework_node --scenario CELL --mode realistic --routes lattice --stop-check
//       [--perception perceived --lidar --scan-decimation 100] --seed N --out DIR
// It writes DIR/summary.json and DIR/run.mmlog as plant_campaign does (the ground-truth keys null: the bridge's
// plant_truth.json has them), and DIR/ros_timing.json (the steps, the late ones, the session's compute in sim time),
// also when the run fails. Options without effect over ROS are refused (framework_options.hpp).
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>

#include <filesystem>

#include "mobile_manipulator_campaign/campaign_args.hpp"
#include "mobile_manipulator_plant_ros/framework_options.hpp"
#include "mobile_manipulator_plant_ros/ros_plant.hpp"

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
  std::string out;
  auto timing = std::make_shared<mpr::RosPlant::Timing>();
  try {
    auto node = std::make_shared<rclcpp::Node>("framework_node",
                                               rclcpp::NodeOptions().parameter_overrides({{"use_sim_time", true}}));
    mmc::CampaignArgs args = mmc::parse_campaign_args(static_cast<int>(plain_argv.size()), plain_argv.data());
    mpr::refuse_options_without_effect(args);
    out = args.out;
    args.config.plant_factory = [&](const mmp::RobotProfile & profile, const std::string &, mmp::PlantMode) {
      return std::unique_ptr<mmc::SessionPlant>(std::make_unique<mpr::RosPlant>(node, profile, 30.0, timing));
    };
    status = mmc::run_campaign(args);
    if (status == 0) {  // the ground truth is the bridge's (plant_truth.json): mark the summary's as not measured here
      const std::string summary = out + "/summary.json";
      const nlohmann::json marked = mpr::without_ground_truth(nlohmann::json::parse(std::ifstream(summary)));
      {
        std::ofstream file(summary + ".partial");
        file << marked.dump(1) << "\n";
        if (!file.flush()) throw std::runtime_error("cannot write " + summary + ".partial");
      }
      std::filesystem::rename(summary + ".partial", summary);  // atomic: the summary is whole or the old one
    }
  } catch (const std::exception & e) {
    std::cerr << "framework_node: " << e.what() << "\n";
    status = 1;
  }
  if (!out.empty() && std::filesystem::is_directory(out)) {  // also after a failure: how far the run got, how late
    {
      std::ofstream file(out + "/ros_timing.json.partial");
      file << mpr::timing_record(*timing).dump(1) << "\n";
    }
    std::filesystem::rename(out + "/ros_timing.json.partial", out + "/ros_timing.json");
  }
  rclcpp::shutdown();
  return status;
}
