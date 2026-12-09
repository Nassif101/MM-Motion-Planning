#pragma once
// Spec 3 (design 5.1, 5.2): the plant bridge. One process owns one MuJoCo plant in realistic mode on one cell, steps it
// on sim time at a set real-time factor and gives the ROS stack the topics Unity gave it; /cmd_vel drives the base. One
// run per process: the runner starts a fresh stack for every run.

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "mobile_manipulator_plant/types.hpp"

namespace mobile_manipulator_plant_ros
{
struct BridgeConfig
{
  std::string cell;
  uint64_t seed = 1;
  double real_time_factor = 1.0;
  double clock_hz = 100.0;
  std::string run_dir;      // plant_truth.json goes here
  bool arm_control = false;  // the embedded controller manager (Task 4); false: the arm holds its start joints
};

class PlantBridge
{
public:
  PlantBridge(rclcpp::Node::SharedPtr node, BridgeConfig config);
  ~PlantBridge();
  PlantBridge(const PlantBridge &) = delete;
  PlantBridge & operator=(const PlantBridge &) = delete;
  // Steps until stop(), `also_stop` (the executable's signal flag) or rclcpp shutdown, then writes the ground truth.
  void run(const std::atomic<bool> * also_stop = nullptr);
  void stop() { stop_ = true; }

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  std::atomic<bool> stop_{false};
};
}  // namespace mobile_manipulator_plant_ros
