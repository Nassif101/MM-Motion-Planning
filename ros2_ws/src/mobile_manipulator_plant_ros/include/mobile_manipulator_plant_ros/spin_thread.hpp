#pragma once
// Spec 3 (the review of Tasks 1-3, I2): a node's executor spun on its own thread, cancelled and joined however the
// scope ends. A bare std::thread still joinable when an exception unwinds calls std::terminate: the exception's text
// and the bridge's unfinished ground truth would be lost.

#include <thread>

#include <rclcpp/rclcpp.hpp>

namespace mobile_manipulator_plant_ros
{
class SpinThread
{
public:
  explicit SpinThread(rclcpp::Node::SharedPtr node);
  ~SpinThread();
  SpinThread(const SpinThread &) = delete;
  SpinThread & operator=(const SpinThread &) = delete;

private:
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
};
}  // namespace mobile_manipulator_plant_ros
