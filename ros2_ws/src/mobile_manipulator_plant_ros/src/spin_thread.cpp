// Spec 3 review T1-3 I2: a node's executor on its own thread, cancelled and joined however the scope ends.
#include "mobile_manipulator_plant_ros/spin_thread.hpp"

namespace mobile_manipulator_plant_ros
{
SpinThread::SpinThread(rclcpp::Node::SharedPtr node)
{
  executor_.add_node(std::move(node));
  thread_ = std::thread([this] { executor_.spin(); });
}

SpinThread::~SpinThread()
{
  executor_.cancel();
  if (thread_.joinable()) thread_.join();
}
}  // namespace mobile_manipulator_plant_ros
