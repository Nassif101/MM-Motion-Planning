// Spec 3: an executor on its own thread, stopped and joined however the scope ends (spin_thread.hpp).
#include "mobile_manipulator_plant_ros/spin_thread.hpp"

#include <chrono>

namespace mobile_manipulator_plant_ros
{
SpinThread::SpinThread(rclcpp::Node::SharedPtr node)
: executor_(std::make_shared<rclcpp::executors::SingleThreadedExecutor>())
{
  executor_->add_node(std::move(node));
  start();
}

SpinThread::SpinThread(std::shared_ptr<rclcpp::Executor> executor) : executor_(std::move(executor)) { start(); }

void SpinThread::start()
{
  thread_ = std::thread([this] {
    if (!stop_.load()) executor_->spin();
    done_.store(true);
  });
}

SpinThread::~SpinThread()
{
  stop_.store(true);
  while (!done_.load()) {  // a cancel before spin() starts is lost: repeat it until the thread is out
    executor_->cancel();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  if (thread_.joinable()) thread_.join();
}
}  // namespace mobile_manipulator_plant_ros
