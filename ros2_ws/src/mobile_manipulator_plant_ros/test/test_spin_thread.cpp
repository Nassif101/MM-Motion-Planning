// Spec 3 review T1-3 I2: the bridge's spin thread ends cleanly when the work in front of it throws.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <stdexcept>
#include <thread>

#include <std_msgs/msg/int32.hpp>

#include "mobile_manipulator_plant_ros/spin_thread.hpp"

namespace mpr = mobile_manipulator_plant_ros;

TEST(SpinThread, ServesTheNodeAndStopsWhenTheWorkThrows)
{
  auto node = std::make_shared<rclcpp::Node>("spin_thread_test");
  std::atomic<int> received{0};
  auto sub = node->create_subscription<std_msgs::msg::Int32>("spin_thread_test", 10,
                                                             [&](std_msgs::msg::Int32::ConstSharedPtr) { ++received; });
  auto pub = node->create_publisher<std_msgs::msg::Int32>("spin_thread_test", 10);
  EXPECT_THROW(
    {
      mpr::SpinThread spin(node);
      for (int i = 0; i < 200 && received == 0; ++i) {
        pub->publish(std_msgs::msg::Int32{});
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      throw std::runtime_error("the bridge's loop failed");
    },
    std::runtime_error);
  EXPECT_GT(received.load(), 0);  // the executor served the subscription while the scope lived
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
