// The whole-branch review, M6: the bridge refuses parameters it cannot run with, before it loads anything.
#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

#include "mobile_manipulator_plant_ros/bridge.hpp"

namespace mpr = mobile_manipulator_plant_ros;

TEST(BridgeConfig, RefusesWhatItCannotRunWith)
{
  auto node = std::make_shared<rclcpp::Node>("bridge_config_test");
  const auto bad = [&](mpr::BridgeConfig c) { EXPECT_THROW(mpr::PlantBridge(node, c), std::invalid_argument); };
  mpr::BridgeConfig ok;
  ok.cell = "v2_open_yard_nav";
  ok.run_dir = "/tmp/bridge_config_test";
  mpr::BridgeConfig c = ok;
  c.clock_hz = 0.0;
  bad(c);
  c = ok;
  c.clock_hz = std::numeric_limits<double>::infinity();
  bad(c);
  c = ok;
  c.real_time_factor = std::numeric_limits<double>::infinity();
  bad(c);
  c = ok;
  c.real_time_factor = 0.0;
  bad(c);
  c = ok;
  c.run_dir = "";
  bad(c);
  c = ok;
  c.cell = "";
  bad(c);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
