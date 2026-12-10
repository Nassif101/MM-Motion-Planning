#include <cmath>

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "mobile_manipulator_navigation/known_world.hpp"

namespace mmn = mobile_manipulator_navigation;

namespace
{
std::string boxes_file() { return std::string(PACKAGE_SOURCE_DIR) + "/maps/construction_site.boxes.yaml"; }

mmn::Json obstacle(const mmn::Json & changes = mmn::Json::object())
{
  mmn::Json box = {{"name", "beam"}, {"x", 12.0}, {"y", 0.5}, {"size_x", 0.3}, {"size_y", 2.0}, {"height", 0.2}};
  box.update(changes);
  return box;
}
}  // namespace

TEST(KnownWorld, ScenarioBoxStandsOnGroundByDefault)
{
  const auto box = mmn::scenario_box(obstacle({{"height", 0.8}}));
  EXPECT_DOUBLE_EQ(box.center.z(), 0.4);
  EXPECT_DOUBLE_EQ(box.size.z(), 0.8);
  EXPECT_DOUBLE_EQ(box.center.x(), 12.0);
  EXPECT_DOUBLE_EQ(box.center.y(), 0.5);
}

TEST(KnownWorld, ScenarioBoxFloatsAtZ)
{
  const auto box = mmn::scenario_box(obstacle({{"z", 1.1}}));
  EXPECT_DOUBLE_EQ(box.center.z(), 1.2);
  EXPECT_DOUBLE_EQ(box.size.z(), 0.2);
}

TEST(KnownWorld, KnownBoxesIncludesMapAndScenario)
{
  EXPECT_EQ(mmn::known_boxes(boxes_file(), nullptr).size(), 28u);
  const mmn::Json scenario = {{"obstacles", {obstacle(), obstacle({{"name", "low"}, {"z", 0.0}})}},
                              {"movers", {{{"name", "walker"}}}}};
  const auto boxes = mmn::known_boxes(boxes_file(), &scenario);
  ASSERT_EQ(boxes.size(), 30u);
  EXPECT_EQ(boxes[28].name, "beam");
  EXPECT_EQ(boxes[29].name, "low");
  const mmn::Json empty = {{"start", {0, 0, 0}}};
  EXPECT_EQ(mmn::known_boxes(boxes_file(), &empty).size(), 28u);
}

// Campaign revision Task 1 (design 5.1): a box carries roll and pitch beside its yaw.
TEST(KnownWorld, AnUprightBoxRotatesExactlyAsToday)
{
  const mmn::Box b{"b", {1, 2, 3}, {2, 0.2, 0.2}, 0.7};
  EXPECT_FALSE(mmn::tilted(b));
  // bitwise: the arithmetic every consumer used before roll and pitch existed (the reference logs stay EQUAL)
  EXPECT_EQ(mmn::rotation(b), Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()).toRotationMatrix());
  EXPECT_NEAR(mmn::half_extent(b).x(), std::abs(std::cos(0.7)) * 1.0 + std::abs(std::sin(0.7)) * 0.1, 1e-12);
  EXPECT_DOUBLE_EQ(mmn::half_extent(b).z(), 0.1);
}

TEST(KnownWorld, APitchedBoxHasItsMapFrameExtent)
{
  const mmn::Box b{"b", {0, 0, 1}, {2, 0.2, 0.2}, 0.0, 0.0, 0.3};
  EXPECT_TRUE(mmn::tilted(b));
  EXPECT_NEAR(mmn::half_extent(b).x(), 0.98489, 1e-5);
  EXPECT_NEAR(mmn::half_extent(b).y(), 0.1, 1e-12);
  EXPECT_NEAR(mmn::half_extent(b).z(), 0.39105, 1e-5);
  EXPECT_NEAR((mmn::rotation(b) * Eigen::Vector3d::UnitX()).z(), -std::sin(0.3), 1e-12);  // +pitch: the +x end goes down
}

TEST(KnownWorld, TheRotationIsYawThenPitchThenRoll)
{
  const mmn::Box b{"b", {0, 0, 1}, {1, 1, 1}, 1.0, 0.2, -0.1};  // yaw 1.0, roll 0.2, pitch -0.1
  const Eigen::Matrix3d expected = (Eigen::AngleAxisd(1.0, Eigen::Vector3d::UnitZ()) *
                                    Eigen::AngleAxisd(-0.1, Eigen::Vector3d::UnitY()) *
                                    Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitX())).toRotationMatrix();
  EXPECT_TRUE(mmn::rotation(b).isApprox(expected, 1e-12));
  EXPECT_TRUE(mmn::tilted(mmn::Box{"r", {0, 0, 1}, {1, 1, 1}, 0.0, 0.2, 0.0}));  // roll alone tilts
}

TEST(KnownWorld, AScenarioObstacleReadsRollPitchYaw)
{
  const auto box = mmn::scenario_box(obstacle({{"roll", 0.2}, {"pitch", -0.1}, {"yaw", 1.0}}));
  EXPECT_DOUBLE_EQ(box.roll, 0.2);
  EXPECT_DOUBLE_EQ(box.pitch, -0.1);
  EXPECT_DOUBLE_EQ(box.yaw, 1.0);
  EXPECT_DOUBLE_EQ(box.center.z(), 0.1);  // the centre is still z + height / 2: the box turns about it
  const auto plain = mmn::scenario_box(obstacle());
  EXPECT_EQ(plain.roll, 0.0);
  EXPECT_EQ(plain.pitch, 0.0);
  EXPECT_EQ(plain.yaw, 0.0);
  EXPECT_FALSE(mmn::tilted(plain));
}
