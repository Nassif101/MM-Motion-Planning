// The scene's known flags (perception plan Task 1): a scenario obstacle is known unless it says `known: false`; the
// site's boxes are always known. The flags are index-aligned with Scene::boxes.
#include <gtest/gtest.h>

#include <algorithm>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "mobile_manipulator_mpc/scene.hpp"

using mobile_manipulator_mpc::load_scene;
using mobile_manipulator_mpc::Scene;

namespace
{
Scene scene_of(const std::string & scenario)
{
  return load_scene(ament_index_cpp::get_package_share_directory("mobile_manipulator_navigation"), "", scenario, "");
}

int index_of(const Scene & scene, const std::string & name)
{
  const auto it = std::find_if(scene.boxes.begin(), scene.boxes.end(), [&](const auto & b) { return b.name == name; });
  return it == scene.boxes.end() ? -1 : static_cast<int>(it - scene.boxes.begin());
}
}  // namespace

TEST(Scene, ObstacleKnownDefaultsTrue)
{
  const Scene scene = scene_of("e3_gap_straight_1");  // two braces, no flag
  ASSERT_EQ(scene.box_known.size(), scene.boxes.size());
  ASSERT_GE(index_of(scene, "brace_left"), 0);
  EXPECT_TRUE(std::all_of(scene.box_known.begin(), scene.box_known.end(), [](bool known) { return known; }));
}

TEST(Scene, KnownFalseIsRead)
{
  const Scene scene = scene_of("v2_door_then_beam_nav");  // the two beams unknown, the gate's posts and walls known
  ASSERT_EQ(scene.box_known.size(), scene.boxes.size());
  for (const char * unknown : {"low_beam", "low_beam_2"}) {
    ASSERT_GE(index_of(scene, unknown), 0) << unknown;
    EXPECT_FALSE(scene.box_known[index_of(scene, unknown)]) << unknown;
  }
  int unknown_count = 0;
  for (bool known : scene.box_known) unknown_count += known ? 0 : 1;
  EXPECT_EQ(unknown_count, 2);  // every site box and every other scenario obstacle stays known
  EXPECT_TRUE(scene.box_known[index_of(scene, "gate_post_left")]);
}

TEST(Scene, WithoutAScenarioEveryBoxIsKnown)
{
  const Scene scene = load_scene(ament_index_cpp::get_package_share_directory("mobile_manipulator_navigation"),
                                 "construction_site_v2", "", "");
  ASSERT_FALSE(scene.boxes.empty());
  ASSERT_EQ(scene.box_known.size(), scene.boxes.size());
  EXPECT_TRUE(std::all_of(scene.box_known.begin(), scene.box_known.end(), [](bool known) { return known; }));
}
