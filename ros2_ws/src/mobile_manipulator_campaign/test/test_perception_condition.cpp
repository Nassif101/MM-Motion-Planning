// Perception plan Task 1 (docs/superpowers/plans/2026-12-01-perception.md): the run conditions. given: the planners
// get every scenario obstacle and mover as ground truth (today's behaviour); perceived: obstacles with `known: false`
// and every mover are withheld from B5, F2 and the route planner (they arrive through the lidar from Task 4 on); the
// plant always has them all. Map error: the plant's copy of a known scenario box is moved, the planners' is not.
#include <gtest/gtest.h>

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <mujoco/mujoco.h>

#include "mobile_manipulator_campaign/session.hpp"
#include "mobile_manipulator_plant/frames.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmr = mobile_manipulator_routing;
using mmc::PerceptionCondition;

namespace
{
mmc::SessionConfig config(PerceptionCondition condition, bool generated = false)
{
  mmc::SessionConfig c;
  c.queue_frames = true;
  c.perception = condition;
  c.lidar = condition == PerceptionCondition::Perceived;
  c.generated_routes = generated;
  c.auto_goal = false;
  return c;
}

bool world_has(const mmc::Session & s, const std::string & name)
{
  const auto & statics = s.world()->statics();
  return std::any_of(statics.begin(), statics.end(), [&](const auto & box) { return box.name == name; });
}

double plant_geom_y(mmc::Session & s, const std::string & geom)
{
  const mjModel * m = s.plant().plant().model();
  const int g = mj_name2id(m, mjOBJ_GEOM, geom.c_str());
  EXPECT_GE(g, 0) << geom;
  return g < 0 ? 0.0 : m->geom_pos[3 * g + 1];
}

mmr::Cell route_cell(const mmc::Session & s, double x, double y)
{
  const auto grid = s.routing_grid();
  const auto cell = grid->world_to_cell({x, y});
  EXPECT_TRUE(cell.has_value());
  return cell ? grid->occupancy(cell->x, cell->y) : mmr::Cell::Unknown;
}

const char * const kSiteBox = "Environment/NavigationObstacles/Building/BeamEast/proxy_0";

std::string refusal(mmc::SessionConfig c, const std::string & scenario, const std::string & bag = "")
{
  try {
    mmc::Session s(c);
    s.reset(scenario, bag, std::nullopt, 1);
  } catch (const std::invalid_argument & e) {
    return e.what();
  }
  return "";
}
}  // namespace

TEST(Session, PerceivedWithholdsUnknownBoxesFromTheWorld)
{
  for (const auto condition : {PerceptionCondition::Given, PerceptionCondition::Perceived}) {
    mmc::Session s(config(condition));
    s.reset("v2_low_beam_123_nav", "", std::nullopt, 1);
    ASSERT_TRUE(s.step_cycle());
    ASSERT_NE(s.world(), nullptr);
    EXPECT_EQ(world_has(s, "low_beam"), condition == PerceptionCondition::Given);
    EXPECT_GE(mj_name2id(s.plant().plant().model(), mjOBJ_GEOM, "scenario/low_beam"), 0);  // the plant always has it
  }
}

TEST(Session, PerceivedKeepsKnownScenarioBoxes)
{
  mmc::Session s(config(PerceptionCondition::Perceived));
  s.reset("e3_gap_straight_1", "", std::nullopt, 1);
  ASSERT_TRUE(s.step_cycle());
  EXPECT_TRUE(world_has(s, "brace_left"));
  EXPECT_TRUE(world_has(s, "brace_right"));
  EXPECT_TRUE(world_has(s, kSiteBox));  // and the site's own boxes
  EXPECT_GT(s.world()->statics().size(), 500u);
}

TEST(Session, PerceivedWithholdsTheMovers)
{
  for (const auto condition : {PerceptionCondition::Given, PerceptionCondition::Perceived}) {
    mmc::Session s(config(condition));
    s.reset("v2_worker_crossing_nav", "", std::nullopt, 1);
    for (int k = 0; k < 5; ++k) ASSERT_TRUE(s.step_cycle());
    EXPECT_EQ(s.world()->movers_at(0.0, s.time()).size(), condition == PerceptionCondition::Given ? 1u : 0u);
  }
}

TEST(Session, WithAPerceptionFeedThePlantWritesNoGroundTruth)
{
  // the whole-branch review's M1: with a perception feed, update_world writes what the perception gave the planners and
  // nothing else, whatever set_feed_movers says (the session sets both; a caller that sets only the feed leaked the
  // movers' ground truth). Mutant caught: the movers written after the feed
  mmc::Session s(config(PerceptionCondition::Perceived));
  s.reset("v2_worker_crossing_nav", "", std::nullopt, 1);
  for (int k = 0; k < 5; ++k) ASSERT_TRUE(s.step_cycle());
  s.plant().set_feed_movers(true);
  mobile_manipulator_mpc::World fresh;
  s.plant().update_world(fresh, s.time());
  EXPECT_TRUE(fresh.movers_at(0.0, s.time()).empty());
}

TEST(Session, GivenPassesScenarioBoxesToTheRouteMap)
{
  // v2_unknown_pallet_nav: a pallet on the ground (inside the route planner's 0.02-0.60 m band) flagged unknown
  for (const auto condition : {PerceptionCondition::Given, PerceptionCondition::Perceived}) {
    mmc::Session s(config(condition, true));
    s.reset("v2_unknown_pallet_nav", "", std::nullopt, 1);
    EXPECT_EQ(route_cell(s, 0.0, -5.5), condition == PerceptionCondition::Given ? mmr::Cell::Occupied : mmr::Cell::Free);
  }
  // a known scenario obstacle is in the route map in both conditions: the right-swing gate's left post
  for (const auto condition : {PerceptionCondition::Given, PerceptionCondition::Perceived}) {
    mmc::Session s(config(condition, true));
    s.reset("v2_gate_right_swing_nav", "", std::nullopt, 1);
    EXPECT_EQ(route_cell(s, -1.0, -8.275), mmr::Cell::Occupied);
  }
}

TEST(Session, MapErrorMovesThePlantsBoxOnly)
{
  mmc::SessionConfig c = config(PerceptionCondition::Given);
  c.map_error = {{"brace_left", 0.0, -0.03}};
  mmc::Session s(c);
  s.reset("e3_gap_straight_1", "", std::nullopt, 1);
  ASSERT_TRUE(s.step_cycle());
  EXPECT_NEAR(plant_geom_y(s, "scenario/brace_left"), -4.7 - 0.03, 1e-9);
  EXPECT_NEAR(plant_geom_y(s, "scenario/brace_right"), -6.3, 1e-9);
  const auto & statics = s.world()->statics();
  const auto brace = std::find_if(statics.begin(), statics.end(), [](const auto & b) { return b.name == "brace_left"; });
  ASSERT_NE(brace, statics.end());
  EXPECT_NEAR(brace->pose.translation().y(), -4.7, 1e-12);  // the planners keep the map's position
}

TEST(Session, PerceivedNeedsTheLidar)
{
  mmc::SessionConfig c = config(PerceptionCondition::Perceived);
  c.lidar = false;
  EXPECT_THROW(mmc::Session{c}, std::invalid_argument);
}

TEST(Session, PerceivedRefusesRecordedRoutes)
{
  const std::string why = refusal(config(PerceptionCondition::Perceived), "v2_low_beam_123_nav", "experiment_runs/no_such_bag");
  EXPECT_NE(why.find("perceived"), std::string::npos) << why;
}

TEST(Session, UnknownMapErrorBoxIsRefused)
{
  mmc::SessionConfig c = config(PerceptionCondition::Given);
  c.map_error = {{"no_such_box", 0.01, 0.0}};
  EXPECT_NE(refusal(c, "e3_gap_straight_1").find("no_such_box"), std::string::npos);
  // another scenario's obstacle is unknown here
  c.map_error = {{"gate_post_left", 0.01, 0.0}};
  EXPECT_NE(refusal(c, "e3_gap_straight_1").find("gate_post_left"), std::string::npos);
  // a site box is part of the plant's own site model: a scenario's map error cannot move it
  c.map_error = {{kSiteBox, 0.01, 0.0}};
  EXPECT_NE(refusal(c, "e3_gap_straight_1").find(kSiteBox), std::string::npos);
  // an obstacle outside the known world has no place in the map to be wrong about
  c.map_error = {{"low_beam", 0.01, 0.0}};
  EXPECT_NE(refusal(c, "v2_low_beam_123_nav").find("low_beam"), std::string::npos);
}

TEST(Session, MapErrorMovesAlongBothAxes)
{
  mmc::SessionConfig c = config(PerceptionCondition::Given);
  c.map_error = {{"brace_left", 0.05, 0.0}, {"brace_right", -0.02, 0.04}};
  mmc::Session s(c);
  s.reset("e3_gap_turn_1", "", std::nullopt, 1);
  const mjModel * m = s.plant().plant().model();
  const int left = mj_name2id(m, mjOBJ_GEOM, "scenario/brace_left"), right = mj_name2id(m, mjOBJ_GEOM, "scenario/brace_right");
  ASSERT_GE(left, 0);
  ASSERT_GE(right, 0);
  EXPECT_NEAR(m->geom_pos[3 * left], -2.3 + 0.05, 1e-9);
  EXPECT_NEAR(m->geom_pos[3 * left + 1], -6.5, 1e-9);
  EXPECT_NEAR(m->geom_pos[3 * right], -0.7 - 0.02, 1e-9);
  EXPECT_NEAR(m->geom_pos[3 * right + 1], -6.5 + 0.04, 1e-9);
}

TEST(Session, AMapErrorLeavesTheRouteMapAtTheMapsPosition)
{
  // generated routes plan on the map: the right-swing gate's left post is where the scenario says, wherever the plant
  // has it (0.5 m further along +y here)
  mmc::SessionConfig c = config(PerceptionCondition::Given, true);
  c.map_error = {{"gate_post_left", 0.0, 0.5}};
  mmc::Session s(c);
  s.reset("v2_gate_right_swing_nav", "", std::nullopt, 1);
  EXPECT_EQ(route_cell(s, -1.0, -8.275), mmr::Cell::Occupied);
  EXPECT_EQ(route_cell(s, -1.0, -8.275 + 0.5), mmr::Cell::Free);
  EXPECT_NEAR(plant_geom_y(s, "scenario/gate_post_left"), -8.275 + 0.5, 1e-9);
}

TEST(Session, HelloRecordsTheCondition)
{
  mmc::SessionConfig c = config(PerceptionCondition::Perceived);
  c.map_error = {{"brace_left", 0.0, -0.03}};
  mmc::Session s(c);
  s.reset("e3_gap_straight_1", "", std::nullopt, 1);
  const auto frames = s.take_frames();
  ASSERT_FALSE(frames.empty());
  mobile_manipulator_plant::FrameType type{};
  nlohmann::json hello;
  std::vector<std::vector<float>> blocks;
  size_t used = 0;
  ASSERT_TRUE(mobile_manipulator_plant::decode(frames.front(), type, hello, blocks, used));
  ASSERT_EQ(type, mobile_manipulator_plant::FrameType::Hello);
  const auto & recorded = hello.at("config");
  EXPECT_EQ(recorded.at("perception"), "perceived");
  EXPECT_EQ(recorded.at("stop_check"), false);
  ASSERT_EQ(recorded.at("map_error").size(), 1u);
  EXPECT_EQ(recorded.at("map_error")[0].at("box"), "brace_left");
  EXPECT_DOUBLE_EQ(recorded.at("map_error")[0].at("dy").get<double>(), -0.03);
  // the summary carries the same
  EXPECT_EQ(s.summary().at("perception"), "perceived");
}

// Task 0-1 review M3's TheStopCheckIsRefusedUntilItExists is replaced by the check's own tests (perception plan Task 7:
// test_stop_check_session.cpp)

// Campaign revision Task 2 (design 5.1, the plan's Review Focus 4): a tilted obstacle that a map error moves, and one
// the map does not have. The plant keeps their tilt; the planners have the known one where the map puts it, with its
// rotation, and are not told about the other.
TEST(Session, ATiltedBoxKeepsItsTiltInThePlantUnderAMapErrorAndWhenUnknown)
{
  auto c = config(PerceptionCondition::Perceived);
  c.map_error = {{"tilted_beam", 0.0, -0.03}};
  mmc::Session s(c);
  s.reset("tilt_fixture_nav", "", std::nullopt, 1);
  const mjModel * m = s.plant().plant().model();
  const auto quat_is = [&](const std::string & name, const Eigen::Quaterniond & q) {
    const int g = mj_name2id(m, mjOBJ_GEOM, name.c_str());
    ASSERT_GE(g, 0) << name;
    const mjtNum * quat = m->geom_quat + 4 * g;
    EXPECT_NEAR(std::abs(quat[0] * q.w() + quat[1] * q.x() + quat[2] * q.y() + quat[3] * q.z()), 1.0, 1e-12) << name;
  };
  const Eigen::Vector3d x = Eigen::Vector3d::UnitX(), y = Eigen::Vector3d::UnitY();
  quat_is("scenario/tilted_beam", Eigen::Quaterniond(Eigen::AngleAxisd(0.15, x)));
  quat_is("scenario/tilted_crate", Eigen::Quaterniond(Eigen::AngleAxisd(0.3, y) * Eigen::AngleAxisd(0.2, x)));
  EXPECT_NEAR(plant_geom_y(s, "scenario/tilted_beam"), -5.53, 1e-12);
  const auto & statics = s.world()->statics();
  const auto beam = std::find_if(statics.begin(), statics.end(), [](const auto & box) { return box.name == "tilted_beam"; });
  ASSERT_NE(beam, statics.end());
  EXPECT_NEAR(beam->pose.translation().y(), -5.5, 1e-12);
  EXPECT_LT((beam->pose.linear() - Eigen::AngleAxisd(0.15, x).toRotationMatrix()).norm(), 1e-12);
  EXPECT_FALSE(world_has(s, "tilted_crate"));
}
