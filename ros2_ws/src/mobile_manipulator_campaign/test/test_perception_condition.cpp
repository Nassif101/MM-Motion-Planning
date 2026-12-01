// Perception plan Task 1 (docs/superpowers/plans/2026-12-01-perception.md): the run conditions. given: the planners
// get every scenario obstacle and mover as ground truth (today's behaviour); perceived: obstacles with `known: false`
// and every mover are withheld from B5, F2 and the route planner (they arrive through the lidar from Task 4 on); the
// plant always has them all. Map error: the plant's copy of a known scenario box is moved, the planners' is not.
#include <gtest/gtest.h>

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include "mobile_manipulator_campaign/session.hpp"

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
  // a site box is part of the plant's own site model: it cannot be moved by a scenario's map error
  c.map_error = {{"gate_post_left", 0.01, 0.0}};
  EXPECT_NE(refusal(c, "e3_gap_straight_1").find("gate_post_left"), std::string::npos);
}
