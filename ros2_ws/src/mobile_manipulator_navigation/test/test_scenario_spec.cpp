#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>

#include "mobile_manipulator_navigation/mission.hpp"
#include "mobile_manipulator_navigation/scenario_spec.hpp"

namespace mmn = mobile_manipulator_navigation;

namespace
{
const mmn::ScenarioConfig & config()
{
  static const mmn::ScenarioConfig instance(PACKAGE_SOURCE_DIR);
  return instance;
}

mmn::Polygon home()
{
  return mmn::polygon_of(config().load("footprint_profiles.yaml")["profiles"]["home"]["polygon"]);
}

// Open band x 5.2-18 m, |y| < 3 m; mapped walls cross it at x 2.0-2.2 and 4.8-5.1 m.
mmn::Json obstacle_scenario(const mmn::Json & changes = mmn::Json::object())
{
  mmn::Json box = {{"name", "box"}, {"x", 12.0}, {"y", 0.0}, {"size_x", 0.6}, {"size_y", 0.6}, {"height", 0.8}};
  box.update(changes);
  return {{"start", {16.0, 0.0, M_PI}}, {"goal", {8.0, 0.0, M_PI}}, {"obstacles", {box}}};
}

bool contains(const std::vector<std::string> & problems, const std::string & text, size_t index = 0)
{
  return problems.size() > index && problems[index].find(text) != std::string::npos;
}
}  // namespace

TEST(ScenarioSpec, EveryScenarioIsConsistentAndStartsInFreeSpace)
{
  const auto scenarios = config().load("scenarios.yaml").at("scenarios");
  ASSERT_FALSE(scenarios.empty());
  for (const auto & item : scenarios.items()) {
    SCOPED_TRACE(item.key());
    const auto resolved = config().resolve(item.key());
    const auto & scenario = resolved.at("scenario");
    EXPECT_TRUE(resolved.at("start_free").get<bool>()) << resolved.at("blocked_cells").dump();
    const auto task = scenario.at("task").get<std::string>();
    ASSERT_TRUE(task == "compute_path" || task == "navigate_to_pose" || task == "mission");
    if (task == "compute_path") {
      for (const auto & planner : scenario.at("planners")) {
        EXPECT_TRUE(planner == "GridBased" || planner == "Lattice") << planner;
      }
    } else {
      EXPECT_GT(scenario.at("timeout_s").get<double>(), 0);
    }
    if (task == "mission") {
      const auto profiles = config().load("footprint_profiles.yaml").at("profiles");
      EXPECT_EQ(mmn::mission_problems(config().map(), scenario, profiles), std::vector<std::string>{});
    }
    EXPECT_EQ(scenario.at("start").size(), 3u);
    EXPECT_EQ(scenario.at("goal").size(), 3u);
    EXPECT_EQ(scenario.at("name"), item.key());
  }
}

TEST(ScenarioSpec, UnknownScenarioIsRejected)
{
  EXPECT_THROW(config().resolve("no_such_scenario"), mmn::UnknownScenario);
}

TEST(ScenarioSpec, FreeSpaceCheckRejectsAStartInsideTheGatePost)
{
  // ManipulationRequiredGate_1p05m left post centre: Unity (7.0, -7.225) -> ROS (-7.225, -7.0).
  const auto check = mmn::start_is_free(config().map(), home(), {-7.225, -7.0, M_PI});
  EXPECT_FALSE(check.free);
  EXPECT_FALSE(check.blocked.empty());
}

TEST(ScenarioSpec, FreeSpaceCheckUsesTheRotatedFootprint)
{
  // East lane: 2.4 m between fences, running along ROS x, centred on y = -10.5.
  // The 1.24 x 1.24 m home footprint fits at either heading.
  EXPECT_TRUE(mmn::start_is_free(config().map(), home(), {13.0, -10.5, 0.0}).free);
  EXPECT_TRUE(mmn::start_is_free(config().map(), home(), {13.0, -10.5, M_PI / 2}).free);
  // A footprint 2.6 m wide in body y fits only when body y points along the lane.
  const mmn::Polygon wide = {{0.54, 1.3}, {0.54, -1.3}, {-0.70, -1.3}, {-0.70, 1.3}};
  EXPECT_TRUE(mmn::start_is_free(config().map(), wide, {13.0, -10.5, M_PI / 2}).free);
  EXPECT_FALSE(mmn::start_is_free(config().map(), wide, {13.0, -10.5, 0.0}).free);
}

TEST(ScenarioSpec, ObstacleOnTheOpenRouteIsAccepted)
{
  EXPECT_TRUE(mmn::obstacle_problems(config().map(), obstacle_scenario(), home()).empty());
}

TEST(ScenarioSpec, ObstacleNearStartOrGoalOrInAWallIsRejected)
{
  const auto & map = config().map();
  EXPECT_TRUE(contains(mmn::obstacle_problems(map, obstacle_scenario({{"x", 15.0}}), home()), "start footprint"));
  EXPECT_TRUE(contains(mmn::obstacle_problems(map, obstacle_scenario({{"x", 8.9}}), home()), "goal footprint"));
  const auto in_wall = mmn::obstacle_problems(map, obstacle_scenario({{"x", 5.0}}), home());
  bool mapped = false;
  for (const auto & problem : in_wall) mapped |= problem.find("mapped obstacle") != std::string::npos;
  EXPECT_TRUE(mapped);
  EXPECT_FALSE(mmn::obstacle_problems(map, obstacle_scenario({{"height", 4.0}}), home()).empty());
}

TEST(ScenarioSpec, ObstacleClearanceOverride)
{
  // Start at x = 16 facing -x: the home footprint's front edge is at x = 15.46. A 0.6 m box
  // centred at x = 15.06 stands 0.1 m in front of it.
  const auto & map = config().map();
  EXPECT_TRUE(contains(mmn::obstacle_problems(map, obstacle_scenario({{"x", 15.06}}), home()), "start footprint"));
  EXPECT_TRUE(mmn::obstacle_problems(map, obstacle_scenario({{"x", 15.06}, {"clearance_m", 0.05}}), home()).empty());
  EXPECT_FALSE(mmn::obstacle_problems(map, obstacle_scenario({{"clearance_m", -0.1}}), home()).empty());
}

TEST(ScenarioSpec, ElevatedObstacleSkipsGroundFreeCheckAboveBaseBand)
{
  const auto & map = config().map();
  // x = 5.0 is inside a mapped wall: a ground box there is rejected, a beam above 0.60 m is not.
  EXPECT_FALSE(mmn::obstacle_problems(map, obstacle_scenario({{"x", 5.0}}), home()).empty());
  EXPECT_FALSE(mmn::obstacle_problems(map, obstacle_scenario({{"x", 5.0}, {"z", 0.3}}), home()).empty());
  EXPECT_TRUE(mmn::obstacle_problems(map, obstacle_scenario({{"x", 5.0}, {"z", 0.6}}), home()).empty());
  EXPECT_TRUE(mmn::obstacle_problems(map, obstacle_scenario({{"x", 5.0}, {"z", 1.1}, {"height", 0.2}}), home()).empty());
  // Over the open route, with z below the band it still has to be free map space (it is).
  EXPECT_TRUE(mmn::obstacle_problems(map, obstacle_scenario({{"z", 1.1}, {"height", 0.2}}), home()).empty());
  // Above the band it still keeps clear of the start footprint.
  EXPECT_TRUE(contains(mmn::obstacle_problems(map, obstacle_scenario({{"x", 15.0}, {"z", 1.1}}), home()), "start footprint"));
}

TEST(ScenarioSpec, RejectsNegativeZ)
{
  const auto map = config().map();
  EXPECT_TRUE(contains(mmn::obstacle_problems(map, obstacle_scenario({{"z", -0.1}}), home()), "z must be"));
  EXPECT_TRUE(contains(mmn::obstacle_problems(map, obstacle_scenario({{"z", 2.6}}), home()), "z must be"));
  EXPECT_TRUE(mmn::obstacle_problems(map, obstacle_scenario({{"z", 0.0}}), home()).empty());
}

// Slice 1 review, minors 1 and 2: an upright box below the ground is not called tilted, and an obstacle with a bad
// size or z gets no geometry check (the tilted outline samples by the sizes and the height).
TEST(ScenarioSpec, AnUprightBoxBelowTheGroundIsNotCalledTilted)
{
  const auto map = config().map();
  const auto upright = mmn::obstacle_problems(map, obstacle_scenario({{"z", -0.1}}), home());
  EXPECT_TRUE(contains(upright, "z must be"));
  EXPECT_EQ(upright.size(), 1u);  // not also "a tilted box's lowest corner ..."
  // a tilted box whose bottom is on the ground dips below it
  EXPECT_TRUE(contains(mmn::obstacle_problems(map, obstacle_scenario({{"z", 0.0}, {"roll", 0.3}}), home()),
                       "a tilted box's lowest corner must not be below the ground"));
}

TEST(ScenarioSpec, ABadSizeOrZGetsNoGeometryCheck)
{
  const auto map = config().map();
  // 6 m long over the wall at x 4.8-5.1: the size alone is reported, not the overlap its outline would find
  const auto size = mmn::obstacle_problems(map, obstacle_scenario({{"x", 5.0}, {"size_x", 6.0}}), home());
  ASSERT_EQ(size.size(), 1u);
  EXPECT_TRUE(contains(size, "sizes must be"));
  const auto tall = mmn::obstacle_problems(map, obstacle_scenario({{"x", 5.0}, {"height", 50.0}, {"z", 1.0}, {"roll", 0.2}}), home());
  ASSERT_EQ(tall.size(), 1u);
  EXPECT_TRUE(contains(tall, "sizes must be"));
  // z below its range, in the wall: the z alone is reported
  const auto low = mmn::obstacle_problems(map, obstacle_scenario({{"x", 5.0}, {"z", -0.1}}), home());
  ASSERT_EQ(low.size(), 1u);
  EXPECT_TRUE(contains(low, "z must be"));
}

// Perception (docs/superpowers/specs/2026-11-28-perception-design.md): an obstacle may say whether it is part of the
// known world (`known`, a boolean; absent: known).
TEST(ScenarioSpec, ObstacleMayBeFlaggedUnknown)
{
  const auto & map = config().map();
  EXPECT_TRUE(mmn::obstacle_problems(map, obstacle_scenario({{"known", false}}), home()).empty());
  EXPECT_TRUE(mmn::obstacle_problems(map, obstacle_scenario({{"known", true}}), home()).empty());
  EXPECT_TRUE(contains(mmn::obstacle_problems(map, obstacle_scenario({{"known", "no"}}), home()), "known must be"));
  EXPECT_TRUE(contains(mmn::obstacle_problems(map, obstacle_scenario({{"known", 0}}), home()), "known must be"));
}

TEST(ScenarioSpec, ObstacleNeedsExactlyTheDocumentedFields)
{
  auto scenario = obstacle_scenario();
  scenario["obstacles"][0].erase("height");
  EXPECT_TRUE(contains(mmn::obstacle_problems(config().map(), scenario, home()), "exactly"));
}

TEST(ScenarioSpec, BoxPointsCoverTheBoxAtTheSpacing)
{
  const auto points = mmn::box_points({{"x", 1.0}, {"y", 2.0}, {"size_x", 0.6}, {"size_y", 0.3}});
  ASSERT_EQ(points.size(), 13u * 7u);
  EXPECT_NEAR(points.front()[0], 0.7, 1e-12);
  EXPECT_NEAR(points.front()[1], 1.85, 1e-12);
  EXPECT_NEAR(points.back()[0], 1.3, 1e-12);
  EXPECT_NEAR(points.back()[1], 2.15, 1e-12);
}

// Campaign revision Task 1 (design 5.1): an obstacle may be turned about its centre: roll, pitch, yaw (rad, fixed-axis
// RPY), each optional.
TEST(ScenarioSpec, AnObstacleMayCarryRollPitchAndYaw)
{
  const auto & map = config().map();
  EXPECT_TRUE(mmn::obstacle_problems(map, obstacle_scenario({{"roll", 0.1}, {"pitch", 0.1}, {"yaw", 0.5}, {"z", 1.0}}), home()).empty());
  EXPECT_TRUE(mmn::obstacle_problems(map, obstacle_scenario({{"yaw", 0.5}}), home()).empty());
  EXPECT_TRUE(contains(mmn::obstacle_problems(map, obstacle_scenario({{"tilt", 0.1}}), home()), "exactly"));  // still refused
}

TEST(ScenarioSpec, AnAngleMustBeFiniteAndWithinPi)
{
  const auto & map = config().map();
  for (const char * key : {"roll", "pitch", "yaw"}) {
    const auto text = mmn::obstacle_problems(map, obstacle_scenario({{key, "x"}, {"z", 1.0}}), home());
    EXPECT_TRUE(contains(text, "box: roll, pitch and yaw must be")) << key;
    EXPECT_TRUE(contains(mmn::obstacle_problems(map, obstacle_scenario({{key, 3.2}, {"z", 1.0}}), home()), "must be")) << key;
    EXPECT_TRUE(contains(mmn::obstacle_problems(map, obstacle_scenario({{key, std::nan("")}, {"z", 1.0}}), home()), "must be")) << key;
    EXPECT_TRUE(mmn::obstacle_problems(map, obstacle_scenario({{key, -3.1}, {"z", 1.5}, {"height", 0.2}}), home()).empty()) << key;
  }
}

// The second whole-branch review's M1: a box flat on the ground and turned half around is not below the ground by the
// rounding of sin(pi), and one whose bottom is at the band's top stays above the band.
TEST(ScenarioSpec, ABoxTurnedHalfAroundIsJudgedAsItStands)
{
  const auto & map = config().map();
  for (const char * key : {"roll", "pitch"}) {
    EXPECT_TRUE(mmn::obstacle_problems(map, obstacle_scenario({{key, M_PI}}), home()).empty()) << key;
    // over the mapped wall at x 4.8-5.1 with its bottom at the band's top, as the level beam of the next test
    const mmn::Json over = {{"x", 5.0}, {"z", 0.6}, {"height", 0.2}, {"size_x", 2.0}, {key, M_PI}};
    EXPECT_TRUE(mmn::obstacle_problems(map, obstacle_scenario(over), home()).empty()) << key;
  }
}

// The second whole-branch review's M1: every number of an obstacle is a finite number and its name a text; a bad one
// is refused with the obstacle's name, not by an exception and not by a comparison that is false either way.
TEST(ScenarioSpec, AnObstaclesNumbersMustBeFiniteNumbers)
{
  const auto & map = config().map();
  const std::vector<mmn::Json> bad_values = {mmn::Json("wide"), mmn::Json(std::nan("")),
                                             mmn::Json(std::numeric_limits<double>::infinity())};
  for (const char * key : {"x", "y", "size_x", "size_y", "height", "z", "clearance_m"}) {
    for (const auto & bad : bad_values) {
      mmn::Json change = mmn::Json::object();
      change[key] = bad;
      std::vector<std::string> problems;
      EXPECT_NO_THROW(problems = mmn::obstacle_problems(map, obstacle_scenario(change), home())) << key << " " << bad.dump();
      EXPECT_TRUE(contains(problems, "box: x, y, z, the sizes, the height and clearance_m must be finite numbers"))
        << key << " " << bad.dump();
    }
  }
  std::vector<std::string> problems;
  EXPECT_NO_THROW(problems = mmn::obstacle_problems(map, obstacle_scenario({{"name", 7}}), home()));
  EXPECT_TRUE(contains(problems, "name must be a text"));
}

TEST(ScenarioSpec, ATiltedObstaclesLowCornerCountsForTheBaseBand)
{
  const auto & map = config().map();
  // A 2 m beam over the wall at x 4.8-5.1 with its bottom at the band's top (0.60 m): level, it floats over the wall
  // (accepted, as before). Pitched 0.3 rad about its centre, its low end is at 0.60 + 0.10 - 0.391 = 0.309 m, inside
  // the band: the free-space rule applies to the box (its whole floor projection) and the wall refuses it.
  const mmn::Json level = {{"x", 5.0}, {"z", 0.6}, {"height", 0.2}, {"size_x", 2.0}};
  EXPECT_TRUE(mmn::obstacle_problems(map, obstacle_scenario(level), home()).empty());
  mmn::Json pitched = level;
  pitched["pitch"] = 0.3;
  bool mapped = false;
  for (const auto & problem : mmn::obstacle_problems(map, obstacle_scenario(pitched), home()))
    mapped |= problem.find("mapped obstacle") != std::string::npos;
  EXPECT_TRUE(mapped);
  // Raised until its low end clears the band (bottom at 1.0: low end 0.709 m), it floats over the wall again.
  pitched["z"] = 1.0;
  EXPECT_TRUE(mmn::obstacle_problems(map, obstacle_scenario(pitched), home()).empty());
  // A tilted box may not dip below the ground.
  EXPECT_TRUE(contains(mmn::obstacle_problems(map, obstacle_scenario({{"z", 0.0}, {"height", 0.2}, {"size_x", 2.0}, {"pitch", 0.3}}), home()),
                       "below the ground"));
}

TEST(ScenarioSpec, ATiltedObstaclesOutlineIsItsFloorProjection)
{
  // 0.3 x 0.6 m, bottom face centred at about x 12: level it covers x 11.85-12.15. Pitched 0.3 rad (2 x 0.3 x 0.6 m is
  // not needed: any box works), the outline is the hull of all eight corners: x 12 +- (0.15 cos 0.3 + 0.1 sin 0.3).
  const mmn::Json box = {{"x", 12.0}, {"y", 0.0}, {"z", 1.0}, {"size_x", 0.3}, {"size_y", 0.6}, {"height", 0.2}, {"pitch", 0.3}};
  const auto points = mmn::box_points(box);
  double x_min = 1e9, x_max = -1e9, y_min = 1e9, y_max = -1e9;
  for (const auto & p : points) {
    x_min = std::min(x_min, p[0]); x_max = std::max(x_max, p[0]);
    y_min = std::min(y_min, p[1]); y_max = std::max(y_max, p[1]);
  }
  const double half = 0.15 * std::cos(0.3) + 0.1 * std::sin(0.3);
  EXPECT_NEAR(x_min, 12.0 - half, 1e-9);
  EXPECT_NEAR(x_max, 12.0 + half, 1e-9);
  EXPECT_NEAR(y_min, -0.3, 1e-9);
  EXPECT_NEAR(y_max, 0.3, 1e-9);
  // A tall thin post leaning 0.5 rad: its top and bottom faces project 0.96 m apart; the side faces fill the span
  // between them (no gap wider than the spacing along x).
  const mmn::Json post = {{"x", 12.0}, {"y", 0.0}, {"z", 0.2}, {"size_x", 0.2}, {"size_y", 0.2}, {"height", 2.0}, {"pitch", 0.5}};
  std::vector<double> xs;
  for (const auto & p : mmn::box_points(post)) xs.push_back(p[0]);
  std::sort(xs.begin(), xs.end());
  for (size_t i = 1; i < xs.size(); ++i) EXPECT_LE(xs[i] - xs[i - 1], 0.05 + 1e-9);
  EXPECT_GT(xs.back() - xs.front(), 1.0);
}

TEST(ScenarioSpec, AYawOnlyOutlineIsTodaysGridTurned)
{
  // yaw 0 (or absent): exactly today's points; yaw pi/2: the same count, turned about the centre
  const mmn::Json flat = {{"x", 1.0}, {"y", 2.0}, {"size_x", 0.6}, {"size_y", 0.3}};
  mmn::Json zero = flat;
  zero["yaw"] = 0.0;
  EXPECT_EQ(mmn::box_points(zero), mmn::box_points(flat));
  mmn::Json quarter = flat;
  quarter["yaw"] = M_PI / 2;
  const auto points = mmn::box_points(quarter);
  ASSERT_EQ(points.size(), 13u * 7u);
  EXPECT_NEAR(points.front()[0], 1.15, 1e-12);  // (-0.3, -0.15) turned a quarter: (0.15, -0.3)
  EXPECT_NEAR(points.front()[1], 1.7, 1e-12);
}

TEST(ScenarioSpec, AYawedObstaclesOutlineIsRotated)
{
  const auto & map = config().map();
  auto mapped = [&](const mmn::Json & changes) {
    for (const auto & problem : mmn::obstacle_problems(map, obstacle_scenario(changes), home()))
      if (problem.find("mapped obstacle") != std::string::npos) return true;
    return false;
  };
  // 2.0 x 0.2 m at x 5.9: along x it reaches into the wall at x 4.8-5.1; turned a quarter it stands clear
  EXPECT_TRUE(mapped({{"x", 5.9}, {"size_x", 2.0}, {"size_y", 0.2}}));
  EXPECT_FALSE(mapped({{"x", 5.9}, {"size_x", 2.0}, {"size_y", 0.2}, {"yaw", M_PI / 2}}));
  // and the reverse
  EXPECT_FALSE(mapped({{"x", 5.9}, {"size_x", 0.2}, {"size_y", 2.0}}));
  EXPECT_TRUE(mapped({{"x", 5.9}, {"size_x", 0.2}, {"size_y", 2.0}, {"yaw", M_PI / 2}}));
}

TEST(YamlJson, ScalarsAreTypedLikePyYaml)
{
  const auto json = mmn::to_json(YAML::Load(
    "a: 1\nb: 1.5\nc: true\nd: off\ne: '12'\nf: text\ng: ~\nh: 1e3\ni: -.5\nlist: [1, 2.0, x]\n"));
  EXPECT_TRUE(json["a"].is_number_integer());
  EXPECT_TRUE(json["b"].is_number_float());
  EXPECT_EQ(json["c"], true);
  EXPECT_EQ(json["d"], false);
  EXPECT_EQ(json["e"], "12");
  EXPECT_EQ(json["f"], "text");
  EXPECT_TRUE(json["g"].is_null());
  EXPECT_EQ(json["h"], "1e3");  // YAML 1.1 floats need a dot
  EXPECT_DOUBLE_EQ(json["i"].get<double>(), -0.5);
  EXPECT_EQ(json["list"].dump(), "[1,2.0,\"x\"]");
  std::vector<std::string> keys;
  for (const auto & item : json.items()) keys.push_back(item.key());
  EXPECT_EQ(keys.front(), "a");  // document order kept
  EXPECT_EQ(keys.back(), "list");
}

namespace
{
mmn::Json mover_scenario(const mmn::Json & changes = mmn::Json::object())
{
  mmn::Json worker = {{"name", "worker"}, {"start", {11.0, 2.5}}, {"end", {11.0, -2.5}}, {"size_x", 0.5},
                      {"size_y", 0.5}, {"height", 1.8}, {"speed_mps", 0.8}, {"trigger_distance_m", 2.5},
                      {"crossings", 1}};
  worker.update(changes);
  return {{"start", {16.0, 0.0, M_PI}}, {"goal", {8.0, 0.0, M_PI}}, {"movers", {worker}}};
}

bool any_contains(const std::vector<std::string> & problems, const std::string & text)
{
  for (const auto & problem : problems) {
    if (problem.find(text) != std::string::npos) return true;
  }
  return false;
}
}  // namespace

TEST(ScenarioSpec, MoverCrossingTheOpenRouteIsAccepted)
{
  EXPECT_TRUE(mmn::mover_problems(config().map(), mover_scenario(), home()).empty());
}

TEST(ScenarioSpec, MoverThroughAWallOrWaitingOnTheRobotIsRejected)
{
  const auto & map = config().map();
  // A walk along y = 0 from x = 7 to x = 3 crosses the mapped walls at x 4.8-5.1 m.
  EXPECT_TRUE(any_contains(mmn::mover_problems(map, mover_scenario({{"start", {7.0, 0.0}}, {"end", {3.0, 0.0}}}), home()),
                           "walked area overlaps mapped obstacle"));
  // Waiting next to the robot's start pose, or stopping on the goal.
  EXPECT_TRUE(any_contains(mmn::mover_problems(map, mover_scenario({{"start", {15.0, 1.0}}}), home()),
                           "waiting position within 0.3 m of the start footprint"));
  EXPECT_TRUE(any_contains(mmn::mover_problems(map, mover_scenario({{"end", {8.0, 0.5}}}), home()),
                           "final position within 0.3 m of the goal footprint"));
  // With two crossings the worker ends back at its start, clear of both footprints.
  EXPECT_TRUE(mmn::mover_problems(map, mover_scenario({{"end", {8.0, 0.5}}, {"crossings", 2}}), home()).empty());
}

TEST(ScenarioSpec, MoverFieldsAndLimitsAreChecked)
{
  const auto & map = config().map();
  auto missing = mover_scenario();
  missing["movers"][0].erase("crossings");
  EXPECT_TRUE(any_contains(mmn::mover_problems(map, missing, home()), "exactly"));
  EXPECT_TRUE(any_contains(mmn::mover_problems(map, mover_scenario({{"speed_mps", 3.0}}), home()), "speed_mps"));
  EXPECT_TRUE(any_contains(mmn::mover_problems(map, mover_scenario({{"crossings", 1.5}}), home()), "crossings"));
  EXPECT_TRUE(any_contains(mmn::mover_problems(map, mover_scenario({{"end", {11.0, 2.45}}}), home()), "0.1 m long"));
  EXPECT_TRUE(any_contains(mmn::mover_problems(map, mover_scenario({{"start", {11.0}}}), home()), "[x, y]"));
}

// Phase 5C Task 1: an optional dwell between crossings (the hallway worker who pauses, then walks on).
TEST(ScenarioSpec, AcceptsDwell)
{
  EXPECT_TRUE(mmn::mover_problems(config().map(), mover_scenario({{"crossings", 2}, {"dwell_s", 20.0}}), home()).empty());
}

TEST(ScenarioSpec, RejectsNegativeDwell)
{
  const auto & map = config().map();
  EXPECT_TRUE(any_contains(mmn::mover_problems(map, mover_scenario({{"dwell_s", -1.0}}), home()), "dwell_s"));
  EXPECT_TRUE(any_contains(mmn::mover_problems(map, mover_scenario({{"dwell_s", 601.0}}), home()), "dwell_s"));
  EXPECT_TRUE(any_contains(mmn::mover_problems(map, mover_scenario({{"dwell_s", "long"}}), home()), "dwell_s"));
  // standing at the end between crossings counts as a rest: not on the goal footprint
  EXPECT_TRUE(any_contains(mmn::mover_problems(map, mover_scenario({{"end", {8.0, 0.5}}, {"crossings", 2}, {"dwell_s", 5.0}}), home()),
                           "dwelling position within 0.3 m of the goal footprint"));
}

TEST(ScenarioSpec, WorkerCrossingScenarioResolves)
{
  const auto resolved = config().resolve("worker_crossing_nav");
  EXPECT_TRUE(resolved.at("start_free").get<bool>());
  EXPECT_EQ(resolved.at("scenario").at("movers").size(), 1u);
}

namespace
{
const std::vector<std::string> kPhase4Scenarios = {
  "worker_late_crossing_nav", "worker_stops_in_lane_nav", "overhead_course_nav",
  "overhead_course_mission", "overhead_course_worker_nav", "overhead_course_worker_mission"};
}  // namespace

// Phase 4 (spec Section 7): the worker interaction scenarios and the overhead course.
TEST(ScenarioSpec, NewPhase4ScenariosValid)
{
  const auto & map = config().map();
  for (const auto & name : kPhase4Scenarios) {
    SCOPED_TRACE(name);
    mmn::Json resolved;
    ASSERT_NO_THROW(resolved = config().resolve(name));
    EXPECT_TRUE(resolved.at("start_free").get<bool>()) << resolved.at("blocked_cells").dump();
    const auto & scenario = resolved.at("scenario");
    // B5 drives every one of them from home (the drive versions with --arm-pose home): the home
    // footprint also fits at the start and goal and keeps clear of the boxes and the workers.
    EXPECT_TRUE(mmn::start_is_free(map, home(), mmn::pose_of(scenario.at("start"))).free);
    EXPECT_TRUE(mmn::start_is_free(map, home(), mmn::pose_of(scenario.at("goal"))).free);
    EXPECT_EQ(mmn::obstacle_problems(map, scenario, home()), std::vector<std::string>{});
    EXPECT_EQ(mmn::mover_problems(map, scenario, home()), std::vector<std::string>{});
  }
  for (const std::string name : {"worker_late_crossing_nav", "worker_stops_in_lane_nav"}) {
    const auto scenario = config().resolve(name).at("scenario");
    EXPECT_EQ(scenario.at("arm_pose"), "home") << name;
    EXPECT_EQ(scenario.at("task"), "navigate_to_pose") << name;
    EXPECT_EQ(scenario.at("movers").size(), 1u) << name;
    EXPECT_FALSE(scenario.contains("obstacles")) << name;
  }
  // The drive version starts in vertical carry (B1/B2); the mission version starts in home (B3/B4).
  EXPECT_EQ(config().resolve("overhead_course_nav").at("scenario").at("arm_pose"), "vertical_carry");
  EXPECT_EQ(config().resolve("overhead_course_nav").at("scenario").at("task"), "navigate_to_pose");
  EXPECT_EQ(config().resolve("overhead_course_mission").at("scenario").at("arm_pose"), "home");
  EXPECT_EQ(config().resolve("overhead_course_mission").at("scenario").at("task"), "mission");
  // The worker variants are the course plus one worker.
  for (const std::string base : {"overhead_course_nav", "overhead_course_mission"}) {
    const auto course = config().resolve(base).at("scenario");
    auto with_worker = config().resolve(base.substr(0, 15) + "_worker" + base.substr(15)).at("scenario");
    EXPECT_EQ(with_worker.at("movers").size(), 1u) << base;
    EXPECT_FALSE(course.contains("movers")) << base;
    for (const char * key : {"start", "goal", "obstacles", "arm_pose", "task"}) {
      EXPECT_EQ(with_worker.at(key), course.at(key)) << base << " " << key;
    }
  }
}

TEST(ScenarioSpec, OverheadCourseBeamFloatsAboveTheBaseBand)
{
  // Exactly one box floats (the beam): above the 0.60 m base band, so B5's route passes under it,
  // and below 2.0 m, so the B1-B4 band (0.05-2.0 m) sees a wall.
  const auto scenario = config().resolve("overhead_course_nav").at("scenario");
  int floating = 0;
  for (const auto & obstacle : scenario.at("obstacles")) {
    const double z = obstacle.value("z", 0.0);
    if (z == 0.0) continue;
    ++floating;
    EXPECT_EQ(obstacle.at("name"), "beam");
    EXPECT_GE(z, 0.60);
    EXPECT_LT(z, 2.0);
  }
  EXPECT_EQ(floating, 1);
}

TEST(ScenarioSpec, ArmPoseOverrideUsesThatPoseAndItsProfile)
{
  // run_nav_scenario.py --arm-pose: B5 drives overhead_course_nav from home.
  const auto resolved = config().resolve("overhead_course_nav", std::string("home"));
  EXPECT_EQ(resolved.at("scenario").at("arm_pose"), "home");
  EXPECT_EQ(resolved.at("scenario").at("footprint_profile"), "home");
  EXPECT_EQ(mmn::polygon_of(resolved.at("polygon")), home());
  EXPECT_TRUE(resolved.at("start_free").get<bool>());
  EXPECT_EQ(config().resolve("overhead_course_nav").at("scenario").at("arm_pose"), "vertical_carry");
  // B5 with the bent carry: its profile is home's polygon, so the home drives fit it too.
  for (const std::string name : {"overhead_course_nav", "narrow_gate_home_nav"}) {
    const auto carry = config().resolve(name, std::string("carry"));
    EXPECT_EQ(carry.at("scenario").at("arm_pose"), "carry") << name;
    EXPECT_EQ(carry.at("scenario").at("footprint_profile"), "carry") << name;
    EXPECT_EQ(mmn::polygon_of(carry.at("polygon")), home()) << name;
    EXPECT_TRUE(carry.at("start_free").get<bool>()) << name;
  }
  // Only a profile that describes a qualified arm pose of the same name qualifies.
  EXPECT_THROW(config().resolve("overhead_course_nav", std::string("base_only")), mmn::InvalidScenario);
  EXPECT_THROW(config().resolve("overhead_course_nav", std::string("no_such_pose")), mmn::InvalidScenario);
}

namespace
{
namespace fs = std::filesystem;

// A temporary package root with two tiny 20 x 20 cell sites; "site_b" has one occupied cell
// at (2.0, 2.0) m that the default site lacks.
class ScenarioSites : public ::testing::Test
{
protected:
  void SetUp() override
  {
    root_ = fs::temp_directory_path() / ("scenario_sites_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) +
                                         "_" + ::testing::UnitTest::GetInstance()->current_test_info()->name());
    fs::remove_all(root_);
    fs::create_directories(root_ / "config");
    fs::create_directories(root_ / "maps");
    fs::copy_file(fs::path(PACKAGE_SOURCE_DIR) / "config/footprint_profiles.yaml", root_ / "config/footprint_profiles.yaml");
    write_site("construction_site", "Assets/Scenes/A.unity", false);
    write_site("site_b", "Assets/Scenes/B.unity", true);
    write("config/scenarios.yaml", "scenarios:\n" + scenario("a_nav"));
    write("config/scenarios_site_b.yaml", "site: site_b\nscenarios:\n" + scenario("b_nav"));
  }
  void TearDown() override { fs::remove_all(root_); }

  void write(const std::string & relative, const std::string & text) const
  {
    std::ofstream(root_ / relative, std::ios::binary) << text;
  }
  static std::string scenario(const std::string & name)
  {
    return "  " + name + ":\n    arm_pose: home\n    footprint_profile: home\n    task: compute_path\n"
           "    planners: [GridBased]\n    start: [2.0, 2.0, 0.0]\n    goal: [2.5, 2.0, 0.0]\n";
  }
  void write_site(const std::string & site, const std::string & scene, bool occupied_centre) const
  {
    write("maps/" + site + ".yaml", "image: " + site + ".pgm\nresolution: 0.2\norigin: [0.0, 0.0, 0.0]\n");
    write("maps/" + site + ".metadata.json", "{\"sourceScene\": \"" + scene + "\"}");
    std::string pixels(400, static_cast<char>(254));
    if (occupied_centre) pixels[(19 - 10) * 20 + 10] = 0;  // cell (col 10, row 10)
    write("maps/" + site + ".pgm", "P5\n20 20\n255\n" + pixels);
  }
  fs::path root_;
};
}  // namespace

TEST_F(ScenarioSites, FileWithoutSiteIsDefault)
{
  EXPECT_EQ(mmn::ScenarioConfig(root_.string()).site_of("a_nav"), "construction_site");
}

TEST_F(ScenarioSites, FileSiteIsUsed)
{
  const auto resolved = mmn::ScenarioConfig(root_.string()).resolve("b_nav");
  EXPECT_EQ(resolved.at("site"), "site_b");
  EXPECT_EQ(resolved.at("scene"), "Assets/Scenes/B.unity");
  EXPECT_EQ(resolved.at("disturbances"), false);
}

TEST_F(ScenarioSites, NamesSpanAllFiles)
{
  EXPECT_EQ(mmn::ScenarioConfig(root_.string()).names(), (std::vector<std::string>{"a_nav", "b_nav"}));
}

TEST_F(ScenarioSites, NamesOfOneSite)
{
  const mmn::ScenarioConfig config(root_.string());
  EXPECT_EQ(config.names("construction_site"), (std::vector<std::string>{"a_nav"}));
  EXPECT_EQ(config.names("site_b"), (std::vector<std::string>{"b_nav"}));
  EXPECT_TRUE(config.names("no_such_site").empty());
}

TEST_F(ScenarioSites, DuplicateNameThrows)
{
  write("config/scenarios_site_b.yaml", "site: site_b\nscenarios:\n" + scenario("a_nav") + scenario("b_nav"));
  try {
    mmn::ScenarioConfig(root_.string()).resolve("a_nav");
    FAIL() << "expected InvalidScenario";
  } catch (const mmn::InvalidScenario & error) {
    const std::string message = error.what();
    EXPECT_NE(message.find("scenarios.yaml"), std::string::npos) << message;
    EXPECT_NE(message.find("scenarios_site_b.yaml"), std::string::npos) << message;
  }
}

TEST_F(ScenarioSites, ChecksUseTheScenarioSitesMap)
{
  const mmn::ScenarioConfig config(root_.string());
  EXPECT_TRUE(config.resolve("a_nav").at("start_free").get<bool>());
  EXPECT_FALSE(config.resolve("b_nav").at("start_free").get<bool>());
}

// The V2 scenario set (spec Section 6; Phase 4B-A adds v2_gate_right_swing_nav and removes the two Tier 2 terrain
// scenarios, user decision 2026-10-22; the Section 10A low passes add two; Phase 5A adds v2_door_then_beam_nav; the
// perception phase adds v2_unknown_pallet_nav and v2_worker_cuts_in_nav; Phase 5C adds v2_worker_walks_in_nav and the two
// hallway cells; its whole-branch review: the third hallway cell): 28 scenarios named v2_*. resolve() checks the obstacles, movers
// and mission steps and reports start and goal free for the scenario's own footprint profile.
TEST(ScenarioSet, InstalledV2ScenariosResolve)
{
  const auto names = config().names();
  size_t count = 0;
  for (const auto & name : names) {
    if (name.rfind("v2_", 0) != 0) continue;
    ++count;
    SCOPED_TRACE(name);
    const auto resolved = config().resolve(name);
    EXPECT_EQ(resolved.at("site"), "construction_site_v2");
    EXPECT_TRUE(resolved.at("start_free").get<bool>()) << resolved.at("blocked_cells").dump();
    EXPECT_FALSE(resolved.at("scenario").at("description").get<std::string>().empty());
    // Every V2 scenario starts in the bent carry pose (user decision 2026-10-17).
    EXPECT_EQ(resolved.at("scenario").at("arm_pose"), "carry");
    EXPECT_EQ(resolved.at("scenario").at("footprint_profile"), "carry");
    // Terrain testing is removed for now (featureless ground): no scenario switches the Tier 2 disturbances on.
    EXPECT_FALSE(resolved.at("disturbances").get<bool>());
  }
  EXPECT_EQ(count, 28u);
  EXPECT_NE(std::find(names.begin(), names.end(), "open_space"), names.end());  // V1 stays listed
}

// Campaign revision (design 5.1-5.3; review of Tasks 8 and 9): the site-V2 scenarios named outside v2_* (the tilted
// cells, their test fixture and the showcase: B1-B4's tools do not take turned obstacles) resolve as the v2_ ones do,
// start and goal free for the carry footprint among their own obstacles.
TEST(ScenarioSet, TheSiteV2ScenariosOutsideTheV2NamesResolve)
{
  const auto names = config().names();
  for (const std::string name : {"tilt_beam_nav", "tilt_gap_nav", "tilt_fixture_nav", "showcase_nav"}) {
    SCOPED_TRACE(name);
    ASSERT_NE(std::find(names.begin(), names.end(), name), names.end());
    const auto resolved = config().resolve(name);
    EXPECT_EQ(resolved.at("site"), "construction_site_v2");
    EXPECT_TRUE(resolved.at("start_free").get<bool>()) << resolved.at("blocked_cells").dump();
    EXPECT_FALSE(resolved.at("scenario").at("description").get<std::string>().empty());
    EXPECT_EQ(resolved.at("scenario").at("arm_pose"), "carry");
    EXPECT_EQ(resolved.at("scenario").at("footprint_profile"), "carry");
    EXPECT_FALSE(resolved.at("disturbances").get<bool>());
  }
}

// Phase 5A sequencing (spec Section 5.3): a 1.05 m gate on the route, walled off to the yard's north edge and to store
// Row1 so no local detour skips it (Task 3 review), then 1.3 m (centres) behind it a 1.23 m beam.
TEST(ScenarioSet, DoorThenBeamPutsTheBeamRightBehindAWalledGate)
{
  const auto scenario = config().resolve("v2_door_then_beam_nav").at("scenario");
  EXPECT_EQ(scenario.at("start"), mmn::Json::parse("[-6.0, -8.9, 0.0]"));
  EXPECT_EQ(scenario.at("goal"), mmn::Json::parse("[3.0, -8.9, 0.0]"));
  std::map<std::string, mmn::Json> o;
  for (const auto & item : scenario.at("obstacles")) o[item.at("name").get<std::string>()] = item;
  ASSERT_EQ(o.size(), 7u);
  auto lo = [&](const std::string & n, const char * a, const char * size) {
    return o.at(n).at(a).get<double>() - 0.5 * o.at(n).at(size).get<double>();
  };
  auto hi = [&](const std::string & n, const char * a, const char * size) {
    return o.at(n).at(a).get<double>() + 0.5 * o.at(n).at(size).get<double>();
  };
  // The opening: between the posts' inner faces, centred on the route (y -8.9).
  const double north_face = lo("gate_post_left", "y", "size_y"), south_face = hi("gate_post_right", "y", "size_y");
  EXPECT_NEAR(north_face - south_face, 1.05, 1e-9);
  EXPECT_NEAR(0.5 * (north_face + south_face), -8.9, 1e-9);
  EXPECT_DOUBLE_EQ(o.at("gate_post_left").at("x").get<double>(), o.at("gate_post_right").at("x").get<double>());
  // The walls continue the posts in the gate plane: north to the yard edge (y -2.6, two boxes: at most 5 m each),
  // south to Row1 (face y -10.915).
  for (const char * wall : {"gate_wall_north", "gate_wall_north_2", "gate_wall_south"}) {
    EXPECT_DOUBLE_EQ(o.at(wall).at("x").get<double>(), o.at("gate_post_left").at("x").get<double>()) << wall;
    EXPECT_GE(o.at(wall).at("height").get<double>(), 2.0) << wall;
  }
  EXPECT_NEAR(lo("gate_wall_north", "y", "size_y"), hi("gate_post_left", "y", "size_y"), 1e-9);
  EXPECT_NEAR(lo("gate_wall_north_2", "y", "size_y"), hi("gate_wall_north", "y", "size_y"), 1e-9);
  EXPECT_GE(hi("gate_wall_north_2", "y", "size_y"), -2.6);
  EXPECT_NEAR(hi("gate_wall_south", "y", "size_y"), lo("gate_post_right", "y", "size_y"), 1e-9);
  EXPECT_LE(lo("gate_wall_south", "y", "size_y"), -10.8);
  // The beam: bottom 1.23 m, 1.3 m (centres) behind the gate, spanning the opening ...
  const auto & beam = o.at("low_beam");
  EXPECT_NEAR(beam.at("x").get<double>() - o.at("gate_post_left").at("x").get<double>(), 1.3, 1e-9);
  EXPECT_NEAR(beam.at("z").get<double>(), 1.23, 1e-9);
  // ... and the walled width: from Row1 to the yard edge (two boxes), so no detour round its end skips it.
  EXPECT_LE(lo("low_beam", "y", "size_y"), lo("gate_wall_south", "y", "size_y") + 1e-9);
  EXPECT_NEAR(lo("low_beam_2", "y", "size_y"), hi("low_beam", "y", "size_y"), 1e-9);
  EXPECT_GE(hi("low_beam_2", "y", "size_y"), hi("gate_wall_north_2", "y", "size_y") - 1e-9);
  EXPECT_DOUBLE_EQ(o.at("low_beam_2").at("x").get<double>(), beam.at("x").get<double>());
  EXPECT_DOUBLE_EQ(o.at("low_beam_2").at("z").get<double>(), beam.at("z").get<double>());
}

TEST(EffectiveSite, EmptyRequestTakesScenarioSite)
{
  EXPECT_EQ(mmn::effective_site("", std::string("construction_site_v2")), "construction_site_v2");
  EXPECT_EQ(mmn::effective_site("construction_site_v2", std::string("construction_site_v2")),
            "construction_site_v2");
}

TEST(EffectiveSite, NoScenarioTakesRequestOrDefault)
{
  EXPECT_EQ(mmn::effective_site("", std::nullopt), "construction_site");
  EXPECT_EQ(mmn::effective_site("construction_site_v2", std::nullopt), "construction_site_v2");
}

TEST(EffectiveSite, MismatchThrows)
{
  EXPECT_THROW(mmn::effective_site("construction_site", std::string("construction_site_v2")),
               mmn::InvalidScenario);
}

TEST(EffectiveSite, BoxesFileLivesInTheSiteMaps)
{
  EXPECT_EQ(mmn::site_boxes_file("/root", "construction_site_v2"), "/root/maps/construction_site_v2.boxes.yaml");
}

TEST(EffectiveSite, ExtentOfTheMap)
{
  mmn::StaticMap map{0.05, -25.0, -20.0, 1000, 800, {}};
  const auto extent = mmn::extent_of(map);
  EXPECT_DOUBLE_EQ(extent.min_x, -25.0);
  EXPECT_DOUBLE_EQ(extent.min_y, -20.0);
  EXPECT_DOUBLE_EQ(extent.max_x, 25.0);
  EXPECT_DOUBLE_EQ(extent.max_y, 20.0);
}
