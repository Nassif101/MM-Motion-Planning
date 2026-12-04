// Perception plan Task 4 (docs/superpowers/plans/2026-12-01-perception.md): the perception in the session's loop.
// In the perceived condition every drained scan goes through the pipeline; its boxes reach B5's and F2's world after
// confirmation and the simulated latency; a route through a newly confirmed obstacle is re-planned.
#include <gtest/gtest.h>

#include <algorithm>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "mobile_manipulator_campaign/session.hpp"
#include "mobile_manipulator_mpc/collision.hpp"
#include "mobile_manipulator_plant/frames.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmm = mobile_manipulator_mpc;
namespace mmp = mobile_manipulator_plant;
namespace mr = mobile_manipulator_routing;
using json = nlohmann::json;
using mmc::PerceptionCondition;

namespace
{
mmc::SessionConfig perceived(bool generated = false)
{
  mmc::SessionConfig c;
  c.queue_frames = true;
  c.perception = PerceptionCondition::Perceived;
  c.lidar = true;
  c.generated_routes = generated;
  c.auto_goal = generated;
  return c;
}

std::vector<mmm::ObstacleBox> perceived_boxes(const mmc::Session & s)
{
  std::vector<mmm::ObstacleBox> boxes;
  for (const auto & box : s.world()->statics())
    if (box.name.rfind("perceived/", 0) == 0) boxes.push_back(box);
  return boxes;
}

std::vector<std::pair<mmp::FrameType, json>> headers(mmc::Session & s)
{
  std::vector<std::pair<mmp::FrameType, json>> out;
  for (const auto & f : s.take_frames()) {
    mmp::FrameType type{};
    json h;
    std::vector<std::vector<float>> blocks;
    size_t used = 0;
    if (mmp::decode(f, type, h, blocks, used)) out.emplace_back(type, h);
  }
  return out;
}

std::string read_file(const std::string & path)
{
  std::ifstream in(path);
  std::stringstream s;
  s << in.rdbuf();
  return s.str();
}
mmm::CollisionModel collision_model()
{
  const std::string urdf = read_file(ament_index_cpp::get_package_share_directory("mobile_manipulator_description") +
                                     "/urdf/mobile_manipulator.urdf");
  const auto payload = nlohmann::ordered_json::parse(read_file(
    ament_index_cpp::get_package_share_directory("mobile_manipulator_control") + "/config/qualified_payload.json"));
  return mmm::CollisionModel(mobile_manipulator_geometry::load_primitives(urdf, mobile_manipulator_geometry::payload_from_json(payload)),
                             mmm::CollisionConfig{});
}

// the session's events until the goal ends (reached, failed or timed out) or the simulation time limit passes
std::vector<json> run_to_goal(mmc::Session & s, double limit_s)
{
  std::vector<json> events;
  bool ended = false;
  while (s.time() < limit_s && !ended) {
    s.advance();
    for (auto & e : s.take_events()) {
      const std::string name = e.at("event");
      ended |= name == "goal_reached" || name == "failed" || name == "timeout";
      events.push_back(std::move(e));
    }
  }
  return events;
}

std::vector<std::string> names_of(const std::vector<json> & events)
{
  std::vector<std::string> names;
  for (const auto & e : events) names.push_back(e.at("event").get<std::string>());
  return names;
}

// the route planner's footprint polygon (the summary's routing fingerprint)
std::vector<Eigen::Vector2d> footprint_of(const mmc::Session & s)
{
  std::vector<Eigen::Vector2d> polygon;
  const json summary = s.summary();
  for (const auto & p : summary.at("routing").at("costmap_footprint")) polygon.emplace_back(p[0].get<double>(), p[1].get<double>());
  return polygon;
}

// whether the convex footprint at `pose` (x, y, yaw) touches the axis-aligned rectangle [lo, hi] (separating axes)
bool footprint_touches(const std::vector<Eigen::Vector2d> & footprint, const Eigen::Vector3d & pose, const Eigen::Vector2d & lo,
                       const Eigen::Vector2d & hi)
{
  std::vector<Eigen::Vector2d> world;
  const Eigen::Rotation2Dd turn(pose.z());
  for (const auto & p : footprint) world.push_back(pose.head<2>() + turn * p);
  const std::vector<Eigen::Vector2d> box = {lo, Eigen::Vector2d(hi.x(), lo.y()), hi, Eigen::Vector2d(lo.x(), hi.y())};
  const auto separated = [&](const Eigen::Vector2d & axis) {
    double a0 = 1e300, a1 = -1e300, b0 = 1e300, b1 = -1e300;
    for (const auto & p : world) { a0 = std::min(a0, axis.dot(p)); a1 = std::max(a1, axis.dot(p)); }
    for (const auto & p : box) { b0 = std::min(b0, axis.dot(p)); b1 = std::max(b1, axis.dot(p)); }
    return a1 < b0 || b1 < a0;
  };
  if (separated(Eigen::Vector2d::UnitX()) || separated(Eigen::Vector2d::UnitY())) return false;
  for (std::size_t i = 0; i < world.size(); ++i) {
    const Eigen::Vector2d edge = world[(i + 1) % world.size()] - world[i];
    if (separated(Eigen::Vector2d(-edge.y(), edge.x()))) return false;
  }
  return true;
}
}  // namespace

TEST(Session, PerceivedBoxReachesB5AfterConfirmationAndLatency)
{
  // the pallet stands 4.4 m ahead of the start, inside the lidar's range from the first scan; it is confirmed after
  // confirm_s (2 s) and reaches the planners' world latency_s (0.1 s) after that scan
  mmc::Session s(perceived());
  s.reset("v2_unknown_pallet_nav", "", std::nullopt, 1);
  ASSERT_NE(s.perception(), nullptr);
  double first_seen = -1.0;
  for (int k = 0; k < 250 && s.step_cycle(); ++k) {
    const bool has = !perceived_boxes(s).empty();
    if (has && first_seen < 0.0) first_seen = s.time();
    if (s.time() < 2.0) EXPECT_FALSE(has) << s.time();  // nothing can be confirmed before confirm_s
  }
  ASSERT_GT(first_seen, 0.0) << "no perceived box within 5 s";
  EXPECT_GE(first_seen, 2.1 - 1e-9);
  EXPECT_LT(first_seen, 3.5);
  // the boxes are the pallet's (1.2 x 0.8 x 1.0 m at (0, -5.5)), within a voxel and the noise
  for (const auto & box : perceived_boxes(s)) {
    const Eigen::Vector3d lo = box.pose.translation() - box.size / 2.0, hi = box.pose.translation() + box.size / 2.0;
    EXPECT_GT(lo.x(), -0.75) << box.name;
    EXPECT_LT(hi.x(), 0.75) << box.name;
    EXPECT_GT(lo.y(), -6.05) << box.name;
    EXPECT_LT(hi.y(), -4.95) << box.name;
    EXPECT_LT(hi.z(), 1.15) << box.name;
  }
  // the feed is what put them there, and the true pallet never entered the world
  EXPECT_EQ(perceived_boxes(s).size(), s.perception_feed()->boxes().size());
  const auto & statics = s.world()->statics();
  EXPECT_TRUE(std::none_of(statics.begin(), statics.end(), [](const auto & b) { return b.name == "pallet"; }));
}

TEST(Session, GivenConditionNeverRunsPerception)
{
  mmc::SessionConfig c;
  c.queue_frames = true;
  c.lidar = true;
  mmc::Session s(c);
  s.reset("v2_unknown_pallet_nav", "", std::nullopt, 1);
  for (int k = 0; k < 150 && s.step_cycle(); ++k) {}
  EXPECT_EQ(s.perception(), nullptr);
  EXPECT_EQ(s.perception_feed(), nullptr);
  for (const auto & [type, h] : headers(s)) EXPECT_FALSE(h.contains("perception")) << h.dump();
  EXPECT_FALSE(s.summary().contains("perception_stats"));
  EXPECT_GT(s.observation_counts().scans, 10u);  // the observations still queue for an outside consumer
}

TEST(Session, PerceivedFramesCarryThePerceptionsCountsAndRunsRepeatExactly)
{
  const auto run = [] {
    mmc::Session s(perceived());
    s.reset("v2_unknown_pallet_nav", "", std::nullopt, 3);
    for (int k = 0; k < 200 && s.step_cycle(); ++k) {}
    auto frames = s.take_frames();
    frames.erase(frames.begin());  // the Hello carries the host's provenance
    return std::make_pair(frames, s.summary());
  };
  const auto [first, summary] = run();
  const auto [second, summary_again] = run();
  EXPECT_EQ(first, second);  // no wall-clock value in a frame
  int with_counts = 0, boxes = 0;
  for (const auto & f : first) {
    mmp::FrameType type{};
    json h;
    std::vector<std::vector<float>> blocks;
    size_t used = 0;
    ASSERT_TRUE(mmp::decode(f, type, h, blocks, used));
    if (type != mmp::FrameType::State || !h.contains("perception")) continue;
    ++with_counts;
    const auto & p = h.at("perception");
    for (const char * key : {"scan_end", "boxes", "tracks", "unexplained", "self", "known"}) EXPECT_TRUE(p.contains(key)) << key;
    EXPECT_FALSE(p.contains("ms"));
    boxes = std::max(boxes, p.at("boxes").get<int>());
  }
  EXPECT_GT(with_counts, 30);  // a scan every 0.1 s over 4 s
  EXPECT_GT(boxes, 0);
  // the wall time lives in the summary only
  const auto & stats = summary.at("perception_stats");
  EXPECT_GT(stats.at("scans").get<int>(), 30);
  EXPECT_GT(stats.at("ms_p99").get<double>(), 0.0);
  EXPECT_GE(stats.at("ms_p99").get<double>(), stats.at("ms_p50").get<double>());
  EXPECT_GT(stats.at("boxes_max").get<int>(), 0);
  EXPECT_GT(stats.at("applied").get<int>(), 10);
}

TEST(Session, RouteThroughANewObstacleIsReplanned)
{
  // generated routes: the first route runs straight through the pallet nobody told the planner about; once the lidar
  // has confirmed it the route map changes, the route is found blocked and re-planned, and the robot goes round it
  mmc::Session s(perceived(true));
  s.reset("v2_unknown_pallet_nav", "", std::nullopt, 1);
  const auto events = run_to_goal(s, 150.0);
  const auto names = names_of(events);
  EXPECT_EQ(names.back(), "goal_reached");
  EXPECT_EQ(s.summary().value("plant_contacts", -1), 0);
  EXPECT_GT(s.routing_grid()->revision(), 1u);

  // the first route runs through the true pallet (1.2 x 0.8 m at (0, -5.5)); the route adopted after the re-plan has
  // no pose whose footprint touches it. Mutant: the planner not rebuilt for the re-plan's search, which is then stale
  // against the new map (the goal fails).
  const auto footprint = footprint_of(s);
  const auto touches_pallet = [&](const json & route) {
    return std::any_of(route.at("path").begin(), route.at("path").end(), [&](const json & p) {
      return footprint_touches(footprint, Eigen::Vector3d(p[0].get<double>(), p[1].get<double>(), p[2].get<double>()),
                               Eigen::Vector2d(-0.6, -5.9), Eigen::Vector2d(0.6, -5.1));
    });
  };
  std::vector<json> accepted;
  for (const auto & e : events)
    if (e.at("event") == "route_accepted") accepted.push_back(e);
  ASSERT_EQ(accepted.size(), 2u) << "the first route and the one round the pallet";
  EXPECT_TRUE(touches_pallet(accepted.front()));
  EXPECT_FALSE(touches_pallet(accepted.back()));

  // one layer blocks the first route; the layers that follow the re-plan (the pallet's far faces come into view as the
  // robot passes) do not block the route round it, which is kept: no further invalidation, no third route. Mutant:
  // `blocked = true` for every layer.
  EXPECT_EQ(std::count(names.begin(), names.end(), "route_invalidated"), 1);
  const auto second = std::find(names.rbegin(), names.rend(), "route_accepted").base() - names.begin();
  int kept = 0;
  for (std::size_t i = static_cast<std::size_t>(second); i < events.size(); ++i)
    if (names[i] == "route_layer") {
      EXPECT_FALSE(events[i].at("route_blocked").get<bool>()) << events[i].dump();
      ++kept;
    }
  EXPECT_GT(kept, 0) << "no layer arrived after the re-plan: the kept route is not tested";

  // review I4: the route layer's wall time is in the summary (never in a frame), and the Smac planner is rebuilt for
  // a search only, not for every layer. Mutant: the planner rebuilt in apply_route_layer (one rebuild per layer).
  const auto stats = s.summary().at("perception_stats");
  const long layers = std::count(names.begin(), names.end(), "route_layer");
  EXPECT_EQ(stats.at("route_layers").get<long>(), layers);
  EXPECT_GT(stats.at("route_layer_ms_p50").get<double>(), 0.0);
  EXPECT_GE(stats.at("route_layer_ms_max").get<double>(), stats.at("route_layer_ms_p50").get<double>());
  EXPECT_GE(stats.at("route_planner_rebuilds").get<long>(), 1);
  EXPECT_LE(stats.at("route_planner_rebuilds").get<long>(), 3);
  EXPECT_GT(layers, 3 * stats.at("route_planner_rebuilds").get<long>());
  std::cout << "route layers " << layers << ", ms p50 " << stats.at("route_layer_ms_p50") << " max "
            << stats.at("route_layer_ms_max") << ", planner rebuilds " << stats.at("route_planner_rebuilds") << " (max "
            << stats.at("route_planner_ms_max") << " ms)\n";
}

TEST(Session, NoPerceivedBoxInsideTheRobot)
{
  // the low beam: the arm lowers the panel under a beam the lidar has to find first; whatever is perceived, no box
  // may come from the robot or the panel themselves (a box would sit inside them)
  mmc::Session s(perceived());
  s.reset("v2_low_beam_123_nav", "", std::nullopt, 1);
  const mmm::CollisionModel collision = collision_model();
  double closest = 1e9;
  size_t most = 0;
  for (int k = 0; k < 1500 && s.step_cycle(); ++k) {
    const auto boxes = perceived_boxes(s);
    most = std::max(most, boxes.size());
    if (boxes.empty()) continue;
    if (const auto nearest = collision.nearest(s.plant().measured(), boxes)) closest = std::min(closest, nearest->distance);
  }
  EXPECT_GT(most, 0u);       // the beam was perceived
  EXPECT_GT(closest, 0.0);   // and nothing perceived ever overlapped the robot
}

TEST(Session, PerceptionPersistsAcrossGoalsAndClearsOnReset)
{
  mmc::Session s(perceived());
  s.reset("v2_unknown_pallet_nav", "", std::nullopt, 1);
  for (int k = 0; k < 200 && s.step_cycle(); ++k) {}
  const size_t before = perceived_boxes(s).size();
  ASSERT_GT(before, 0u);
  // a new goal: a new executor, whose world starts from the known boxes; the next cycle has the perceived ones again
  const auto & x = s.plant().state();
  s.set_goal({x(0) - 1.0, x(1), x(2)});
  ASSERT_TRUE(s.step_cycle());
  EXPECT_EQ(perceived_boxes(s).size(), before);
  EXPECT_FALSE(s.perception()->layer().occupied().empty());
  // a reset starts from nothing
  s.reset("v2_unknown_pallet_nav", "", std::nullopt, 1);
  ASSERT_TRUE(s.step_cycle());
  EXPECT_TRUE(perceived_boxes(s).empty());
  EXPECT_TRUE(s.perception()->layer().occupied().empty());
  EXPECT_EQ(s.perception_feed()->applied(), 0u);
}

TEST(Session, TheAuditFindsThePalletAndNoPhantom)
{
  // perception plan Task 5: the run's summary judges the perception against the plant's truth
  mmc::Session s(perceived());
  s.reset("v2_unknown_pallet_nav", "", std::nullopt, 1);
  for (int k = 0; k < 250 && s.step_cycle(); ++k) {}
  const auto audit = s.summary().at("perception_audit");
  EXPECT_EQ(audit.at("phantom_boxes"), 0) << audit.dump();
  ASSERT_FALSE(audit.at("first_return_s").at("pallet").is_null()) << audit.dump();
  EXPECT_LT(audit.at("first_return_s").at("pallet").get<double>(), 0.35);  // in range from the start
  ASSERT_FALSE(audit.at("detection_delay_s").at("pallet").is_null()) << audit.dump();
  EXPECT_GE(audit.at("detection_delay_s").at("pallet").get<double>(), 2.0);  // confirm_s and the latency at least
  EXPECT_LT(audit.at("detection_delay_s").at("pallet").get<double>(), 3.5);
  // the given condition has no audit
  mmc::SessionConfig given;
  given.queue_frames = true;
  mmc::Session g(given);
  g.reset("v2_unknown_pallet_nav", "", std::nullopt, 1);
  EXPECT_FALSE(g.summary().contains("perception_audit"));
}

TEST(RouteIndex, MovesForwardWithinTheWindowOnly)
{
  // review M1. A dead end: 3 m east, then back west on a line 5 cm beside the way out (poses every 5 cm).
  std::vector<mr::Pose2> route;
  for (int i = 0; i <= 60; ++i) route.push_back({0.05 * i, 0.0, 0.0});
  for (int i = 60; i >= 0; --i) route.push_back({0.05 * i, 0.05, M_PI});
  // the robot 1 m along the way out and 4 cm to its left: the way back passes closer (1 cm) than the way out (4 cm)
  const mr::Pose2 here{1.0, 0.04, 0.0};
  // Mutant: the nearest pose of the whole route (index 101, on the way back), which drops the 4 m to the dead end and
  // back from the check
  EXPECT_EQ(mmc::route_index_ahead(route, 18, here, 0.25), 20u);
  // never back. Mutant: the search from the route's start
  EXPECT_EQ(mmc::route_index_ahead(route, 30, here, 0.25), 30u);
  // the window is route length from `from`: 5 poses ahead at 0.25 m. Mutant: no window
  EXPECT_EQ(mmc::route_index_ahead(route, 10, here, 0.25), 15u);
  // sparse poses: the next one is looked at whatever the window. Mutant: the window tested before the first step
  EXPECT_EQ(mmc::route_index_ahead({{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}}, 0, {1.1, 0.0, 0.0}, 0.25), 1u);
  // the ends
  EXPECT_EQ(mmc::route_index_ahead(route, 500, here, 0.25), route.size() - 1);
  EXPECT_EQ(mmc::route_index_ahead({}, 0, here, 0.25), 0u);
}

TEST(FootprintCells, AreTheCellsThePolygonTouchesAtThePose)
{
  // review I1: the cells cleared under the robot. 80 x 80 cells of 5 cm from (-2, -2); the base's rectangle.
  const int n = 80;
  const double r = 0.05;
  const auto grid = std::make_shared<const mr::GridSnapshot>(n, n, r, mr::Point2{-2.0, -2.0},
                                                             std::vector<mr::Cell>(static_cast<std::size_t>(n) * n, mr::Cell::Free));
  const std::vector<Eigen::Vector2d> rectangle = {{-0.46, -0.385}, {0.46, -0.385}, {0.46, 0.385}, {-0.46, 0.385}};
  mr::Polygon polygon;
  for (const auto & p : rectangle) polygon.push_back({p.x(), p.y()});
  const mr::FootprintChecker checker(grid, polygon);
  const mr::Pose2 pose{0.313, -0.207, 0.61};
  std::vector<std::size_t> expected;
  for (int y = 0; y < n; ++y)
    for (int x = 0; x < n; ++x) {
      const Eigen::Vector2d lo(-2.0 + x * r, -2.0 + y * r);
      if (footprint_touches(rectangle, {pose.x, pose.y, pose.yaw}, lo, lo + Eigen::Vector2d(r, r)))
        expected.push_back(static_cast<std::size_t>(y) * n + x);
    }
  ASSERT_GT(expected.size(), 283u);  // more cells than the rectangle's area alone
  // Mutants: the polygon at the centre of the robot's cell instead of at the pose (2.5 cm off); the yaw dropped
  EXPECT_EQ(mmc::footprint_cells(*grid, checker, pose), expected);
  EXPECT_TRUE(mmc::footprint_cells(*grid, checker, {50.0, 0.0, 0.0}).empty());  // off the map
}

namespace
{
// a generated perceived session in the open yard, the robot at (-5, -5.5) heading east (x = -5 and y = -5.5 are cell
// boundaries of the 5 cm route map), no goal yet
std::unique_ptr<mmc::Session> yard_session()
{
  auto c = perceived(true);
  c.auto_goal = false;
  auto s = std::make_unique<mmc::Session>(c);
  s->reset("v2_open_yard_nav", "", mmp::Pose2{-5.0, -5.5, 0.0}, 1);
  return s;
}

mmc::GoalSubmission east_goal(const mmc::Session & s, double x)
{
  return {s.goal_manager().epoch(), "test", 1, {x, -5.5, 0.0}, 120.0};
}
}  // namespace

TEST(Session, AnObstacleOnThePartOfTheRouteAlreadyDrivenKeepsTheRoute)
{
  // review I5: a route the new layer does not block is kept. The route turns left out of the start and ends 2.5 m
  // north-west of it (the lidar does not see straight behind the robot; from the route's last leg the start is on its
  // left). After 9 s a body (0.6 x 0.6 x 1.8 m, the plant's only: the planners learn of it through the lidar) is put
  // where the robot started. Its layers arrive while the route is tracked; the part still to drive is clear.
  auto session = yard_session();
  mmc::Session & s = *session;
  ASSERT_EQ(s.submit_goal({s.goal_manager().epoch(), "test", 1, {-6.5, -3.5, M_PI}, 120.0}).action, mmc::GoalAction::Accepted);
  std::vector<json> events;
  while (s.time() < 9.0) {
    s.advance();
    for (auto & e : s.take_events()) events.push_back(std::move(e));
  }
  s.move_body("reserved/0", {-5.0, -5.5, 0.9}, 0.0);
  for (auto & e : run_to_goal(s, 60.0)) events.push_back(std::move(e));
  const auto names = names_of(events);
  EXPECT_EQ(names.back(), "goal_reached");
  EXPECT_EQ(s.summary().value("plant_contacts", -1), 0);
  // Mutants: `blocked = true` for every layer; the check from the route's start instead of from the robot (the body
  // stands on the route's first poses)
  int layers = 0;
  for (const auto & e : events)
    if (e.at("event") == "route_layer") {
      EXPECT_FALSE(e.at("route_blocked").get<bool>()) << e.dump();
      if (e.at("occupied_cells").get<long>() > 0) ++layers;
    }
  EXPECT_GT(layers, 0) << "the body never reached the route map: nothing was tested";
  EXPECT_EQ(std::count(names.begin(), names.end(), "route_invalidated"), 0);
  EXPECT_EQ(std::count(names.begin(), names.end(), "route_accepted"), 1);
  // the body's cells are in the route map, under the route's first pose
  const auto grid = s.routing_grid();
  const auto cell = grid->world_to_cell({-5.0, -5.22});  // 2 cm inside its north face, which the lidar saw
  ASSERT_TRUE(cell.has_value());
  EXPECT_EQ(grid->occupancy(cell->x, cell->y), mr::Cell::Occupied);
  const auto first = std::find_if(events.begin(), events.end(), [](const json & e) { return e.at("event") == "route_accepted"; });
  ASSERT_NE(first, events.end());
  const json start = first->at("path").front();
  EXPECT_TRUE(footprint_touches(footprint_of(s), Eigen::Vector3d(start[0].get<double>(), start[1].get<double>(), start[2].get<double>()),
                                Eigen::Vector2d(-5.3, -5.8), Eigen::Vector2d(-4.7, -5.2)));
}

TEST(Session, AnObstacleConfirmedUnderTheFootprintDoesNotFailTheGoal)
{
  // review I1: an obstacle confirmed late, the robot already beside it. A low body (its top at 0.9 m, under the
  // panel) stands 3 cm from the base's left side; the lidar confirms it while the robot is at rest, and its cells lie
  // under the route planner's footprint (the base's hull with 2 cm of padding, on 5 cm cells). A goal 4 m ahead then
  // has an occupied start. As Nav2's obstacle layer does, the cells under the robot do not count: the route is
  // planned and tracked (the route may sweep the cleared cells: keeping off the obstacle there is B5's part, as it is
  // the local planner's in Nav2). B5 holds while the perceived box is inside its 0.12 m base margin, which is not
  // changed here, so the body is taken away after 4 s more; the goal is then driven.
  auto session = yard_session();
  mmc::Session & s = *session;
  s.move_body("reserved/0", {-5.0, -4.805, 0.0}, 0.0);  // x -5.3 to -4.7 (within the base's length), y from -5.105
  std::vector<json> events;
  const auto advance_to = [&](double t) {
    while (s.time() < t) {
      s.advance();
      for (auto & e : s.take_events()) events.push_back(std::move(e));
    }
  };
  advance_to(4.0);
  // the perception's route layer has cells under the robot (the layer as the perception gives it, whatever the session
  // makes of it)
  const auto footprint = footprint_of(s);
  const auto grid = s.routing_grid();
  const auto layer = mobile_manipulator_perception::route_cells(s.perception()->layer(), *grid);
  const Eigen::Vector3d pose = s.plant().state().head<3>();
  int under = 0;
  for (int y = 0; y < grid->height(); ++y)
    for (int x = 0; x < grid->width(); ++x) {
      if (layer[static_cast<std::size_t>(y) * grid->width() + x] != mr::Cell::Occupied) continue;
      const Eigen::Vector2d lo(grid->origin().x + x * grid->resolution(), grid->origin().y + y * grid->resolution());
      if (footprint_touches(footprint, pose, lo, lo + Eigen::Vector2d::Constant(grid->resolution()))) ++under;
    }
  ASSERT_GT(under, 0) << "no observed cell under the robot: nothing is tested";
  EXPECT_EQ(s.summary().value("plant_contacts", -1), 0);
  ASSERT_EQ(s.submit_goal(east_goal(s, -1.0)).action, mmc::GoalAction::Accepted);
  advance_to(8.0);
  // Mutants: the cells under the robot not cleared (the goal fails at once: "invalid_start: start_occupied"); the
  // adoption connector's turn towards the search's start, 1e-6 m away, swept in the check (the body blocks it: a
  // re-plan every tick, no route); the tracked route keeping that turn (every later layer finds the route blocked)
  auto names = names_of(events);
  ASSERT_EQ(std::count(names.begin(), names.end(), "failed"), 0) << events.back().dump();
  EXPECT_EQ(std::count(names.begin(), names.end(), "route_accepted"), 1);
  EXPECT_EQ(std::count(names.begin(), names.end(), "route_invalidated"), 0);
  ASSERT_TRUE(s.goal_manager().current().has_value());
  EXPECT_EQ(s.goal_manager().current()->state, mmc::GoalState::Tracking);
  s.move_body("reserved/0", {1000.0, 1000.0, 0.9}, 0.0);  // parked: off the map
  for (auto & e : run_to_goal(s, 80.0)) events.push_back(std::move(e));
  names = names_of(events);
  EXPECT_EQ(names.back(), "goal_reached");
  EXPECT_EQ(s.summary().value("plant_contacts", -1), 0);
}

TEST(Session, ALayerDuringASearchRestartsItOnTheNewMap)
{
  // review I5: the pallet scenario with a search that takes about 1 s (the swept validation at 4000 cell tests a
  // tick), started at 1.5 s: the pallet's first layer (2.2 s) arrives while the goal is planning. The search starts
  // again on the new map (its token is stale), so the first route adopted already goes round the pallet.
  auto c = perceived(true);
  c.auto_goal = false;
  c.routing_budget.cell_tests = 4000;
  mmc::Session s(c);
  s.reset("v2_unknown_pallet_nav", "", std::nullopt, 1);
  while (s.time() < 1.5) s.advance();
  ASSERT_EQ(s.submit_goal({s.goal_manager().epoch(), "test", 1, {4.0, -5.5, 0.0}, 120.0}).action, mmc::GoalAction::Accepted);
  const auto events = run_to_goal(s, 150.0);
  const auto names = names_of(events);
  EXPECT_EQ(names.back(), "goal_reached");
  EXPECT_EQ(s.summary().value("plant_contacts", -1), 0);
  const auto first = std::find(names.begin(), names.end(), "route_accepted") - names.begin();
  ASSERT_LT(static_cast<std::size_t>(first), names.size());
  // a layer with the pallet before the first route, and the search restarted for it
  std::uint64_t revision = 0;
  int restarts = 0;
  for (std::size_t i = 0; i < static_cast<std::size_t>(first); ++i) {
    if (names[i] == "route_layer" && events[i].at("occupied_cells").get<long>() > 0) revision = events[i].at("map_revision").get<std::uint64_t>();
    if (names[i] == "replan_requested") ++restarts;
  }
  ASSERT_GT(revision, 1u) << "no layer arrived during the search: nothing is tested";
  EXPECT_GE(restarts, 1);
  // Mutants: the Smac planner not rebuilt when the restarted search begins (the search is stale against the new map
  // and the goal fails); a layer ignored while the goal is planning (the first route runs through the pallet)
  EXPECT_EQ(events[static_cast<std::size_t>(first)].at("map_revision").get<std::uint64_t>(), revision);
  const auto footprint = footprint_of(s);
  for (const auto & p : events[static_cast<std::size_t>(first)].at("path"))
    ASSERT_FALSE(footprint_touches(footprint, Eigen::Vector3d(p[0].get<double>(), p[1].get<double>(), p[2].get<double>()),
                                   Eigen::Vector2d(-0.6, -5.9), Eigen::Vector2d(0.6, -5.1))) << p.dump();
  EXPECT_EQ(std::count(names.begin(), names.end(), "route_invalidated"), 0);
}
