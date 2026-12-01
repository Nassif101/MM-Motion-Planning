// Perception plan Task 4 (docs/superpowers/plans/2026-12-01-perception.md): the perception in the session's loop.
// In the perceived condition every drained scan goes through the pipeline; its boxes reach B5's and F2's world after
// confirmation and the simulated latency; a route through a newly confirmed obstacle is re-planned.
#include <gtest/gtest.h>

#include <algorithm>
#include <fstream>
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
  std::vector<std::string> names;
  bool reached = false;
  while (s.time() < 150.0 && !reached) {
    s.advance();
    for (const auto & e : s.take_events()) {
      names.push_back(e.at("event").get<std::string>());
      reached |= names.back() == "goal_reached";
    }
  }
  const auto count = [&](const std::string & name) { return std::count(names.begin(), names.end(), name); };
  EXPECT_GE(count("route_layer"), 1);
  EXPECT_GE(count("route_invalidated"), 1);
  EXPECT_GE(count("route_accepted"), 2) << "the first route and the one round the pallet";
  EXPECT_TRUE(reached);
  EXPECT_EQ(s.summary().value("plant_contacts", -1), 0);
  // the route map holds the pallet now
  const auto grid = s.routing_grid();
  const auto cell = grid->world_to_cell({0.0, -5.5});
  ASSERT_TRUE(cell.has_value());
  EXPECT_GT(grid->revision(), 1u);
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
