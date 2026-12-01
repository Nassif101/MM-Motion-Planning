// Perception plan Task 2: the perception package's filters on the plant's own scans. The session's Scan frames carry
// each point's ground-truth class beside the observations the perception consumes (same scan, same points, same
// order); the classes are read HERE ONLY, to judge the filters (validation; never by the filters themselves).
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "mobile_manipulator_campaign/session.hpp"
#include "mobile_manipulator_mpc/model.hpp"
#include "mobile_manipulator_mpc/scene.hpp"
#include "mobile_manipulator_perception/perception.hpp"
#include "mobile_manipulator_plant/frames.hpp"
#include "mobile_manipulator_plant/lidar.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmp = mobile_manipulator_plant;
namespace mmm = mobile_manipulator_mpc;
namespace mg = mobile_manipulator_geometry;
namespace mr = mobile_manipulator_routing;
namespace mper = mobile_manipulator_perception;
using mmp::HitClass;

namespace
{
std::string share(const std::string & package) { return ament_index_cpp::get_package_share_directory(package); }
std::string read_file(const std::string & path)
{
  std::ifstream in(path);
  std::stringstream s;
  s << in.rdbuf();
  return s.str();
}
mg::Payload payload()
{
  return mg::payload_from_json(nlohmann::ordered_json::parse(read_file(share("mobile_manipulator_control") + "/config/qualified_payload.json")));
}
std::string urdf_text() { return read_file(share("mobile_manipulator_description") + "/urdf/mobile_manipulator.urdf"); }
mper::SelfFilter self_filter(double tolerance)
{
  std::array<std::string, 6> joints;
  for (int i = 0; i < 6; ++i) joints[i] = mmm::kArmJoints[i];
  return mper::SelfFilter(mg::load_primitives(urdf_text(), payload()),
                          std::make_shared<const mg::FootprintProjector>(urdf_text(), payload()), joints, tolerance);
}
// The scenario's boxes the perception may call known: every box (given) or the known-flagged ones.
std::vector<mobile_manipulator_navigation::Box> boxes_of(const std::string & scenario, bool known_only)
{
  const mmm::Scene scene = mmm::load_scene(share("mobile_manipulator_navigation"), "", scenario, "");
  std::vector<mobile_manipulator_navigation::Box> boxes;
  for (size_t i = 0; i < scene.boxes.size(); ++i)
    if (!known_only || scene.box_known[i]) boxes.push_back(scene.boxes[i]);
  return boxes;
}

struct Labelled
{
  mr::LidarObservation observation;
  std::vector<HitClass> cls;  // per observation point: validation only
};
// `cycles` B5 cycles of a realistic run of `scenario` with the lidar on: every scan with its points' classes.
std::vector<Labelled> scans_of(const std::string & scenario, int cycles, uint64_t seed = 1)
{
  mmc::SessionConfig c;
  c.queue_frames = true;
  c.lidar = true;
  c.mode = mmp::PlantMode::Realistic;
  mmc::Session s(c);
  s.reset(scenario, "", std::nullopt, seed);
  std::map<std::uint64_t, std::vector<HitClass>> classes;
  std::vector<Labelled> out;
  for (int k = 0; k < cycles && s.step_cycle(); ++k) {
    for (const auto & f : s.take_frames()) {
      mmp::FrameType type{};
      nlohmann::json h;
      std::vector<std::vector<float>> blocks;
      size_t used = 0;
      if (!mmp::decode(f, type, h, blocks, used) || type != mmp::FrameType::Scan) continue;
      auto & cls = classes[h.at("scan").get<std::uint64_t>()];
      for (float v : blocks.at(1)) cls.push_back(static_cast<HitClass>(static_cast<int>(v)));
    }
    for (auto & o : s.take_observations()) out.push_back({std::move(o), {}});
  }
  EXPECT_EQ(s.observation_counts().missing_state_batches, 0u);
  for (auto & scan : out) {
    scan.cls = classes.at(scan.observation.scan);
    EXPECT_EQ(scan.cls.size(), scan.observation.points.size());
  }
  return out;
}

// A robot standing still at `pose` for `ticks` control periods (generated mode, no goal): every scan with its classes.
std::vector<Labelled> standing_scans(const std::string & scenario, const mmp::Pose2 & pose, int ticks)
{
  mmc::SessionConfig c;
  c.queue_frames = true;
  c.lidar = true;
  c.mode = mmp::PlantMode::Realistic;
  c.generated_routes = true;
  c.auto_goal = false;
  c.perturb_start = false;
  mmc::Session s(c);
  s.reset(scenario, "", pose, 1);
  std::map<std::uint64_t, std::vector<HitClass>> classes;
  std::vector<Labelled> out;
  for (int k = 0; k < ticks; ++k) {
    s.advance();
    for (const auto & f : s.take_frames()) {
      mmp::FrameType type{};
      nlohmann::json h;
      std::vector<std::vector<float>> blocks;
      size_t used = 0;
      if (!mmp::decode(f, type, h, blocks, used) || type != mmp::FrameType::Scan) continue;
      auto & cls = classes[h.at("scan").get<std::uint64_t>()];
      for (float v : blocks.at(1)) cls.push_back(static_cast<HitClass>(static_cast<int>(v)));
    }
    for (auto & o : s.take_observations()) out.push_back({std::move(o), {}});
  }
  EXPECT_EQ(s.summary().value("plant_contacts", 0), 0);
  for (auto & scan : out) scan.cls = classes.at(scan.observation.scan);
  return out;
}

// The classes of the points that survive a filter stage: the stage removes points and keeps the rest in order, so the
// survivors' classes follow from a parallel pass over the original points (the same predicate per point).
struct Survivors
{
  std::map<HitClass, long> total, after_self, after_known;
};
Survivors survivors(const std::vector<Labelled> & scans, const mper::SelfFilter & self, const mper::MapSubtraction & known)
{
  Survivors out;
  for (const Labelled & scan : scans) {
    const mper::ScanPoints all = mper::to_map_points(scan.observation);
    for (size_t i = 0; i < all.size(); ++i) {
      ++out.total[scan.cls[i]];
      // one point at a time: the filters decide per point
      mper::ScanPoints one;
      one.points = {all.points[i]};
      one.origins = {all.origins[i]};
      one.t = {all.t[i]};
      one.batch = {all.batch[i]};
      if (self.apply(scan.observation, one) == 1) continue;
      ++out.after_self[scan.cls[i]];
      if (known.apply(one) == 1) continue;
      ++out.after_known[scan.cls[i]];
    }
  }
  return out;
}
long count(const std::map<HitClass, long> & m, HitClass c)
{
  const auto it = m.find(c);
  return it == m.end() ? 0 : it->second;
}
std::string table(const Survivors & s)
{
  std::ostringstream out;
  const char * names[] = {"site", "scenario", "mover", "ground", "robot", "panel", "other"};
  for (int c = 0; c <= 6; ++c)
    out << names[c] << ": " << count(s.total, static_cast<HitClass>(c)) << " -> " << count(s.after_self, static_cast<HitClass>(c))
        << " -> " << count(s.after_known, static_cast<HitClass>(c)) << "\n";
  return out.str();
}
const mper::PerceptionConfig kConfig{};
}  // namespace

TEST(PerceptionFrames, AKnownBoxLandsWhereItIs)
{
  // the E3 gap's two braces, seen while the robot accelerates towards them (the sensor moves within each sweep scan)
  const auto scans = scans_of("e3_gap_straight_1", 250);
  ASSERT_GT(scans.size(), 30u);
  const auto scene = boxes_of("e3_gap_straight_1", false);
  std::vector<mobile_manipulator_navigation::Box> braces;
  for (const auto & box : scene)
    if (box.name == "brace_left" || box.name == "brace_right") braces.push_back(box);
  ASSERT_EQ(braces.size(), 2u);
  const mper::MapSubtraction known(braces, kConfig.map_tolerance_m);
  long on_braces = 0, within_3_sigma = 0, within_5_sigma = 0;
  for (const Labelled & scan : scans) {
    const mper::ScanPoints points = mper::to_map_points(scan.observation);
    for (size_t i = 0; i < points.size(); ++i) {
      if (scan.cls[i] != HitClass::Scenario) continue;
      ++on_braces;
      const double d = known.distance(points.points[i]);
      within_3_sigma += d <= 0.06;
      within_5_sigma += d <= 0.10;
    }
  }
  ASSERT_GT(on_braces, 2000);
  EXPECT_EQ(within_5_sigma, on_braces);  // a frame or stamp error would put them decimetres off
  EXPECT_GT(within_3_sigma, 0.99 * on_braces);
}

TEST(PerceptionFrames, NothingOfTheRobotSurvivesTheSelfFilter)
{
  // the low beam: B5 lowers the panel under it, so the arm moves while the base drives
  const auto scans = scans_of("v2_low_beam_123_nav", 1100);
  const Survivors s = survivors(scans, self_filter(kConfig.self_tolerance_m),
                                mper::MapSubtraction(boxes_of("v2_low_beam_123_nav", false), kConfig.map_tolerance_m));
  ASSERT_GT(count(s.total, HitClass::Panel), 10000) << table(s);
  ASSERT_GT(count(s.total, HitClass::Robot), 10000) << table(s);
  EXPECT_EQ(count(s.after_self, HitClass::Panel), 0) << table(s);
  EXPECT_EQ(count(s.after_self, HitClass::Robot), 0) << table(s);
  // and it takes next to nothing else: the beam overhead stays visible
  EXPECT_GT(count(s.after_self, HitClass::Scenario), 0.98 * count(s.total, HitClass::Scenario)) << table(s);
  EXPECT_GT(count(s.after_self, HitClass::Site), 0.999 * count(s.total, HitClass::Site)) << table(s);
}

// A diagnostic, not a gate (run with --gtest_also_run_disabled_tests): the robot's and the panel's returns that survive
// the self-filter per tolerance, and what the filter takes from the rest of the world, on the low-beam run. The
// tolerance in PerceptionConfig was set from this table (docs/experiments/perception/results.md, Task 2).
TEST(PerceptionFrames, DISABLED_SelfToleranceSweep)
{
  const auto scans = scans_of("v2_low_beam_123_nav", 1100);
  const mper::MapSubtraction none({}, 0.0);
  for (double tolerance : {0.03, 0.06, 0.08, 0.10, 0.12, 0.15}) {
    const Survivors s = survivors(scans, self_filter(tolerance), none);
    std::printf("tolerance %.2f: robot %ld of %ld, panel %ld of %ld; taken from site %ld of %ld, scenario %ld of %ld, ground %ld of %ld\n",
                tolerance, count(s.after_self, HitClass::Robot), count(s.total, HitClass::Robot),
                count(s.after_self, HitClass::Panel), count(s.total, HitClass::Panel),
                count(s.total, HitClass::Site) - count(s.after_self, HitClass::Site), count(s.total, HitClass::Site),
                count(s.total, HitClass::Scenario) - count(s.after_self, HitClass::Scenario), count(s.total, HitClass::Scenario),
                count(s.total, HitClass::Ground) - count(s.after_self, HitClass::Ground), count(s.total, HitClass::Ground));
  }
}

// A diagnostic, not a gate: the pipeline's wall time per scan on the plant's scans (the budget is p99 <= 30 ms on the
// judged host; the gate is taken on the campaigns, Task 10).
TEST(PerceptionFrames, DISABLED_PipelineTime)
{
  for (const char * scenario : {"v2_room_r4_nav", "v2_unknown_pallet_nav", "v2_low_beam_123_nav"}) {
    const auto scans = scans_of(scenario, 1000);
    mper::Perception pipeline(kConfig, self_filter(kConfig.self_tolerance_m),
                              mper::MapSubtraction(boxes_of(scenario, true), kConfig.map_tolerance_m), nullptr);
    std::vector<double> ms;
    size_t points = 0, voxels = 0;
    for (const Labelled & scan : scans) {
      ms.push_back(1e3 * pipeline.update(scan.observation).compute_s);
      points += scan.observation.points.size();
      voxels = std::max(voxels, pipeline.layer().occupied().size());
    }
    std::sort(ms.begin(), ms.end());
    std::printf("%s: %zu scans, %zu points a scan, most confirmed voxels %zu; update ms p50 %.2f p99 %.2f max %.2f\n", scenario,
                ms.size(), points / ms.size(), voxels, ms[ms.size() / 2], ms[ms.size() * 99 / 100], ms.back());
  }
}

// A diagnostic, not a gate: how many boxes the confirmed voxels of an unknown obstacle need exactly, against the cap.
TEST(PerceptionFrames, DISABLED_BoxCount)
{
  for (const char * scenario : {"v2_low_beam_123_nav", "v2_unknown_pallet_nav", "v2_gate_right_swing_nav"}) {
    const auto scans = scans_of(scenario, 900);
    mper::Perception pipeline(kConfig, self_filter(kConfig.self_tolerance_m),
                              mper::MapSubtraction(boxes_of(scenario, true), kConfig.map_tolerance_m), nullptr);
    size_t k = 0;
    for (const Labelled & scan : scans) {
      const auto update = pipeline.update(scan.observation);
      if (++k % 30 != 0) continue;
      const auto voxels = pipeline.layer().occupied();
      Eigen::Vector3i lo = voxels.empty() ? Eigen::Vector3i::Zero() : voxels.front(), hi = lo;
      for (const auto & v : voxels) {
        lo = lo.cwiseMin(v);
        hi = hi.cwiseMax(v);
      }
      std::printf("%s t %.1f: voxels %zu, extent %d x %d x %d, exact boxes %zu, with gaps of 1 / 2 / 3 filled %zu / %zu / %zu "
                  "(voxels %zu / %zu / %zu), exported %zu\n", scenario, update.t_scan_end,
                  voxels.size(), hi.x() - lo.x() + 1, hi.y() - lo.y() + 1, hi.z() - lo.z() + 1,
                  mper::merge_boxes(voxels, 0.05, 1000000).size(), mper::merge_boxes(mper::fill_gaps(voxels, 1), 0.05, 1000000).size(),
                  mper::merge_boxes(mper::fill_gaps(voxels, 2), 0.05, 1000000).size(),
                  mper::merge_boxes(mper::fill_gaps(voxels, 3), 0.05, 1000000).size(), mper::fill_gaps(voxels, 1).size(),
                  mper::fill_gaps(voxels, 2).size(), mper::fill_gaps(voxels, 3).size(), update.boxes.size());
    }
  }
}

TEST(PerceptionFrames, NothingKnownBecomesAnObstacle)
{
  // R4's door from the spine: walls, door frames and the ground at every range, the base turning
  const auto scans = scans_of("v2_room_r4_nav", 1500);
  const auto boxes = boxes_of("v2_room_r4_nav", false);
  const Survivors s = survivors(scans, self_filter(kConfig.self_tolerance_m), mper::MapSubtraction(boxes, kConfig.map_tolerance_m));
  // the range noise is an unbounded Gaussian: a small share of the known world's returns lies beyond the tolerance
  const long known_total = count(s.total, HitClass::Site) + count(s.total, HitClass::Ground) + count(s.total, HitClass::Scenario);
  const long known_left = count(s.after_known, HitClass::Site) + count(s.after_known, HitClass::Ground) +
                          count(s.after_known, HitClass::Scenario);
  EXPECT_LT(known_left, 0.005 * known_total) << table(s);
  // ... and none of it persists: the pipeline over the same scans confirms no voxel and exports no box
  mper::Perception pipeline(kConfig, self_filter(kConfig.self_tolerance_m), mper::MapSubtraction(boxes, kConfig.map_tolerance_m), nullptr);
  size_t boxes_seen = 0, voxels_seen = 0;
  for (const Labelled & scan : scans) {
    const auto update = pipeline.update(scan.observation);
    boxes_seen = std::max(boxes_seen, update.boxes.size());
    voxels_seen = std::max(voxels_seen, pipeline.layer().occupied().size());
  }
  EXPECT_EQ(boxes_seen, 0u) << table(s);
  EXPECT_EQ(voxels_seen, 0u);
}

TEST(PerceptionFrames, AStandingRobotConfirmsNothing)
{
  // Task 2-3 review (I-4, I-5): standing still is the hard case for phantoms: every scan puts the robot's own and the
  // known world's stray returns into the same voxels. 12 s in the hallway beside R4's door (the door corpus's hallway
  // line, y 12.65: walls close on both sides, the door frame ahead on the left); then 12 s in the open yard (only the
  // robot itself and the ground in view).
  for (const auto & [scenario, pose] : {std::pair<const char *, mmp::Pose2>{"v2_room_r4_nav", {6.6, 12.65, 0.0}},
                                        std::pair<const char *, mmp::Pose2>{"v2_open_yard_nav", {-6.0, -3.5, 0.0}}}) {
    const auto scans = standing_scans(scenario, pose, 600);
    ASSERT_GT(scans.size(), 100u) << scenario;
    const auto boxes = boxes_of(scenario, false);
    const Survivors s = survivors(scans, self_filter(kConfig.self_tolerance_m), mper::MapSubtraction(boxes, kConfig.map_tolerance_m));
    EXPECT_EQ(count(s.after_self, HitClass::Robot) + count(s.after_self, HitClass::Panel), 0) << scenario << "\n" << table(s);
    mper::Perception pipeline(kConfig, self_filter(kConfig.self_tolerance_m), mper::MapSubtraction(boxes, kConfig.map_tolerance_m), nullptr);
    size_t boxes_seen = 0, voxels_seen = 0;
    for (const Labelled & scan : scans) {
      boxes_seen = std::max(boxes_seen, pipeline.update(scan.observation).boxes.size());
      voxels_seen = std::max(voxels_seen, pipeline.layer().occupied().size());
    }
    EXPECT_EQ(voxels_seen, 0u) << scenario << "\n" << table(s);
    EXPECT_EQ(boxes_seen, 0u) << scenario;
  }
}

TEST(PerceptionFrames, AnUnknownBoxSurvivesAndBecomesBoxes)
{
  // the pallet on the route, unknown to the perception's map: its returns stay and are confirmed as boxes around it
  const auto scans = scans_of("v2_unknown_pallet_nav", 500);
  const auto boxes = boxes_of("v2_unknown_pallet_nav", true);
  const Survivors s = survivors(scans, self_filter(kConfig.self_tolerance_m), mper::MapSubtraction(boxes, kConfig.map_tolerance_m));
  ASSERT_GT(count(s.total, HitClass::Scenario), 2000) << table(s);
  EXPECT_GT(count(s.after_known, HitClass::Scenario), 0.9 * count(s.total, HitClass::Scenario)) << table(s);
  mper::Perception pipeline(kConfig, self_filter(kConfig.self_tolerance_m), mper::MapSubtraction(boxes, kConfig.map_tolerance_m), nullptr);
  std::vector<mper::PerceivedBox> last;
  for (const Labelled & scan : scans) last = pipeline.update(scan.observation).boxes;
  ASSERT_FALSE(last.empty());
  // every box lies on the pallet (1.2 x 0.8 x 1.0 m at (0, -5.5)), within a voxel and the noise
  for (const auto & box : last) {
    EXPECT_GT(box.box.lo.x(), -0.6 - 0.15) << box.name;
    EXPECT_LT(box.box.hi.x(), 0.6 + 0.15) << box.name;
    EXPECT_GT(box.box.lo.y(), -5.9 - 0.15) << box.name;
    EXPECT_LT(box.box.hi.y(), -5.1 + 0.15) << box.name;
    EXPECT_LT(box.box.hi.z(), 1.0 + 0.15) << box.name;
  }
}
