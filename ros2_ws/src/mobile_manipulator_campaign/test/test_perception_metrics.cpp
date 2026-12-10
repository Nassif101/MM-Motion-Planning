// Perception plan Task 5: the audit of the perceived condition against ground truth.
#include <gtest/gtest.h>

#include <cmath>

#include "mobile_manipulator_campaign/perception_metrics.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmp = mobile_manipulator_plant;
namespace mper = mobile_manipulator_perception;
using Eigen::Vector3d;

namespace
{
// the pallet of v2_unknown_pallet_nav and a beam, as the plant has them
const mmc::TrueObstacle kPallet{"pallet", Vector3d(-0.6, -5.9, 0.0), Vector3d(0.6, -5.1, 1.0), 41};
const mmc::TrueObstacle kBeam{"low_beam", Vector3d(2.9, -7.0, 1.23), Vector3d(3.1, -4.0, 1.43), 42};

mper::PerceivedBox box(const std::string & name, const Vector3d & lo, const Vector3d & hi) { return {name, {lo, hi}}; }
mmc::ScanLabels labels(std::vector<int> geoms)
{
  mmc::ScanLabels l;
  l.cls.assign(geoms.size(), mmp::HitClass::Scenario);
  l.geom = std::move(geoms);
  return l;
}
}  // namespace

TEST(PerceptionAudit, ABoxOnAnUnknownObstacleIsNoPhantom)
{
  mmc::PerceptionAudit audit({kPallet, kBeam});
  // the pallet's front face as voxels: a voxel and the noise outside its true extent
  audit.on_applied(3.0, {box("perceived/1", Vector3d(-0.70, -5.95, 0.05), Vector3d(-0.60, -5.05, 1.05))});
  EXPECT_EQ(audit.summary().at("phantom_boxes"), 0);
}

TEST(PerceptionAudit, CountsABoxOnAKnownWallAsPhantom)
{
  mmc::PerceptionAudit audit({kPallet});
  audit.on_applied(3.0, {box("perceived/1", Vector3d(-0.70, -5.95, 0.05), Vector3d(-0.60, -5.05, 1.05)),
                         box("perceived/2", Vector3d(7.2, 13.6, 0.5), Vector3d(7.3, 13.7, 0.6))});  // beside R4's door
  audit.on_applied(3.1, {box("perceived/2", Vector3d(7.2, 13.6, 0.5), Vector3d(7.3, 13.7, 0.6))});  // again: still one box
  audit.on_applied(3.2, {box("perceived/3", Vector3d(0.80, -5.5, 0.5), Vector3d(0.85, -5.45, 0.55))});  // 0.2 m off the pallet
  const auto summary = audit.summary();
  EXPECT_EQ(summary.at("phantom_boxes"), 2);
  EXPECT_EQ(summary.at("phantom_names"), (std::vector<std::string>{"perceived/2", "perceived/3"}));
}

TEST(PerceptionAudit, WithoutUnknownObstaclesEveryBoxIsAPhantom)
{
  mmc::PerceptionAudit audit({});
  audit.on_applied(1.0, {box("perceived/1", Vector3d(0, 0, 0), Vector3d(0.1, 0.1, 0.1))});
  EXPECT_EQ(audit.summary().at("phantom_boxes"), 1);
  EXPECT_TRUE(audit.summary().at("detection_delay_s").empty());
}

TEST(PerceptionAudit, DetectionDelayIsExportMinusFirstReturn)
{
  mmc::PerceptionAudit audit({kPallet, kBeam});
  audit.on_scan(0.1, labels({7, 7, 9}));        // the site only
  audit.on_scan(0.2, labels({7, 41, 41}));      // the pallet's first returns
  audit.on_scan(0.3, labels({41, 41}));
  audit.on_applied(2.0, {});
  audit.on_applied(2.4, {box("perceived/1", Vector3d(-0.65, -5.9, 0.05), Vector3d(-0.60, -5.1, 1.0))});
  audit.on_applied(2.5, {box("perceived/1", Vector3d(-0.65, -5.9, 0.05), Vector3d(-0.60, -5.1, 1.0))});
  const auto summary = audit.summary();
  EXPECT_DOUBLE_EQ(summary.at("first_return_s").at("pallet").get<double>(), 0.2);
  EXPECT_DOUBLE_EQ(summary.at("first_box_s").at("pallet").get<double>(), 2.4);
  EXPECT_NEAR(summary.at("detection_delay_s").at("pallet").get<double>(), 2.2, 1e-12);
  // the beam was never seen: no return, no box, no delay
  EXPECT_TRUE(summary.at("first_return_s").at("low_beam").is_null());
  EXPECT_TRUE(summary.at("detection_delay_s").at("low_beam").is_null());
  // seen but never exported: a return without a delay
  audit.on_scan(5.0, labels({42}));
  EXPECT_DOUBLE_EQ(audit.summary().at("first_return_s").at("low_beam").get<double>(), 5.0);
  EXPECT_TRUE(audit.summary().at("detection_delay_s").at("low_beam").is_null());
}

TEST(PerceptionAudit, MeasuresHowFarTheBoxesReachBeyondTheObstacles)
{
  // review I2: a box that touches the obstacle is no phantom, but a coarsened one can claim far more than it
  mmc::PerceptionAudit audit({kBeam});  // the beam: x 2.9-3.1, y -7.0 to -4.0, z 1.23-1.43
  audit.on_applied(3.0, {box("perceived/1", Vector3d(2.85, -7.0, 1.20), Vector3d(3.15, -4.0, 1.45))});  // a voxel's slack
  auto summary = audit.summary();
  EXPECT_EQ(summary.at("phantom_boxes"), 0);
  EXPECT_LT(summary.at("overreach_max_m").get<double>(), 0.06);
  EXPECT_NEAR(summary.at("excess_m3_max").get<double>(), 0.0, 1e-12);  // within the tolerance everywhere
  // a coarsened box reaching 0.8 m below the beam's underside: on the beam, so no phantom, and measured
  audit.on_applied(3.1, {box("perceived/2", Vector3d(2.8, -7.2, 0.43), Vector3d(3.2, -3.8, 1.63))});
  summary = audit.summary();
  EXPECT_EQ(summary.at("phantom_boxes"), 0);
  EXPECT_NEAR(summary.at("overreach_max_m").get<double>(), std::sqrt(0.8 * 0.8 + 0.1 * 0.1 + 0.2 * 0.2), 1e-9);
  // volume 0.4 x 3.4 x 1.2 = 1.632; inside the beam grown by 0.15 m (x 2.75-3.25, y -7.15 to -3.85, z 1.08-1.58):
  // 0.4 x 3.3 x 0.5 = 0.66
  EXPECT_NEAR(summary.at("excess_m3_max").get<double>(), 1.632 - 0.66, 1e-9);
  EXPECT_NEAR(summary.at("excess_share_max").get<double>(), (1.632 - 0.66) / 1.632, 1e-9);
  // the maximum over the run: a later exact box does not lower it
  audit.on_applied(3.2, {box("perceived/1", Vector3d(2.85, -7.0, 1.20), Vector3d(3.15, -4.0, 1.45))});
  EXPECT_NEAR(audit.summary().at("excess_m3_max").get<double>(), 1.632 - 0.66, 1e-9);
}

// --- plan Task 9: the workers ---
namespace
{
const mmc::TrueMover kWorker{"worker", Vector3d(0.5, 0.5, 1.8), 43};
mper::Track track(const std::string & name, const Vector3d & center, const Vector3d & velocity, double stamp)
{
  mper::Track t;
  t.name = name;
  t.center = center;
  t.size = Vector3d(0.5, 0.5, 1.8);
  t.velocity = velocity;
  t.stamp = stamp;
  return t;
}
}  // namespace

TEST(PerceptionAudit, TrackErrorsAndTheWorkersDetectionDelay)
{
  // a worker walking +y at 0.8 m/s, first seen by the lidar at 1.0 s, tracked from 1.5 s with a box 4 cm off and a
  // velocity 0.1 m/s off; the track is carried from its stamp by its velocity (as B5 does). Mutant: the track taken at
  // its stamp (the latency's 0.1 s x 0.8 m/s off)
  mmc::PerceptionAudit audit({}, 0.15, {kWorker});
  for (int k = 0; k <= 100; ++k) {  // 0-2 s at 50 Hz
    const double t = 0.02 * k;
    const Eigen::Vector2d at(3.0, -1.0 + 0.8 * t);
    if (std::abs(t - 1.0) < 1e-9) audit.on_scan(t, labels({43}));
    std::vector<mper::Track> tracks;
    if (t >= 1.5 - 1e-9) tracks.push_back(track("track/7", Vector3d(3.04, -1.0 + 0.8 * (t - 0.1), 0.9), Vector3d(0.0, 0.9, 0.0), t - 0.1));
    audit.on_world(t, {{"worker", at}}, tracks, Eigen::Vector2d(0.0, -1.0));
  }
  const auto s = audit.summary();
  EXPECT_NEAR(s.at("workers").at("worker").at("first_return_s").get<double>(), 1.0, 1e-9);
  EXPECT_NEAR(s.at("workers").at("worker").at("detection_delay_s").get<double>(), 0.5, 1e-9);
  // at t the track is at y(t - 0.1) + 0.9 x 0.1: 1 cm ahead along y, 4 cm off in x
  EXPECT_NEAR(s.at("track_position_error_m").at("mean").get<double>(), std::hypot(0.04, 0.01), 1e-6);
  EXPECT_NEAR(s.at("track_velocity_error_mps").at("p95").get<double>(), 0.1, 1e-6);
  EXPECT_EQ(s.at("ghost_tracks"), 0);
}

TEST(PerceptionAudit, ATrackOnNoWorkerIsAGhost)
{
  // a track 2 m from the only worker matches none: a ghost track (counted once by name). Mutant: no match radius
  mmc::PerceptionAudit audit({}, 0.15, {kWorker});
  for (int k = 0; k < 5; ++k)
    audit.on_world(0.02 * k, {{"worker", Eigen::Vector2d(3.0, 0.0)}}, {track("track/2", Vector3d(3.0, 2.0, 0.9), Vector3d::Zero(), 0.0)},
                   Eigen::Vector2d(0.0, 0.0));
  const auto s = audit.summary();
  EXPECT_EQ(s.at("ghost_tracks"), 1);
  EXPECT_EQ(s.at("ghost_track_names").at(0), "track/2");
  EXPECT_EQ(s.at("track_position_error_m").at("samples"), 0);
}

TEST(PerceptionAudit, GhostBoxOnAWorkersPath)
{
  // the plan's GhostBoxOnAWorkersPath: a worker walks from y = -1 to y = 1; a perceived box where it stood at y = -1,
  // on it then (what it left behind), is a ghost, and a refusal by it a ghost hold; a box on the worker where it stands
  // now is the worker perceived (not a ghost), and a box on the pallet (an unknown obstacle) is the pallet's. A box on
  // its path where no box held it (at y = 0, appearing after it passed) is a phantom (the Task 9 review's M2); a box
  // renamed by the export where one held it (perceived/5 at y = -1) is a ghost. Mutants: the worker's current place
  // counted; any box on the path a ghost; ghosts by name
  mmc::PerceptionAudit audit({kPallet}, 0.15, {kWorker});
  audit.on_world(0.0, {{"worker", Eigen::Vector2d(3.0, -1.0)}}, {}, Eigen::Vector2d(0.0, 0.0));
  audit.on_applied(0.0, {box("perceived/1", Vector3d(2.8, -1.1, 0.05), Vector3d(3.2, -0.9, 1.5))});
  for (int k = 1; k <= 50; ++k)  // 1 s at 2 m/s
    audit.on_world(0.02 * k, {{"worker", Eigen::Vector2d(3.0, -1.0 + 2.0 * 0.02 * k)}}, {}, Eigen::Vector2d(0.0, 0.0));
  audit.on_applied(1.0, {box("perceived/1", Vector3d(2.8, -1.1, 0.05), Vector3d(3.2, -0.9, 1.5)),
                         box("perceived/2", Vector3d(2.8, 0.9, 0.05), Vector3d(3.2, 1.1, 1.5)),
                         box("perceived/3", Vector3d(-0.5, -5.8, 0.05), Vector3d(0.5, -5.2, 0.9)),
                         box("perceived/4", Vector3d(2.8, -0.1, 0.05), Vector3d(3.2, 0.1, 1.5)),
                         box("perceived/5", Vector3d(2.85, -1.05, 0.05), Vector3d(3.15, -0.95, 1.5))});
  audit.on_hold("perceived/1");
  audit.on_hold("perceived/2");
  const auto s = audit.summary();
  EXPECT_EQ(s.at("ghost_boxes"), 2);
  EXPECT_EQ(s.at("ghost_box_names").at(0), "perceived/1");
  EXPECT_EQ(s.at("ghost_box_names").at(1), "perceived/5");
  EXPECT_EQ(s.at("ghost_holds"), 1);
  EXPECT_EQ(s.at("phantom_boxes"), 1) << "the box on the path where no box held the worker";
  EXPECT_EQ(s.at("phantom_names").at(0), "perceived/4");
}

TEST(PerceptionAudit, AWorkerNearTheRobotWithoutATrackIsCounted)
{
  // the near field (the Task 8 review's M7): a worker waits 1 m from the robot's base for 1 s (static evidence by
  // design, not counted: the Task 9 review's M3), steps 0.2 m and stays 1 s without a track, then 1 s with one, then
  // 3 m away without: 1 s untracked near. Mutants: the time counted at any distance; the waiting counted
  mmc::PerceptionAudit audit({}, 0.15, {kWorker});
  for (int k = 0; k <= 200; ++k) {
    const double t = 0.02 * k;
    const Eigen::Vector2d at(t < 3.0 ? 1.0 : 3.0, t < 1.0 ? -0.2 : 0.0);
    std::vector<mper::Track> tracks;
    if (t >= 2.0 && t < 3.0) tracks.push_back(track("track/1", Vector3d(at.x(), at.y(), 0.9), Vector3d::Zero(), t));
    audit.on_world(t, {{"worker", at}}, tracks, Eigen::Vector2d(0.0, 0.0));
  }
  EXPECT_NEAR(audit.summary().at("untracked_near_s").get<double>(), 1.0, 0.021);
}

TEST(PerceptionAudit, AWaitingWorkerIsTheWorkerPerceivedAndItsDelayRunsFromSettingOff)
{
  // a worker stands in view at (3, 0) until 3 s, then walks +y at 0.8 m/s; the lidar saw it from 0.1 s and the planners
  // had its track from 4.0 s. Its face's voxels lie a voxel and the noise outside its true footprint: the worker
  // perceived, no phantom. The delay runs from setting off (moved 5 cm at 3.08 s: 0.92 s, not 3.9), and a track on it
  // while it waited (1.0-1.2 s) does not end it (the Task 9 review's M3). Once it has walked off, a box left where it
  // stood is a ghost for as long as it stays. Mutants: no tolerance (the face's box a phantom); the delay from the
  // first return; the first track at any time
  mmc::PerceptionAudit audit({}, 0.15, {kWorker});
  audit.on_scan(0.1, labels({43}));
  const mper::PerceivedBox face = box("perceived/1", Vector3d(2.65, -0.25, 0.05), Vector3d(2.75, 0.25, 1.8));
  for (int k = 0; k <= 300; ++k) {  // 0-6 s
    const double t = 0.02 * k;
    const Eigen::Vector2d at(3.0, t < 3.0 ? 0.0 : 0.8 * (t - 3.0));
    std::vector<mper::Track> tracks;
    if (t >= 4.0 - 1e-9) tracks.push_back(track("track/1", Vector3d(at.x(), at.y(), 0.9), Vector3d(0.0, 0.8, 0.0), t));
    if (t >= 1.0 - 1e-9 && t < 1.2) tracks.push_back(track("track/9", Vector3d(at.x(), at.y(), 0.9), Vector3d::Zero(), t));
    audit.on_world(t, {{"worker", at}}, tracks, Eigen::Vector2d(0.0, 0.0));
    if (t <= 4.6 + 1e-9 && k % 5 == 0) audit.on_applied(t, {face});  // the waiting spot's box, until 4.6 s
  }
  const auto s = audit.summary();
  EXPECT_EQ(s.at("phantom_boxes"), 0);
  EXPECT_NEAR(s.at("workers").at("worker").at("moved_s").get<double>(), 3.08, 0.021);
  EXPECT_NEAR(s.at("workers").at("worker").at("detection_delay_s").get<double>(), 0.92, 0.021);
  EXPECT_EQ(s.at("ghost_boxes"), 1) << "the waiting spot's box once the worker had walked off";
  EXPECT_GT(s.at("ghost_box_longest_s").get<double>(), 0.5);
  EXPECT_LT(s.at("ghost_box_longest_s").get<double>(), 1.3);
}

// Perception plan Task 10: the panel's shadow
TEST(Occlusion, PointBehindThePanelIsShadowed)
{
  // a plate 0.1 x 1.0 x 1.0 m at (1, 0, 1) between the sensor at (0, 0, 1) and the point; the same plate turned 90
  // degrees about z lies along the ray and shadows it too. Mutant: the panel's rotation ignored (see the next test)
  Eigen::Isometry3d panel = Eigen::Isometry3d::Identity();
  panel.translation() = Vector3d(1.0, 0.0, 1.0);
  const Vector3d sensor(0.0, 0.0, 1.0), plate(0.1, 1.0, 1.0);
  EXPECT_TRUE(mmc::in_panel_shadow(sensor, panel, plate, Vector3d(2.0, 0.0, 1.0)));
  EXPECT_TRUE(mmc::in_panel_shadow(sensor, panel, plate, Vector3d(3.0, 0.4, 1.3)));
  panel.linear() = Eigen::AngleAxisd(M_PI / 2.0, Vector3d::UnitZ()).toRotationMatrix();
  EXPECT_TRUE(mmc::in_panel_shadow(sensor, panel, plate, Vector3d(2.0, 0.0, 1.0)));
}

TEST(Occlusion, PointBesideThePanelIsNot)
{
  // beside the plate, above it, parallel to it outside its slab (the parallel-ray branch, the Task 10 review's M11), and
  // (the plate turned 90 degrees, thin across y) a ray passing 0.075 m beside it
  Eigen::Isometry3d panel = Eigen::Isometry3d::Identity();
  panel.translation() = Vector3d(1.0, 0.0, 1.0);
  const Vector3d sensor(0.0, 0.0, 1.0), plate(0.1, 1.0, 1.0);
  EXPECT_FALSE(mmc::in_panel_shadow(sensor, panel, plate, Vector3d(2.0, 2.0, 1.0)));
  EXPECT_FALSE(mmc::in_panel_shadow(sensor, panel, plate, Vector3d(2.0, 0.0, 3.0)));
  EXPECT_FALSE(mmc::in_panel_shadow(Vector3d(0.0, 0.8, 1.0), panel, plate, Vector3d(2.0, 0.8, 1.0)));
  panel.linear() = Eigen::AngleAxisd(M_PI / 2.0, Vector3d::UnitZ()).toRotationMatrix();
  EXPECT_FALSE(mmc::in_panel_shadow(sensor, panel, plate, Vector3d(2.0, 0.5, 1.0)));
}

TEST(Occlusion, PointBetweenSensorAndPanelIsNot)
{
  // a point short of the plate, and a point on the plate itself (its own surface, no shadow)
  Eigen::Isometry3d panel = Eigen::Isometry3d::Identity();
  panel.translation() = Vector3d(1.0, 0.0, 1.0);
  const Vector3d sensor(0.0, 0.0, 1.0), plate(0.1, 1.0, 1.0);
  EXPECT_FALSE(mmc::in_panel_shadow(sensor, panel, plate, Vector3d(0.5, 0.0, 1.0)));
  EXPECT_FALSE(mmc::in_panel_shadow(sensor, panel, plate, Vector3d(1.0, 0.2, 1.0)));
}

TEST(PerceptionAudit, CountsTheScansWithSomethingInThePanelsShadow)
{
  // Amendment 1: per mover and unknown obstacle within range of the sensor, the scans with any of its 8 corners in the
  // panel's shadow and those with every corner and its centre in it. A worker straight behind a 1 x 2 m plate is
  // hidden whole; a pallet beside it partly; a box 10 m away is out of range (6 m) and not counted. Mutants: any and
  // every swapped; the range ignored
  const mmc::TrueObstacle pallet{"pallet", Vector3d(1.8, 0.8, 0.0), Vector3d(2.2, 1.2, 0.5), 41};
  const mmc::TrueObstacle far{"far_box", Vector3d(9.8, -0.2, 0.0), Vector3d(10.2, 0.2, 1.0), 42};
  mmc::PerceptionAudit audit({pallet, far}, 0.15, {kWorker});
  Eigen::Isometry3d panel = Eigen::Isometry3d::Identity();
  panel.translation() = Vector3d(1.0, 0.0, 1.0);
  for (int k = 0; k < 3; ++k)
    audit.on_occlusion(Vector3d(0.0, 0.0, 1.0), panel, Vector3d(0.1, 1.0, 2.0), {{"worker", Eigen::Vector2d(2.0, 0.0)}}, 6.0);
  const auto s = audit.summary().at("occlusion");
  EXPECT_EQ(s.at("worker").at("scans"), 3);
  EXPECT_EQ(s.at("worker").at("any_corner"), 3);
  EXPECT_EQ(s.at("worker").at("all_corners"), 3);
  EXPECT_EQ(s.at("pallet").at("scans"), 3);
  EXPECT_EQ(s.at("pallet").at("any_corner"), 3);
  EXPECT_EQ(s.at("pallet").at("all_corners"), 0);
  EXPECT_EQ(s.at("far_box").at("scans"), 0);
  EXPECT_EQ(audit.summary().at("occluded_scans_any"), 6);
  EXPECT_EQ(audit.summary().at("occluded_scans_all"), 3);
}

// Campaign revision Task 3 (design 5.1): the audit's truth about a hidden box is its axis-aligned extent where the
// plant has it; a tilted box's is |R| size / 2 about its centre.
TEST(TrueObstacle, AnUprightBoxKeepsItsYawedExtent)
{
  const mobile_manipulator_navigation::Box box{"pallet", {1, 2, 0.5}, {1.2, 0.8, 1.0}, 0.6};
  const auto truth = mmc::true_obstacle(box, Vector3d(1.0, 2.05, 0.5), 41);
  const double c = std::abs(std::cos(0.6)), s = std::abs(std::sin(0.6));
  const Vector3d half(0.5 * (c * 1.2 + s * 0.8), 0.5 * (s * 1.2 + c * 0.8), 0.5);
  EXPECT_EQ(truth.name, "pallet");
  EXPECT_EQ(truth.geom, 41);
  EXPECT_EQ(truth.lo, Vector3d(1.0, 2.05, 0.5) - half);  // bit for bit, about the plant's centre (a map error moved it)
  EXPECT_EQ(truth.hi, Vector3d(1.0, 2.05, 0.5) + half);
}

TEST(TrueObstacle, ATiltedBoxIsBoundedByItsExtent)
{
  const mobile_manipulator_navigation::Box crate{"crate", {-2.0, -4.3, 0.6}, {0.6, 0.6, 0.6}, 0.0, 0.2, 0.3};
  const auto truth = mmc::true_obstacle(crate, crate.center, 7);
  const Vector3d half = mobile_manipulator_navigation::half_extent(crate);
  EXPECT_LT((truth.lo - (crate.center - half)).norm(), 1e-12);
  EXPECT_LT((truth.hi - (crate.center + half)).norm(), 1e-12);
  EXPECT_NEAR(truth.lo.z(), 0.6 - 0.4265, 1e-4);  // its low corner, not the upright box's 0.30 m
  EXPECT_GT(truth.hi.x() - truth.lo.x(), 0.7);    // wider than the upright 0.6 m
}
