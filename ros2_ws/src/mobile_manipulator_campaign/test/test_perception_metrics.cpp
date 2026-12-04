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
