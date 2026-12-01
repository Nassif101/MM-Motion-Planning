// The persistent voxel layer (perception plan Task 3).
#include <gtest/gtest.h>

#include <chrono>
#include <thread>

#include "mobile_manipulator_perception/voxel_layer.hpp"

namespace mp = mobile_manipulator_perception;
using Eigen::Vector3d;
using Eigen::Vector3i;

namespace
{
const Vector3d kSensor(0.0, 0.0, 1.0);

mp::ScanPoints scan(const std::vector<Vector3d> & points, double t, const Vector3d & origin = kSensor)
{
  mp::ScanPoints s;
  for (const auto & p : points) {
    s.points.push_back(p);
    s.origins.push_back(origin);
    s.t.push_back(t);
    s.batch.push_back(0);
  }
  return s;
}

// Scans every 0.1 s from t0 to t1 (inclusive, to a tolerance) hitting `hits` (the same points clear their rays).
void hit(mp::VoxelLayer & layer, const std::vector<Vector3d> & hits, double t0, double t1, const Vector3d & origin = kSensor)
{
  for (int k = 0; t0 + 0.1 * k <= t1 + 1e-9; ++k) {
    const double t = t0 + 0.1 * k;
    layer.integrate(scan(hits, t, origin), scan(hits, t, origin), t);
  }
}

bool is_occupied(const mp::VoxelLayer & layer, const Vector3d & p)
{
  return layer.state(layer.voxel_of(p)) == mp::VoxelState::Occupied;
}

const Vector3d kA(3.02, 0.02, 1.02), kB(3.02, 2.02, 1.02);
}  // namespace

TEST(VoxelLayer, VoxelIndexIsTheFloorOfThePointOverThePitch)
{
  const mp::VoxelLayer layer{mp::PerceptionConfig{}};
  EXPECT_EQ(layer.voxel_of(Vector3d(0.12, -0.01, 1.0)), Vector3i(2, -1, 20));
  EXPECT_EQ(layer.state(Vector3i(2, -1, 20)), mp::VoxelState::Unobserved);
}

TEST(VoxelLayer, ConfirmsAfterConfirmS)
{
  mp::VoxelLayer layer{mp::PerceptionConfig{}};
  hit(layer, {kA}, 0.0, 1.9);
  EXPECT_EQ(layer.state(layer.voxel_of(kA)), mp::VoxelState::Candidate);
  EXPECT_TRUE(layer.occupied().empty());
  const auto revision = layer.revision();
  hit(layer, {kA}, 2.0, 2.0);
  EXPECT_TRUE(is_occupied(layer, kA));
  ASSERT_EQ(layer.occupied().size(), 1u);
  EXPECT_EQ(layer.occupied()[0], layer.voxel_of(kA));
  EXPECT_GT(layer.revision(), revision);
}

TEST(VoxelLayer, ConfirmationNeedsEnoughHits)
{
  // range noise is unbounded: a rare far-out return on a known wall can recur in one voxel within gap_s; a voxel is
  // confirmed only when confirm_hits scans hit it within the streak (5 by default)
  mp::VoxelLayer sparse{mp::PerceptionConfig{}}, dense{mp::PerceptionConfig{}};
  for (double t : {0.0, 1.0, 2.0, 3.0}) sparse.integrate(scan({kA}, t), scan({kA}, t), t);  // 4 hits over 3 s
  EXPECT_FALSE(is_occupied(sparse, kA));
  sparse.integrate(scan({kA}, 4.0), scan({kA}, 4.0), 4.0);  // the fifth
  EXPECT_TRUE(is_occupied(sparse, kA));
  for (double t : {0.0, 0.5, 1.0, 1.5, 2.0}) dense.integrate(scan({kA}, t), scan({kA}, t), t);  // 5 hits over 2 s
  EXPECT_TRUE(is_occupied(dense, kA));
  // two returns of one scan in the voxel count once
  mp::VoxelLayer twice{mp::PerceptionConfig{}};
  for (double t : {0.0, 1.0, 2.0}) twice.integrate(scan({kA, kA}, t), scan({kA, kA}, t), t);
  EXPECT_FALSE(is_occupied(twice, kA));
}

TEST(VoxelLayer, GapToleratesAMissedScan)
{
  mp::VoxelLayer layer{mp::PerceptionConfig{}};
  hit(layer, {kA}, 0.0, 0.5);
  layer.integrate(scan({}, 0.6), scan({}, 0.6), 0.6);  // a scan without a return on it
  hit(layer, {kA}, 0.7, 2.0);
  EXPECT_TRUE(is_occupied(layer, kA));
}

TEST(VoxelLayer, AGapLongerThanGapSRestartsTheConfirmation)
{
  mp::VoxelLayer layer{mp::PerceptionConfig{}};
  hit(layer, {kA}, 0.0, 0.5);
  hit(layer, {kA}, 1.7, 2.5);  // 1.2 s without a hit: the streak starts again at 1.7
  EXPECT_FALSE(is_occupied(layer, kA));
  hit(layer, {kA}, 2.6, 3.7);
  EXPECT_TRUE(is_occupied(layer, kA));
}

TEST(VoxelLayer, DecaysAfterDecayS)
{
  mp::VoxelLayer layer{mp::PerceptionConfig{}};
  hit(layer, {kA}, 0.0, 2.0);
  ASSERT_TRUE(is_occupied(layer, kA));
  const auto revision = layer.revision();
  hit(layer, {}, 2.1, 11.9);  // nothing seen: the voxel is neither hit nor passed through
  EXPECT_TRUE(is_occupied(layer, kA));
  hit(layer, {}, 12.0, 12.1);
  EXPECT_FALSE(is_occupied(layer, kA));
  EXPECT_NE(layer.state(layer.voxel_of(kA)), mp::VoxelState::Free);  // forgotten, not observed free
  EXPECT_GT(layer.revision(), revision);
}

TEST(VoxelLayer, ClearsOnlyAlongRays)
{
  mp::VoxelLayer layer{mp::PerceptionConfig{}};
  hit(layer, {kA, kB}, 0.0, 2.0);
  ASSERT_TRUE(is_occupied(layer, kA));
  ASSERT_TRUE(is_occupied(layer, kB));
  // the obstacle at A is gone: the rays that ended there now end 2 m behind it; nothing looks towards B
  const Vector3d behind_a = kSensor + (kA - kSensor) * (5.0 / 3.0);
  const auto through = scan({behind_a}, 0.0);
  for (int k = 1; k <= 3; ++k) layer.integrate(through, scan({}, 0.0), 2.0 + 0.1 * k);
  EXPECT_EQ(layer.state(layer.voxel_of(kA)), mp::VoxelState::Free);
  EXPECT_TRUE(is_occupied(layer, kB));  // no ray crossed it
  ASSERT_EQ(layer.occupied().size(), 1u);
}

TEST(VoxelLayer, OneGrazingScanDoesNotClear)
{
  mp::VoxelLayer layer{mp::PerceptionConfig{}};  // clear_scans 3
  hit(layer, {kA}, 0.0, 2.0);
  const Vector3d behind_a = kSensor + (kA - kSensor) * (5.0 / 3.0);
  layer.integrate(scan({behind_a}, 2.1), scan({}, 2.1), 2.1);
  layer.integrate(scan({behind_a}, 2.2), scan({}, 2.2), 2.2);
  EXPECT_TRUE(is_occupied(layer, kA));
  hit(layer, {kA}, 2.3, 2.3);  // hit again: the count starts over
  layer.integrate(scan({behind_a}, 2.4), scan({}, 2.4), 2.4);
  layer.integrate(scan({behind_a}, 2.5), scan({}, 2.5), 2.5);
  EXPECT_TRUE(is_occupied(layer, kA));
}

TEST(VoxelLayer, AVoxelHitInTheSameScanIsNotCleared)
{
  mp::VoxelLayer layer{mp::PerceptionConfig{}};
  hit(layer, {kA}, 0.0, 2.0);
  // range noise at a surface: every scan one ray ends in A's voxel and another passes through it to just behind
  const Vector3d just_behind = kSensor + (kA - kSensor) * (3.2 / 3.0);
  for (int k = 1; k <= 10; ++k) {
    const double t = 2.0 + 0.1 * k;
    layer.integrate(scan({kA, just_behind}, t), scan({kA}, t), t);
  }
  EXPECT_TRUE(is_occupied(layer, kA));
}

TEST(VoxelLayer, ShadowedCellsStayUnobserved)
{
  mp::VoxelLayer layer{mp::PerceptionConfig{}};
  const Vector3d behind = kSensor + (kA - kSensor) * (4.0 / 3.0);
  // an obstacle behind A, confirmed from the side
  hit(layer, {behind}, 0.0, 2.0, Vector3d(4.0, 3.0, 1.0));
  ASSERT_TRUE(is_occupied(layer, behind));
  // from the front A hides it: the rays end at A
  hit(layer, {kA}, 2.1, 6.0);
  EXPECT_TRUE(is_occupied(layer, kA));
  EXPECT_TRUE(is_occupied(layer, behind));  // not seen, not cleared
  // and empty space behind A was never observed
  const Vector3d shadow = kSensor + (kA - kSensor) * (4.5 / 3.0);
  EXPECT_EQ(layer.state(layer.voxel_of(shadow)), mp::VoxelState::Unobserved);
}

TEST(VoxelLayer, RaysStopShortOfTheirEnd)
{
  mp::VoxelLayer layer{mp::PerceptionConfig{}};  // clear_margin_m 0.10
  hit(layer, {kA}, 0.0, 2.0);
  // returns 3 cm behind A along the ray (range noise on the same surface, landing in the next voxel): no ray reaches
  // through A's voxel, so A is not passed through
  const Vector3d next = kA + (kA - kSensor).normalized() * 0.03;
  for (int k = 1; k <= 5; ++k) layer.integrate(scan({next}, 0.0), scan({}, 0.0), 2.0 + 0.1 * k);
  EXPECT_TRUE(is_occupied(layer, kA));
}

TEST(VoxelLayer, OutsideTheBandOrRangeIsIgnored)
{
  mp::VoxelLayer layer{mp::PerceptionConfig{}};  // band 0.05-2.2 m, range 6 m
  const std::vector<Vector3d> outside = {Vector3d(3.0, 0.0, 0.02), Vector3d(3.0, 0.0, 2.5), Vector3d(7.5, 0.0, 1.0)};
  std::vector<Vector3d> all = outside;
  all.push_back(kA);  // the control: inside the band and the range
  hit(layer, all, 0.0, 3.0);
  for (const auto & p : outside) EXPECT_EQ(layer.state(layer.voxel_of(p)), mp::VoxelState::Unobserved);
  ASSERT_EQ(layer.occupied().size(), 1u);
  EXPECT_TRUE(is_occupied(layer, kA));
}

TEST(VoxelLayer, RefusesOutOfOrderTimes)
{
  mp::VoxelLayer layer{mp::PerceptionConfig{}};
  layer.integrate(scan({kA}, 1.0), scan({kA}, 1.0), 1.0);
  EXPECT_THROW(layer.integrate(scan({kA}, 0.5), scan({kA}, 0.5), 0.5), std::invalid_argument);
  layer.integrate(scan({kA}, 1.0), scan({kA}, 1.0), 1.0);  // the same time is accepted
}

TEST(VoxelLayer, OccupiedIsSortedAndClearEmptiesIt)
{
  mp::VoxelLayer layer{mp::PerceptionConfig{}};
  hit(layer, {kB, kA, Vector3d(-2.0, 1.0, 0.5)}, 0.0, 2.0);
  const auto voxels = layer.occupied();
  ASSERT_EQ(voxels.size(), 3u);
  for (size_t i = 1; i < voxels.size(); ++i)
    EXPECT_TRUE(std::make_tuple(voxels[i - 1].x(), voxels[i - 1].y(), voxels[i - 1].z()) <
                std::make_tuple(voxels[i].x(), voxels[i].y(), voxels[i].z()));
  layer.clear();
  EXPECT_TRUE(layer.occupied().empty());
  EXPECT_EQ(layer.state(layer.voxel_of(kA)), mp::VoxelState::Unobserved);
  layer.integrate(scan({kA}, 0.0), scan({kA}, 0.0), 0.0);  // a cleared layer starts its clock again
}

TEST(VoxelLayer, SimulationSpeedInvariant)
{
  mp::VoxelLayer fast{mp::PerceptionConfig{}}, slow{mp::PerceptionConfig{}};
  for (int k = 0; k <= 25; ++k) {
    const double t = 0.1 * k;
    const std::vector<Vector3d> hits = {kA, Vector3d(2.0 + 0.01 * k, 1.0, 0.8)};
    fast.integrate(scan(hits, t), scan(hits, t), t);
    slow.integrate(scan(hits, t), scan(hits, t), t);
    std::this_thread::sleep_for(std::chrono::milliseconds(3));  // only `slow`'s wall clock moves on between scans
    slow.state(slow.voxel_of(kA));
  }
  EXPECT_FALSE(fast.occupied().empty());
  EXPECT_EQ(fast.occupied(), slow.occupied());
  EXPECT_EQ(fast.revision(), slow.revision());
}
