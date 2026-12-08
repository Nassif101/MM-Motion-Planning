// Phase 5C Task 2 (docs/superpowers/plans/2026-12-07-phase5c-workers.md): who is a worker. The worker view built from
// the planners' world: scenario movers and perceived tracks, then the workers perception found standing; never a box a
// demo user placed.
#include <gtest/gtest.h>

#include "mobile_manipulator_medium/workers.hpp"

namespace mmd = mobile_manipulator_medium;
namespace mmm = mobile_manipulator_mpc;
using Eigen::Vector2d;
using Eigen::Vector3d;

TEST(Workers, DemoBoxesAreNotWorkers)
{
  // Review Focus 1: a box dragged in the plant viewer (World::update_box) gets no 0.4 m and no ladder; F2's own
  // reserved boxes (with_extra_movers) are no workers either. Mutant: every mover is a worker
  mmm::World world;
  world.update_box("crate", Vector3d(4.0, 0.0, 0.5), 0.3, Vector3d(1.0, 1.0, 1.0), 5.0);
  world.update_box("person_sized", Vector3d(6.0, 0.0, 0.9), 0.0, Vector3d(0.5, 0.5, 1.8), 5.0);
  EXPECT_TRUE(mmd::workers_of(world, 5.0).empty());
  mmm::ObstacleBox reserved{"reserve/w/stop", Eigen::Isometry3d::Identity(), Vector3d(1.2, 1.2, 1.8)};
  EXPECT_TRUE(mmd::workers_of(world.with_extra_movers({reserved}, 5.0), 5.0).empty());
}

TEST(Workers, MoversAndTracksAreWorkers)
{
  mmm::World world;
  world.update_mover("worker", Vector2d(3.0, 1.0), Vector3d(0.5, 0.6, 1.8), 4.9);
  world.update_mover("worker", Vector2d(3.0, 0.92), Vector3d(0.5, 0.6, 1.8), 5.0);
  world.update_track("track/2", Vector3d(7.0, -1.0, 0.9), 0.0, Vector3d(0.6, 0.5, 1.7), Vector3d(0.5, 0.0, 0.0), 5.0);
  world.update_box("crate", Vector3d(4.0, 0.0, 0.5), 0.0, Vector3d(1.0, 1.0, 1.0), 5.0);
  const auto workers = mmd::workers_of(world, 5.0);
  ASSERT_EQ(workers.size(), 2u);  // by name: track/2, worker
  EXPECT_EQ(workers[0].name, "track/2");
  EXPECT_LT((workers[0].center - Vector2d(7.0, -1.0)).norm(), 1e-12);
  EXPECT_LT((workers[0].half - Vector2d(0.3, 0.25)).norm(), 1e-12);
  EXPECT_LT((workers[0].velocity - Vector2d(0.5, 0.0)).norm(), 1e-12);
  EXPECT_DOUBLE_EQ(workers[0].height, 1.7);
  EXPECT_FALSE(workers[0].detected_standing);
  EXPECT_EQ(workers[1].name, "worker");
  EXPECT_LT((workers[1].center - Vector2d(3.0, 0.92)).norm(), 1e-12);
  EXPECT_LT((workers[1].half - Vector2d(0.25, 0.3)).norm(), 1e-12);
  EXPECT_NEAR(workers[1].velocity.y(), -0.8, 1e-9);
  EXPECT_DOUBLE_EQ(workers[1].height, 1.8);
  // a stale mover is no worker any more
  EXPECT_TRUE(mmd::workers_of(world, 5.0 + mmm::kMoverStaleS + 0.1).empty());
}

TEST(Workers, WorkersOfIncludesStandingDetections)
{
  // design G7: a worker-sized detection that stood still is a worker in the perceived condition (velocity zero,
  // detected_standing), listed after the movers and tracks
  mmm::World world;
  world.update_track("track/2", Vector3d(7.0, -1.0, 0.9), 0.0, Vector3d(0.5, 0.5, 1.8), Vector3d(0.5, 0.0, 0.0), 5.0);
  world.set_standing_workers({mmm::StandingWorker{"stood/1", Vector3d(3.2, 0.4, 0.9), Vector3d(0.5, 0.5, 1.8), 2.1}});
  const auto workers = mmd::workers_of(world, 5.0);
  ASSERT_EQ(workers.size(), 2u);
  EXPECT_EQ(workers[0].name, "track/2");
  EXPECT_EQ(workers[1].name, "stood/1");
  EXPECT_TRUE(workers[1].detected_standing);
  EXPECT_LT((workers[1].center - Vector2d(3.2, 0.4)).norm(), 1e-12);
  EXPECT_LT((workers[1].half - Vector2d(0.25, 0.25)).norm(), 1e-12);
  EXPECT_EQ(workers[1].velocity, Vector2d::Zero());
  EXPECT_DOUBLE_EQ(workers[1].height, 1.8);
  // standing workers do not go stale with the movers' clock: perception withdraws them itself
  const auto later = mmd::workers_of(world, 5.0 + mmm::kMoverStaleS + 0.1);
  ASSERT_EQ(later.size(), 1u);
  EXPECT_EQ(later[0].name, "stood/1");
}
