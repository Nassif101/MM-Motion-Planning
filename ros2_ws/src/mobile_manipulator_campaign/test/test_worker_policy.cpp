// Phase 5C Task 3 (design D1): the worker policy's logic, without the plant: who stands still, who is in the way, the
// blocks, the 10 s wait, "blocked", and resuming.
#include <gtest/gtest.h>

#include <cmath>

#include "mobile_manipulator_campaign/worker_policy.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmd = mobile_manipulator_medium;
using Eigen::Vector2d;

namespace
{
// A straight route along +x from the robot at the origin, 12 m.
const std::vector<Vector2d> kRoute = {Vector2d(0.0, 0.0), Vector2d(12.0, 0.0)};

mmd::Worker worker(const std::string & name, double x, double y, double vx = 0.0, double vy = 0.0, bool standing = false)
{
  return {name, Vector2d(x, y), Vector2d(0.25, 0.25), Vector2d(vx, vy), 1.8, standing};
}
mmc::PolicyOutput step(mmc::WorkerPolicy & policy, double t, std::vector<mmd::Worker> workers, const std::vector<Vector2d> & route = kRoute)
{
  return policy.update({t, std::move(workers), route});
}
// A worker standing at (x, y) from t0: the policy's outputs every 0.1 s up to t1 (inclusive); the last one.
mmc::PolicyOutput stand(mmc::WorkerPolicy & policy, double t0, double t1, double x = 3.0, double y = 0.0, const std::string & name = "w")
{
  mmc::PolicyOutput out;
  for (int k = 0; t0 + 0.1 * k <= t1 + 1e-9; ++k) out = step(policy, t0 + 0.1 * k, {worker(name, x, y)});
  return out;
}
}  // namespace

TEST(RouteBand, FlatAtTheRobotRoundedBeyond)
{
  const Vector2d half(0.65, 0.65);
  EXPECT_TRUE(mmc::meets_route_band(kRoute, Vector2d(3.0, 0.0), half, 0.385, 6.0));
  EXPECT_TRUE(mmc::meets_route_band(kRoute, Vector2d(3.0, 1.0), half, 0.385, 6.0));    // its edge 0.35 m from the line
  EXPECT_FALSE(mmc::meets_route_band(kRoute, Vector2d(3.0, 1.1), half, 0.385, 6.0));   // 0.45 m: outside the band
  EXPECT_FALSE(mmc::meets_route_band(kRoute, Vector2d(-1.0, 0.0), half, 0.385, 6.0));  // behind the robot
  EXPECT_FALSE(mmc::meets_route_band(kRoute, Vector2d(7.0, 0.0), half, 0.385, 6.0));   // beyond the reach (6.35 m)
  EXPECT_TRUE(mmc::meets_route_band(kRoute, Vector2d(6.5, 0.0), half, 0.385, 6.0));
  // round a corner: the band follows the route, and is rounded at the corner
  const std::vector<Vector2d> corner = {Vector2d(0.0, 0.0), Vector2d(2.0, 0.0), Vector2d(2.0, 4.0)};
  EXPECT_TRUE(mmc::meets_route_band(corner, Vector2d(2.0, 3.0), half, 0.385, 6.0));
  EXPECT_FALSE(mmc::meets_route_band(corner, Vector2d(4.0, 0.0), half, 0.385, 6.0));  // straight on, off the route
  EXPECT_TRUE(mmc::meets_route_band(corner, Vector2d(2.9, -0.9), half, 0.385, 6.0));  // at the corner's outside: 0.35 m
  EXPECT_FALSE(mmc::meets_route_band({}, Vector2d(0.0, 0.0), half, 0.385, 6.0));      // no route
}

TEST(WorkerPolicy, StillAfterTwoSeconds)
{
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  for (int k = 0; k <= 19; ++k) EXPECT_TRUE(step(policy, 0.1 * k, {worker("w", 3.0, 0.0, 0.1, 0.0)}).still.empty()) << k;
  EXPECT_EQ(step(policy, 2.0, {worker("w", 3.0, 0.0, 0.1, 0.0)}).still.count("w"), 1u);
  // a worker who slows only for a moment is not standing: the two seconds start again
  mmc::WorkerPolicy other{mmd::WorkerConfig{}};
  for (int k = 0; k <= 15; ++k) step(other, 0.1 * k, {worker("w", 3.0, 0.0, 0.1, 0.0)});
  step(other, 1.6, {worker("w", 3.0, 0.0, 0.8, 0.0)});
  for (int k = 17; k <= 35; ++k) EXPECT_TRUE(step(other, 0.1 * k, {worker("w", 3.0, 0.0, 0.1, 0.0)}).still.empty()) << k;
  EXPECT_FALSE(step(other, 3.7, {worker("w", 3.0, 0.0, 0.1, 0.0)}).still.empty());
}

TEST(WorkerPolicy, StillWorkerAheadBlocks)
{
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  int changes = 0;
  mmc::PolicyOutput out;
  for (int k = 0; k <= 40; ++k) {
    out = step(policy, 0.1 * k, {worker("w", 3.0, 0.0)});
    changes += out.blocks_changed;
    if (k < 20) EXPECT_TRUE(out.blocks.empty());
  }
  ASSERT_EQ(out.blocks.size(), 1u);
  EXPECT_EQ(out.blocks.front().worker, "w");
  EXPECT_LT((out.blocks.front().center - Vector2d(3.0, 0.0)).norm(), 1e-12);
  EXPECT_LT((out.blocks.front().half - Vector2d(0.65, 0.65)).norm(), 1e-12);  // 0.25 + 0.4
  EXPECT_EQ(changes, 1);
  EXPECT_TRUE(policy.blocked());
}

TEST(WorkerPolicy, AWorkerFoundStandingBlocksAtOnce)
{
  // design G7: perception watched it stand for its own confirmation time
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  const auto out = step(policy, 5.0, {worker("stood/1", 3.0, 0.0, 0.0, 0.0, true)});
  EXPECT_EQ(out.still.count("stood/1"), 1u);
  ASSERT_EQ(out.blocks.size(), 1u);
  EXPECT_TRUE(out.blocks_changed);
}

TEST(WorkerPolicy, WorkerBesideOrBehindDoesNotBlock)
{
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  mmc::PolicyOutput out;
  for (int k = 0; k <= 40; ++k) out = step(policy, 0.1 * k, {worker("beside", 3.0, 1.1), worker("behind", -1.0, 0.0)});
  EXPECT_TRUE(out.blocks.empty());
  EXPECT_FALSE(policy.blocked());
  EXPECT_EQ(out.still.count("beside"), 1u);  // F2 still keeps its distance and slows
  EXPECT_EQ(out.still.count("behind"), 1u);
  // a walking worker in the lane is F2's matter (people first), never a route block
  mmc::WorkerPolicy walking{mmd::WorkerConfig{}};
  for (int k = 0; k <= 40; ++k) out = step(walking, 0.1 * k, {worker("w", 3.0, 0.5 - 0.08 * k, 0.0, -0.8)});
  EXPECT_TRUE(out.blocks.empty());
  EXPECT_TRUE(out.still.empty());
}

TEST(WorkerPolicy, JitterDoesNotFlickerTheBlock)
{
  // Review Focus 5: a track's speed flickering around the thresholds (0.1 / 0.25 m/s every 0.1 s, its position
  // within a centimetre): the block stays, and nothing asks for a re-plan after the first. Mutant: no hysteresis
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  ASSERT_EQ(stand(policy, 0.0, 2.5).blocks.size(), 1u);
  for (int k = 1; k <= 50; ++k) {
    const double speed = k % 2 ? 0.25 : 0.1, sign = (k / 2) % 2 ? 1.0 : -1.0;
    const auto out = step(policy, 2.5 + 0.1 * k, {worker("w", 3.0 + 0.01 * sign, 0.0, sign * speed, 0.0)});
    EXPECT_EQ(out.blocks.size(), 1u) << k;
    EXPECT_FALSE(out.blocks_changed) << k;
    EXPECT_EQ(out.still.count("w"), 1u) << k;
  }
}

TEST(WorkerPolicy, WalkingAgainLiftsTheBlock)
{
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  ASSERT_EQ(stand(policy, 0.0, 3.0).blocks.size(), 1u);
  mmc::PolicyOutput out;
  for (int k = 1; k <= 4; ++k) {  // 0.4 m/s: 0.16 m so far, under walk_m; 0.3 s of it, under walk_s
    out = step(policy, 3.0 + 0.1 * k, {worker("w", 3.0, -0.04 * k, 0.0, -0.4)});
    EXPECT_EQ(out.blocks.size(), 1u) << k;
  }
  step(policy, 3.5, {worker("w", 3.0, -0.20, 0.0, -0.4)});
  out = step(policy, 3.6, {worker("w", 3.0, -0.24, 0.0, -0.4)});  // 0.5 s above walk_speed_mps
  EXPECT_TRUE(out.blocks.empty());
  EXPECT_TRUE(out.blocks_changed);
  EXPECT_TRUE(out.still.empty());
  EXPECT_FALSE(policy.blocked());
  // ... or it shuffled walk_m away without ever being fast
  mmc::WorkerPolicy slow{mmd::WorkerConfig{}};
  ASSERT_EQ(stand(slow, 0.0, 3.0).blocks.size(), 1u);
  EXPECT_EQ(step(slow, 3.1, {worker("w", 3.0, -0.29, 0.0, -0.1)}).blocks.size(), 1u);
  out = step(slow, 3.2, {worker("w", 3.0, -0.31, 0.0, -0.1)});
  EXPECT_TRUE(out.blocks.empty());
  EXPECT_TRUE(out.blocks_changed);
}

TEST(WorkerPolicy, VanishedWorkerLiftsTheBlock)
{
  // anti-goal 4: a blocking worker absent from the input (a track ended, a standing detection withdrawn): the block
  // lifts at once. Mutant: the block kept for a worker no longer reported
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  ASSERT_EQ(stand(policy, 0.0, 3.0).blocks.size(), 1u);
  const auto out = step(policy, 3.1, {});
  EXPECT_TRUE(out.blocks.empty());
  EXPECT_TRUE(out.blocks_changed);
  EXPECT_FALSE(policy.blocked());
  // back again, it has to stand its two seconds anew
  EXPECT_TRUE(step(policy, 3.2, {worker("w", 3.0, 0.0)}).blocks.empty());
}

TEST(WorkerPolicy, ABlockStaysWhileTheWorkerStandsWhateverTheRoute)
{
  // the robot took another way: the worker no longer meets the route, but the block stays in the map while the worker
  // stands there, or the next re-plan would choose the blocked way again
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  ASSERT_EQ(stand(policy, 0.0, 3.0).blocks.size(), 1u);
  const std::vector<Vector2d> detour = {Vector2d(0.0, 0.0), Vector2d(0.0, 8.0)};
  const auto out = step(policy, 3.1, {worker("w", 3.0, 0.0)}, detour);
  EXPECT_EQ(out.blocks.size(), 1u);
  EXPECT_FALSE(out.blocks_changed);
}

TEST(WorkerPolicy, ShortDetourAdoptedAtOnce)
{
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  EXPECT_TRUE(policy.may_adopt(40.0, 8.0, 0.0));  // not blocked: any route
  stand(policy, 0.0, 2.0);                        // the block begins at 2.0 s
  ASSERT_TRUE(policy.blocked());
  EXPECT_TRUE(policy.may_adopt(9.5, 8.0, 2.0));   // 1.5 m and 19 % longer
  EXPECT_TRUE(policy.may_adopt(10.0, 8.0, 2.0));  // exactly 25 %
  EXPECT_FALSE(policy.may_adopt(10.1, 8.0, 2.0));
  EXPECT_FALSE(policy.may_adopt(35.1, 30.0, 2.0));  // 17 % but more than 5 m longer
  EXPECT_TRUE(policy.may_adopt(35.0, 30.0, 2.0));
}

TEST(WorkerPolicy, LongDetourWaitsForTheWait)
{
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  stand(policy, 0.0, 2.0);
  EXPECT_FALSE(policy.may_adopt(40.0, 8.0, 2.0 + 9.9));
  EXPECT_TRUE(policy.may_adopt(40.0, 8.0, 2.0 + 10.0));
}

TEST(WorkerPolicy, BlockedOnceAfterTheWait)
{
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  stand(policy, 0.0, 2.0);
  policy.no_route(3.0);
  int events = 0;
  for (int k = 21; k <= 300; ++k) {
    const auto out = step(policy, 0.1 * k, {worker("w", 3.0, 0.0)});
    if (out.blocked_event) {
      ++events;
      EXPECT_NEAR(0.1 * k, 12.0, 1e-6);  // the block began at 2.0 s
    }
  }
  EXPECT_EQ(events, 1);
  // a search that finds a route never reports "blocked"
  mmc::WorkerPolicy found{mmd::WorkerConfig{}};
  for (int k = 0; k <= 300; ++k) EXPECT_FALSE(step(found, 0.1 * k, {worker("w", 3.0, 0.0)}).blocked_event);
  // a search that fails only after the wait reports at once
  mmc::WorkerPolicy late{mmd::WorkerConfig{}};
  stand(late, 0.0, 14.0);
  late.no_route(14.0);
  EXPECT_TRUE(step(late, 14.1, {worker("w", 3.0, 0.0)}).blocked_event);
  EXPECT_FALSE(step(late, 14.2, {worker("w", 3.0, 0.0)}).blocked_event);
}

TEST(WorkerPolicy, TwoWorkersBlockUntilBothLeave)
{
  // Review Focus 2: one block each; the way is clear only when every block has lifted; the wait counts from the
  // first block and "blocked" comes once
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  mmc::PolicyOutput out;
  for (int k = 0; k <= 30; ++k) out = step(policy, 0.1 * k, {worker("a", 3.0, 0.0), worker("b", 5.0, 0.2)});
  ASSERT_EQ(out.blocks.size(), 2u);
  EXPECT_EQ(out.blocks[0].worker, "a");
  EXPECT_EQ(out.blocks[1].worker, "b");
  policy.no_route(3.0);
  out = step(policy, 3.1, {worker("b", 5.0, 0.2)});  // a left
  EXPECT_EQ(out.blocks.size(), 1u);
  EXPECT_TRUE(out.blocks_changed);
  EXPECT_TRUE(policy.blocked());
  EXPECT_FALSE(policy.may_adopt(40.0, 8.0, 11.9));  // still counted from 2.0 s
  EXPECT_TRUE(policy.may_adopt(40.0, 8.0, 12.0));
  out = step(policy, 3.2, {});  // b left too
  EXPECT_TRUE(out.blocks.empty());
  EXPECT_TRUE(out.blocks_changed);
  EXPECT_FALSE(policy.blocked());
  EXPECT_TRUE(policy.may_adopt(40.0, 8.0, 3.2));
}

TEST(WorkerPolicy, NewGoalRestartsTheTimers)
{
  // Review Focus 4: a new goal while blocked: the blocks are made anew for the new route and the wait starts again;
  // who stands still is remembered
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  stand(policy, 0.0, 10.0);  // blocked since 2.0 s
  policy.no_route(5.0);
  policy.new_goal();
  EXPECT_FALSE(policy.blocked());
  auto out = step(policy, 10.1, {worker("w", 3.0, 0.0)});
  EXPECT_EQ(out.still.count("w"), 1u);  // no second two seconds
  ASSERT_EQ(out.blocks.size(), 1u);
  EXPECT_FALSE(out.blocks_changed);  // the map already has this block (the Task 3 review's I2)
  EXPECT_FALSE(policy.may_adopt(40.0, 8.0, 12.5));  // 10 s from the first block would have passed
  EXPECT_FALSE(policy.may_adopt(40.0, 8.0, 20.0));
  EXPECT_TRUE(policy.may_adopt(40.0, 8.0, 20.1));
  for (int k = 102; k <= 300; ++k) EXPECT_FALSE(step(policy, 0.1 * k, {worker("w", 3.0, 0.0)}).blocked_event);  // no_route was the old goal's
  policy.reset();
  EXPECT_TRUE(step(policy, 30.1, {worker("w", 3.0, 0.0)}).still.empty());  // everything forgotten
}

// ---- The Task 3 review ----

TEST(RouteBand, DegenerateRoutes)
{
  const Vector2d half(0.65, 0.65);
  EXPECT_FALSE(mmc::meets_route_band({Vector2d(0.0, 0.0)}, Vector2d(0.0, 0.0), half, 0.385, 6.0));  // one point: no way ahead
  const std::vector<Vector2d> doubled = {Vector2d(0.0, 0.0), Vector2d(0.0, 0.0), Vector2d(4.0, 0.0), Vector2d(4.0, 0.0)};
  EXPECT_TRUE(mmc::meets_route_band(doubled, Vector2d(3.0, 0.0), half, 0.385, 6.0));
  EXPECT_FALSE(mmc::meets_route_band(doubled, Vector2d(3.0, 1.1), half, 0.385, 6.0));
  EXPECT_TRUE(mmc::meets_route_band(kRoute, Vector2d(0.2, 0.0), half, 0.385, 6.0));  // a box over the route's start
}

TEST(WorkerPolicy, ALaterWorkerGetsItsOwnWait)
{
  // I1: the robot passed beside worker A, who keeps standing (its block stays in the map); a worker B who stands in
  // the new way later gets the whole wait. Mutant: the wait counted from the goal's first block
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  ASSERT_TRUE(stand(policy, 0.0, 3.0, 3.0, 0.0, "a").blocks.size() == 1u);
  EXPECT_TRUE(policy.blocked());
  const std::vector<Vector2d> beside = {Vector2d(0.0, -1.5), Vector2d(12.0, -1.5)};  // the pass-beside route
  mmc::PolicyOutput out;
  for (int k = 31; k <= 400; ++k) out = step(policy, 0.1 * k, {worker("a", 3.0, 0.0)}, beside);
  EXPECT_EQ(out.blocks.size(), 1u);  // still in the map
  EXPECT_FALSE(policy.blocked());    // but not in the robot's way
  EXPECT_TRUE(policy.may_adopt(40.0, 8.0, 40.0));
  for (int k = 401; k <= 421; ++k) out = step(policy, 0.1 * k, {worker("a", 3.0, 0.0), worker("b", 5.0, -1.5)}, beside);
  ASSERT_EQ(out.blocks.size(), 2u);  // b still from 40.1 s: blocks at 42.1 s
  EXPECT_TRUE(policy.blocked());
  policy.no_route(42.2);
  EXPECT_FALSE(policy.may_adopt(40.0, 8.0, 42.2));
  EXPECT_FALSE(policy.may_adopt(40.0, 8.0, 52.0));
  EXPECT_TRUE(policy.may_adopt(40.0, 8.0, 52.1));
  int events = 0;
  for (int k = 422; k <= 600; ++k) {
    const auto o = step(policy, 0.1 * k, {worker("a", 3.0, 0.0), worker("b", 5.0, -1.5)}, beside);
    if (o.blocked_event) {
      ++events;
      EXPECT_NEAR(0.1 * k, 52.1, 1e-6);
    }
  }
  EXPECT_EQ(events, 1);
}

TEST(WorkerPolicy, NewGoalDropsABlockTheNewRouteDoesNotMeet)
{
  // I2 (Review Focus 4): no block outlives the goal it was made for. After a new goal whose route does not meet the
  // worker, the block is gone and the session is told (it rebuilds its layer). Mutant: blocks_changed judged against
  // an emptied memory ({} == {}: the stale block stays in the session's map)
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  ASSERT_EQ(stand(policy, 0.0, 5.0).blocks.size(), 1u);
  policy.new_goal();
  const std::vector<Vector2d> away = {Vector2d(0.0, 0.0), Vector2d(0.0, -8.0)};
  auto out = step(policy, 5.1, {worker("w", 3.0, 0.0)}, away);
  EXPECT_TRUE(out.blocks.empty());
  EXPECT_TRUE(out.blocks_changed);
  EXPECT_FALSE(step(policy, 5.2, {worker("w", 3.0, 0.0)}, away).blocks_changed);
  // the same worker in the new goal's way: the block is the one the map already has
  mmc::WorkerPolicy same{mmd::WorkerConfig{}};
  ASSERT_EQ(stand(same, 0.0, 5.0).blocks.size(), 1u);
  same.new_goal();
  out = step(same, 5.1, {worker("w", 3.0, 0.0)});
  EXPECT_EQ(out.blocks.size(), 1u);
  EXPECT_FALSE(out.blocks_changed);
}

TEST(WorkerPolicy, RouteFoundWithdrawsNoRoute)
{
  // I3a: a search that failed, then one that found a route (the map changed elsewhere, a retry): no "blocked" while the
  // robot drives the route it found. Mutant: no_route kept
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  stand(policy, 0.0, 2.0);
  policy.no_route(3.0);
  policy.route_found();
  for (int k = 21; k <= 300; ++k) EXPECT_FALSE(step(policy, 0.1 * k, {worker("w", 3.0, 0.0)}).blocked_event) << k;
}

TEST(WorkerPolicy, AShortGapDoesNotRestartTheWait)
{
  // M2: the standing detection drops out for half a second and comes back under another name: one wait, one "blocked".
  // A gap longer than still_s is a new episode. Mutant: any empty cycle ends the episode
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  int events = 0;
  double at = 0.0;
  for (int k = 0; k <= 300; ++k) {
    const double t = 0.1 * k;
    std::vector<mmd::Worker> workers;
    if (t < 6.0 - 1e-9) workers.push_back(worker("stood/1", 3.0, 0.0, 0.0, 0.0, true));
    else if (t > 6.5 - 1e-9) workers.push_back(worker("stood/2", 3.0, 0.0, 0.0, 0.0, true));
    const auto out = step(policy, t, workers);
    if (k == 5 || std::abs(t - 7.0) < 1e-9) policy.no_route(t);  // each search on a changed map fails again
    if (out.blocked_event) {
      ++events;
      at = t;
    }
  }
  EXPECT_EQ(events, 1);
  EXPECT_NEAR(at, 10.0, 1e-6);  // from the first block at 0 s
  mmc::WorkerPolicy apart{mmd::WorkerConfig{}};
  stand(apart, 0.0, 5.0);       // blocked from 2.0 s
  for (int k = 51; k <= 80; ++k) step(apart, 0.1 * k, {});  // gone for 3 s
  stand(apart, 8.1, 10.1);      // blocks again at 10.1 s
  EXPECT_FALSE(apart.may_adopt(40.0, 8.0, 20.0));
  EXPECT_TRUE(apart.may_adopt(40.0, 8.0, 20.1));
}

TEST(WorkerPolicy, AWorkerBesideTheRobotDoesNotBlockItsOwnPlace)
{
  // I4: a worker who stops beside the robot (or beside its rear) is not ahead: no block over the robot's own place.
  // One standing beside the lane ahead of the robot blocks. Mutant: the band's flat start alone
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  mmc::PolicyOutput out;
  for (int k = 0; k <= 30; ++k) out = step(policy, 0.1 * k, {worker("beside", 0.0, 0.9), worker("rear", -0.3, -0.9)});
  EXPECT_TRUE(out.blocks.empty());
  EXPECT_EQ(out.still.size(), 2u);
  mmc::WorkerPolicy ahead{mmd::WorkerConfig{}};
  for (int k = 0; k <= 30; ++k) out = step(ahead, 0.1 * k, {worker("ahead", 0.9, 0.9)});
  EXPECT_EQ(out.blocks.size(), 1u);
}

TEST(WorkerPolicy, TimeGoingBackStartsAnew)
{
  // M3: a new run on the same policy without reset(): nothing of the old run's timers is left pointing ahead
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  ASSERT_EQ(stand(policy, 20.0, 25.0).blocks.size(), 1u);
  auto out = step(policy, 1.0, {worker("w", 3.0, 0.0)});
  EXPECT_TRUE(out.still.empty());
  EXPECT_FALSE(policy.blocked());
  EXPECT_EQ(stand(policy, 1.1, 3.0).blocks.size(), 1u);  // its two seconds counted from 1.0 s
}

// ---- The Task 5 review ----

TEST(WorkerPolicy, AStandingDetectionThatWalksIsNotStillAgainAtOnce)
{
  // I2: perception keeps exporting a worker it knew standing at the place it is seen while it steps off (until its
  // track is born). Found standing, it is still at once; once it has walked, it is still again only after standing
  // still_s in one place, not at the next report. Mutant: "found standing" always still at once (a block made and
  // lifted every 0.3 m of the walk, each one a map rebuild and a re-plan)
  mmc::WorkerPolicy policy{mmd::WorkerConfig{}};
  auto out = step(policy, 0.0, {worker("stood/1", 3.0, 1.5, 0.0, 0.0, true)}, kRoute);
  EXPECT_EQ(out.still.count("stood/1"), 1u);  // beside the lane (its clearance 0.85 m from the line): no block yet
  EXPECT_TRUE(out.blocks.empty());
  int changes = 0;
  for (int k = 1; k <= 12; ++k) {  // walks onto the lane at 1 m/s, reported every 0.1 s
    out = step(policy, 0.1 * k, {worker("stood/1", 3.0, 1.5 - 0.1 * k, 0.0, 0.0, true)}, kRoute);
    changes += out.blocks_changed;
    EXPECT_TRUE(out.blocks.empty()) << k;
    if (k >= 4) EXPECT_TRUE(out.still.empty()) << k;  // more than walk_m from where it stood: walking
  }
  EXPECT_EQ(changes, 0);
  // it stops at the lane's edge at (3.0, 0.3): still, and a block, two seconds later
  for (int k = 13; k <= 31; ++k) EXPECT_TRUE(step(policy, 0.1 * k, {worker("stood/1", 3.0, 0.3, 0.0, 0.0, true)}, kRoute).blocks.empty()) << k;
  out = step(policy, 3.2, {worker("stood/1", 3.0, 0.3, 0.0, 0.0, true)}, kRoute);
  EXPECT_EQ(out.blocks.size(), 1u);
  EXPECT_TRUE(out.blocks_changed);
  // a detection seen for the first time (a record perception has just confirmed) is still at once, as before
  mmc::WorkerPolicy fresh{mmd::WorkerConfig{}};
  EXPECT_EQ(step(fresh, 5.0, {worker("stood/7", 3.0, 0.0, 0.0, 0.0, true)}, kRoute).blocks.size(), 1u);
}
