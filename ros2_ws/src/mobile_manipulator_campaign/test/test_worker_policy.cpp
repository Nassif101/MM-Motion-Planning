// Phase 5C Task 3 (design D1): the worker policy's logic, without the plant: who stands still, who is in the way, the
// blocks, the 10 s wait, "blocked", and resuming.
#include <gtest/gtest.h>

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
  EXPECT_TRUE(out.blocks_changed);
  EXPECT_FALSE(policy.may_adopt(40.0, 8.0, 12.5));  // 10 s from the first block would have passed
  EXPECT_FALSE(policy.may_adopt(40.0, 8.0, 20.0));
  EXPECT_TRUE(policy.may_adopt(40.0, 8.0, 20.1));
  for (int k = 102; k <= 300; ++k) EXPECT_FALSE(step(policy, 0.1 * k, {worker("w", 3.0, 0.0)}).blocked_event);  // no_route was the old goal's
  policy.reset();
  EXPECT_TRUE(step(policy, 30.1, {worker("w", 3.0, 0.0)}).still.empty());  // everything forgotten
}
