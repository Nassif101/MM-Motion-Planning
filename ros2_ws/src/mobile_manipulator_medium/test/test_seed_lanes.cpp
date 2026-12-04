// The campaigns' lane budget for F2's seeds side by side (review plan item 2; design
// docs/superpowers/specs/2026-12-04-parallel-seed-bank-design.md, "The clock and its stand-in").
#include <gtest/gtest.h>

#include <algorithm>
#include <stdexcept>

#include "mobile_manipulator_medium/seed_lanes.hpp"

using mobile_manipulator_medium::SeedLanes;

TEST(SeedLanes, OneWorkerIsTodaysSharedBudget)
{
  SeedLanes l(1, 30);
  l.begin_round();
  EXPECT_EQ(l.left(0), 30);
  l.spend(0, 15);
  EXPECT_EQ(l.left(0), 15);
  l.begin_round();
  EXPECT_EQ(l.left(0), 15);
  l.spend(0, 15);
  EXPECT_EQ(l.left(0), 0);
}

TEST(SeedLanes, ARoundStartsEveryLaneAtTheLongestLane)
{
  SeedLanes l(4, 30);
  l.begin_round();
  l.spend(l.lane(0), 15);
  l.spend(l.lane(1), 12);
  l.begin_round();
  for (int k = 0; k < 4; ++k) EXPECT_EQ(l.left(k), 15) << "lane " << k;
  EXPECT_EQ(l.elapsed(), 15);
}

TEST(SeedLanes, AFullMultiStartPutsTwoSeedsInALane)
{
  SeedLanes l(4, 30);
  l.begin_round();
  for (int i = 0; i < 4; ++i) l.spend(l.lane(i), 15);
  EXPECT_EQ(l.lane(4), 0);
  EXPECT_EQ(l.left(l.lane(4)), 15);
}

TEST(SeedLanes, TwoWorkersCutTheEscalationsSecondSeedInALane)
{
  SeedLanes l(2, 30);
  l.begin_round();
  l.spend(0, 15);
  l.spend(1, 15);
  l.begin_round();
  l.spend(l.lane(0), 15);
  EXPECT_EQ(l.left(l.lane(2)), 0);
}

TEST(SeedLanes, LeftNeverGoesBelowZero)
{
  SeedLanes l(1, 30);
  l.begin_round();
  l.spend(0, 40);
  EXPECT_EQ(l.left(0), 0);
}

TEST(SeedLanes, ElapsedIsTheLongestLaneNotTheFirst)
{
  // Task 1 review M1: lane 0 shorter than lane 1
  SeedLanes l(4, 30);
  l.begin_round();
  l.spend(0, 12);
  l.spend(1, 15);
  EXPECT_EQ(l.elapsed(), 15);
  l.begin_round();
  EXPECT_EQ(l.left(0), 15);
}

TEST(SeedLanes, AWaitingShareSpendsPartOfItsLane)
{
  // Task 1 review M2: the waiting incumbent takes min(left, waiting_iterations) and may use less; its lane goes on from
  // what it spent
  SeedLanes l(4, 30);
  l.begin_round();
  const int share = std::min(l.left(0), 5);
  l.spend(0, share - 2);  // 3 of its 5 spent
  EXPECT_EQ(l.left(0), 27);
  l.spend(l.lane(1), 15);
  l.begin_round();
  EXPECT_EQ(l.left(0), 15);
}

TEST(SeedLanes, TracesEachLanesIterationsInTheRound)
{
  // Task 1 review I1: the round trace Task 3 publishes (PlanOutput::round_lanes)
  SeedLanes l(3, 30);
  l.begin_round();
  l.spend(0, 15);
  l.spend(2, 7);
  EXPECT_EQ(l.spent(0), 15);
  EXPECT_EQ(l.spent(1), 0);
  EXPECT_EQ(l.spent(2), 7);
  l.begin_round();
  l.spend(1, 4);
  EXPECT_EQ(l.spent(0), 0);
  EXPECT_EQ(l.spent(1), 4);
}

TEST(SeedLanes, NoBudgetLeavesEveryLaneUnbounded)
{
  // Task 1 review I1: budget 0 is no budget (the time cap only); the lanes still trace
  SeedLanes l(2, 0);
  l.begin_round();
  l.spend(0, 90);
  EXPECT_GE(l.left(0), 1000000);
  EXPECT_EQ(l.spent(0), 90);
  EXPECT_FALSE(l.bounded());
  EXPECT_TRUE(SeedLanes(2, 30).bounded());
}

TEST(SeedLanes, RefusesNoWorkerANegativeBudgetOrANegativeSpend)
{
  EXPECT_THROW(SeedLanes(0, 30), std::invalid_argument);
  EXPECT_THROW(SeedLanes(4, -1), std::invalid_argument);
  SeedLanes l(2, 30);
  l.begin_round();
  EXPECT_THROW(l.spend(0, -1), std::invalid_argument);  // Task 1 review M6
}
