// The campaigns' lane budget for F2's seeds side by side (review plan item 2; design
// docs/superpowers/specs/2026-12-04-parallel-seed-bank-design.md, "The clock and its stand-in").
#include <gtest/gtest.h>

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

TEST(SeedLanes, RefusesNoWorkerOrNoBudget)
{
  EXPECT_THROW(SeedLanes(0, 30), std::invalid_argument);
  EXPECT_THROW(SeedLanes(4, 0), std::invalid_argument);
}
