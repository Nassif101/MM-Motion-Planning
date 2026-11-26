// The passage room (Phase 5B Task 3, slice 2's geometry check): the best clearance a qualified pose keeps through a
// passage, with the planner's own collision model.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "mobile_manipulator_medium/passage_room.hpp"
#include "medium_support.hpp"

namespace
{
using namespace medium_test;

// Two braces raised above the base (as E3's gap cells: 0.4 m deep along x, 1.0 m wide, from 0.75 m up), the gap
// `width` wide around y = `centre` at x = 0.
std::vector<mmm::ObstacleBox> gap(double width, double centre = 0.0)
{
  const double half = 0.5 * width + 0.5;
  return world_of({{"brace_left", Eigen::Vector3d(0.0, centre + half, 0.75 + 0.725), Eigen::Vector3d(0.4, 1.0, 1.45), 0.0},
                   {"brace_right", Eigen::Vector3d(0.0, centre - half, 0.75 + 0.725), Eigen::Vector3d(0.4, 1.0, 1.45), 0.0}})
    .at(0.0, 0.0);
}

const mmm::Route & route()
{
  static const mmm::Route r({Eigen::Vector2d(-2.0, 0.0), Eigen::Vector2d(2.0, 0.0)});
  return r;
}

mmd::PassageRoom room(const std::vector<mmm::ObstacleBox> & obstacles, const mmd::PassageSearch & search = {})
{
  static const mmm::CollisionModel model(primitives(), mmm::CollisionConfig{});
  return mmd::passage_room(model, obstacles, route(), 1.7, 2.3, pose("vertical_carry"), search);
}
}  // namespace

TEST(PassageRoom, AWorldWithoutObstaclesLeavesUnlimitedRoom)
{
  EXPECT_TRUE(std::isinf(room({}).room_m));
}

TEST(PassageRoom, AWiderGapGivesHalfTheWideningMore)
{
  // the narrowest point's clearance grows by half of a widening (the pose centred in the gap)
  const double narrow = room(gap(0.60)).room_m, wide = room(gap(0.70)).room_m;
  EXPECT_NEAR(wide - narrow, 0.05, 0.01) << narrow << " " << wide;
}

TEST(PassageRoom, ACentredGapLeavesHalfItsExcess)
{
  // Task 3 review M6: vertical_carry is 0.305 m wide at brace height (by hand from the URDF): a 0.60 m gap leaves
  // about 0.1475 m a side, bound by the arm against a brace (upper_arm_link, the base shifted sideways to centre it)
  const auto r = room(gap(0.60));
  EXPECT_NEAR(r.room_m, 0.1475, 0.003);
  EXPECT_TRUE(r.obstacle == "brace_left" || r.obstacle == "brace_right") << r.obstacle;
  EXPECT_FALSE(r.link.empty());
}

TEST(PassageRoom, TheSidewaysRefinementFindsRoomTheCoarseGridMisses)
{
  // Task 3 review M3: the 5 mm sideways grid under-reports the 0.60 m gap; the 1 mm refinement around its best offset
  // recovers it (0.1450 coarse against 0.1463 refined when written)
  mmd::PassageSearch coarse;
  coarse.refine_step_m = coarse.lateral_step_m;
  const double c = room(gap(0.60), coarse).room_m;
  const double r = room(gap(0.60)).room_m;
  EXPECT_GT(r, c + 0.0005) << "coarse " << c << " refined " << r;
}

TEST(PassageRoom, AnOffCentreGapIsFound)
{
  // the search over sideways offsets finds a gap 0.1 m off the route as if it were on it
  EXPECT_NEAR(room(gap(0.60, 0.10)).room_m, room(gap(0.60)).room_m, 0.01);
}
