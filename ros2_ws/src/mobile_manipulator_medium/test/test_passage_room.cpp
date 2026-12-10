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

// Campaign revision Task 5 (the tilted cells' validity): the arm postures that keep the most room through a passage,
// searched over a set of free joints.
namespace
{
// A level beam across the route at x 0, its underside `underside` above the ground.
std::vector<mmm::ObstacleBox> beam(double underside)
{
  return world_of({{"beam", Eigen::Vector3d(0.0, 0.0, underside + 0.1), Eigen::Vector3d(0.2, 3.0, 0.2), 0.0}}).at(0.0, 0.0);
}

mmd::PostureSearch search_of(std::vector<int> free)
{
  mmd::PostureSearch search;
  search.free = std::move(free);
  search.lower = limits().q_min;
  search.upper = limits().q_max;
  search.samples = 4000;
  return search;
}

const mmm::CollisionModel & model()
{
  static const mmm::CollisionModel m(primitives(), mmm::CollisionConfig{});
  return m;
}
}  // namespace

TEST(BestPostures, WithoutFreeJointsTheStartPoseIsScored)
{
  // carry under a 1.19 m beam (E3's tightest step; the route starts at x -2, so the beam is at s 2): the one posture
  // is carry, its room what passage_room gives with the base on the route
  const auto found = mmd::best_postures(model(), beam(1.19), route(), 1.1, 2.9, pose("carry"), search_of({}));
  ASSERT_EQ(found.size(), 1u);
  EXPECT_EQ(found[0].q, pose("carry"));
  mmd::PassageSearch on_route;
  on_route.ds = 0.1, on_route.lateral_max_m = 0.0, on_route.yaw_max_rad = 0.0;
  EXPECT_NEAR(found[0].room_m, mmd::passage_room(model(), beam(1.19), route(), 1.1, 2.9, pose("carry"), on_route).room_m, 1e-9);
  EXPECT_LT(found[0].room_m, 0.0);
  EXPECT_EQ(found[0].obstacle, "beam");
}

TEST(BestPostures, TheRoomIsTheLeastOverTheWholeSpanNotAtItsMiddle)
{
  // the beam at the span's first point (s 2 of 2.0 to 3.8): carry's panel trails the base and is under the beam with
  // the base at s 2.6; from the span's middle on it is clear. The room is the one under the beam
  const auto found = mmd::best_postures(model(), beam(1.19), route(), 2.0, 3.8, pose("carry"), search_of({}));
  ASSERT_EQ(found.size(), 1u);
  const auto under = mmd::best_postures(model(), beam(1.19), route(), 1.1, 2.9, pose("carry"), search_of({}));
  EXPECT_NEAR(found[0].room_m, under[0].room_m, 1e-9);
  EXPECT_LT(found[0].room_m, 0.0);
  EXPECT_NEAR(found[0].at_s, 2.6, 1e-9);
  EXPECT_NEAR(under[0].at_s, 2.6, 1e-9);
  // from the middle on (s 2.9 to 3.8) the posture is clear of the beam
  EXPECT_GT(mmd::best_postures(model(), beam(1.19), route(), 2.9, 3.8, pose("carry"), search_of({}))[0].room_m, 0.05);
}

TEST(BestPostures, ALowBeamIsPassedByAPostureTheSearchFinds)
{
  // 1.0 m: every qualified pose but level_extension meets the beam; lift, elbow and wrist_2 free, the search finds a
  // posture with more than the collision margin, off the base, the arm and the floor
  const auto found = mmd::best_postures(model(), beam(1.0), route(), 1.1, 2.9, pose("carry"), search_of({1, 2, 4}));
  ASSERT_FALSE(found.empty());
  EXPECT_GT(found[0].room_m, 0.05);
  for (size_t i = 1; i < found.size(); ++i) EXPECT_LE(found[i].room_m, found[i - 1].room_m);  // best first
  const mmm::State x = state(0.0, 0.0, 0.0, found[0].q);
  EXPECT_GE(model().panel_base_distance(x), 0.05);
  EXPECT_GE(model().floor_distance(x), 0.05);
  EXPECT_EQ(found[0].q(0), pose("carry")(0));  // the joints not searched keep the start pose's values
  EXPECT_EQ(found[0].q(3), pose("carry")(3));
  for (int j : {1, 2, 4}) {
    EXPECT_GE(found[0].q(j), limits().q_min(j));
    EXPECT_LE(found[0].q(j), limits().q_max(j));
  }
  // the same search twice gives the same postures (its own random sequence)
  const auto again = mmd::best_postures(model(), beam(1.0), route(), 1.1, 2.9, pose("carry"), search_of({1, 2, 4}));
  ASSERT_EQ(again.size(), found.size());
  EXPECT_EQ(again[0].q, found[0].q);
}

TEST(BestPostures, APostureTheCallerRefusesIsLeftOut)
{
  auto search = search_of({1, 2, 4});
  search.admissible = [](const mmm::State &) {return false;};
  EXPECT_TRUE(mmd::best_postures(model(), beam(1.0), route(), 1.1, 2.9, pose("carry"), search).empty());
  // a bound on the lift is kept: no posture found lowers the arm beyond it
  search.admissible = [](const mmm::State & x) {return x(4) <= 1.0;};
  for (const auto & p : mmd::best_postures(model(), beam(1.0), route(), 1.1, 2.9, pose("carry"), search)) EXPECT_LE(p.q(1), 1.0);
}

TEST(BestPostures, TheBaseMayKeepOneSidewaysOffsetThroughThePassage)
{
  // vertical_carry in a 0.60 m gap 0.15 m off the route: on the route it passes off its centre; with one sideways
  // offset for the whole passage it has the centred gap's room (0.1475 m, ACentredGapLeavesHalfItsExcess)
  auto search = search_of({});
  search.samples = 2000;
  const auto on_route = mmd::best_postures(model(), gap(0.60, 0.15), route(), 1.7, 2.3, pose("vertical_carry"), search);
  ASSERT_EQ(on_route.size(), 1u);
  EXPECT_EQ(on_route[0].lateral_m, 0.0);
  search.lateral_max_m = 0.25;
  const auto offset = mmd::best_postures(model(), gap(0.60, 0.15), route(), 1.7, 2.3, pose("vertical_carry"), search);
  ASSERT_FALSE(offset.empty());
  EXPECT_GT(offset[0].room_m, on_route[0].room_m + 0.03);
  EXPECT_NEAR(offset[0].room_m, 0.1475, 0.01);
  EXPECT_NE(offset[0].lateral_m, 0.0);
  EXPECT_LE(std::abs(offset[0].lateral_m), 0.25);
  EXPECT_EQ(offset[0].q, pose("vertical_carry"));
  // the start posture itself is tried at sideways offsets every 0.05 m, before any random posture or step
  search.samples = 0, search.refine_steps = 0;
  const auto grid = mmd::best_postures(model(), gap(0.60, 0.15), route(), 1.7, 2.3, pose("vertical_carry"), search);
  ASSERT_FALSE(grid.empty());
  EXPECT_GT(grid[0].room_m, on_route[0].room_m + 0.02);
  EXPECT_NE(grid[0].lateral_m, 0.0);
}

TEST(BestPostures, APostureWithThePanelInAnArmLinkIsLeftOut)
{
  // the arm reaching back and down with the panel flat below the wrist: the panel is inside the shoulder and the
  // upper arm (0.057 m and 0.044 m deep in the plant's model). A model without self links scores it; with B5's self
  // links (wholebody_mpc.yaml collision.self_links) the panel must keep self_room_m from them and it is left out
  Joints inside;
  inside << 0.01, -1.63, 0.55, 0.0, -2.09, 0.0;
  EXPECT_EQ(mmd::best_postures(model(), beam(1.0), route(), 1.1, 2.9, inside, search_of({})).size(), 1u);
  mmm::CollisionConfig with_self;
  with_self.self_links = {"forearm_link", "shoulder_pan_link", "upper_arm_link", "wrist_1_link"};
  const mmm::CollisionModel guarded(primitives(), with_self);
  EXPECT_TRUE(mmd::best_postures(guarded, beam(1.0), route(), 1.1, 2.9, inside, search_of({})).empty());
  // carry keeps 0.14 m from every one of them
  EXPECT_EQ(mmd::best_postures(guarded, beam(1.19), route(), 1.1, 2.9, pose("carry"), search_of({})).size(), 1u);
}
