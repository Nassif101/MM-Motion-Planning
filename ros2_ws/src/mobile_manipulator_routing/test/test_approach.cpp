#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "mobile_manipulator_routing/approach.hpp"

namespace mr = mobile_manipulator_routing;

namespace
{
constexpr double kHalfPi = mr::kPi / 2.0;
// R4's door: the axis x = 7.825, the jambs' faces at y = 13.60 and 13.90, 1.05 m wide.
const mr::GivenPassage kR4{{7.825, 13.60}, {7.825, 13.90}, 1.05};

// The 16 headings of the shipped lattice.
std::vector<double> headings()
{
  nlohmann::json data;
  std::ifstream(std::string(ROUTING_SOURCE_DIR) + "/data/diff_5cm.json") >> data;
  return data.at("lattice_metadata").at("heading_angles").get<std::vector<double>>();
}

std::vector<mr::Pose2> line(const std::vector<mr::Point2> & points)
{
  std::vector<mr::Pose2> out;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto & a = points[i + 1 < points.size() ? i : i - 1];
    const auto & b = points[i + 1 < points.size() ? i + 1 : i];
    out.push_back({points[i].x, points[i].y, std::atan2(b.y - a.y, b.x - a.x)});
  }
  return out;
}

mr::Passage northwards() { return mr::crossed_passages(line({{7.825, 13.0}, {7.825, 15.0}}), {kR4}).at(0); }

void expect_pose(const mr::Pose2 & got, double x, double y, double yaw)
{
  EXPECT_NEAR(got.x, x, 1e-9);
  EXPECT_NEAR(got.y, y, 1e-9);
  EXPECT_NEAR(got.yaw, yaw, 1e-9);
}
}  // namespace

TEST(Approach, PosesForR4)
{
  // The route crosses the gate crooked: the passage's axis is the given one, not the route's.
  const auto found = mr::crossed_passages(line({{6.5, 12.6}, {7.6, 13.4}, {7.9, 14.1}, {7.825, 15.2}}), {kR4});
  ASSERT_EQ(found.size(), 1u);
  EXPECT_NEAR(found[0].entry.x, 7.825, 1e-9);
  EXPECT_NEAR(found[0].entry.y, 13.60, 1e-9);
  EXPECT_NEAR(found[0].far.x, 7.825, 1e-9);
  EXPECT_NEAR(found[0].far.y, 13.90, 1e-9);
  EXPECT_NEAR(found[0].yaw, kHalfPi, 1e-9);
  EXPECT_NEAR(found[0].width_m, 1.05, 1e-12);
  expect_pose(mr::approach_pose(found[0], 0.65, headings()), 7.825, 12.95, kHalfPi);
  expect_pose(mr::exit_pose(found[0], 0.5, headings()), 7.825, 14.40, kHalfPi);
}

TEST(Approach, CrossingAgainstTheAxisSwapsEntryAndFarSide)
{
  const auto found = mr::crossed_passages(line({{7.8, 15.2}, {7.85, 13.0}}), {kR4});
  ASSERT_EQ(found.size(), 1u);
  EXPECT_NEAR(found[0].entry.y, 13.90, 1e-9);
  EXPECT_NEAR(found[0].far.y, 13.60, 1e-9);
  EXPECT_NEAR(found[0].yaw, -kHalfPi, 1e-9);
  expect_pose(mr::approach_pose(found[0], 0.65, headings()), 7.825, 14.55, -kHalfPi);
  expect_pose(mr::exit_pose(found[0], 0.5, headings()), 7.825, 13.10, -kHalfPi);
}

TEST(Approach, ARouteBesideTheGateCrossesNothing)
{
  EXPECT_TRUE(mr::crossed_passages(line({{8.425, 13.0}, {8.425, 15.0}}), {kR4}).empty());   // 0.6 m east of the axis
  EXPECT_TRUE(mr::crossed_passages(line({{7.825, 12.0}, {7.825, 13.65}}), {kR4}).empty());  // ends 0.1 m before the gate
  EXPECT_TRUE(mr::crossed_passages(line({{7.825, 12.0}, {7.825, 15.0}}), {}).empty());
  EXPECT_TRUE(mr::crossed_passages({}, {kR4}).empty());
  EXPECT_TRUE(mr::crossed_passages({{7.825, 13.75, kHalfPi}}, {kR4}).empty());
}

TEST(Approach, APointOnTheGateIsCrossedOnceOrNotAtAll)
{
  EXPECT_EQ(mr::crossed_passages(line({{7.825, 13.0}, {7.825, 13.75}, {7.825, 14.5}}), {kR4}).size(), 1u);
  EXPECT_EQ(mr::crossed_passages(line({{7.825, 14.5}, {7.825, 13.75}, {7.825, 13.0}}), {kR4}).size(), 1u);
  EXPECT_TRUE(mr::crossed_passages(line({{7.825, 13.0}, {7.825, 13.75}, {7.7, 13.0}}), {kR4}).empty());  // turns back
  EXPECT_TRUE(mr::crossed_passages(line({{7.825, 13.0}, {7.825, 13.75}}), {kR4}).empty());  // ends on it
  EXPECT_TRUE(mr::crossed_passages(line({{7.825, 14.5}, {7.825, 13.75}}), {kR4}).empty());
}

TEST(Approach, CrossingsAreInRouteOrderAndRepeat)
{
  const mr::GivenPassage second{{9.0, 14.9}, {9.2, 14.9}, 1.0};  // an eastward passage
  const auto found =
    mr::crossed_passages(line({{7.825, 13.0}, {7.825, 14.9}, {10.0, 14.9}, {10.0, 14.8}, {7.825, 14.8}, {7.825, 13.0}}),
                         {second, kR4});
  ASSERT_EQ(found.size(), 4u);
  EXPECT_NEAR(found[0].yaw, kHalfPi, 1e-9);
  EXPECT_NEAR(found[1].yaw, 0.0, 1e-9);
  EXPECT_NEAR(std::abs(found[2].yaw), mr::kPi, 1e-9);
  EXPECT_NEAR(found[3].yaw, -kHalfPi, 1e-9);
}

TEST(Approach, HeadingsSnapToTheLattice)
{
  EXPECT_NEAR(mr::nearest_heading(0.30, headings()), 0.4636476090008061, 1e-12);
  EXPECT_NEAR(mr::nearest_heading(0.20, headings()), 0.0, 1e-12);
  EXPECT_NEAR(mr::nearest_heading(-kHalfPi, headings()), -kHalfPi, 1e-9);
  EXPECT_NEAR(mr::nearest_heading(2.0 * mr::kPi - 0.01, headings()), 0.0, 1e-12);  // across the wrap
  EXPECT_THROW(mr::nearest_heading(0.0, {}), std::invalid_argument);
  // a slanted axis: the positions stay on it, the headings are the lattice's nearest
  const double c = std::cos(0.25), s = std::sin(0.25);
  const auto found = mr::crossed_passages(line({{-1.0 * c, -1.0 * s}, {1.0 * c, 1.0 * s}}),
                                          {{{0.0, 0.0}, {0.3 * c, 0.3 * s}, 1.0}});
  ASSERT_EQ(found.size(), 1u);
  EXPECT_NEAR(found[0].yaw, 0.25, 1e-9);
  expect_pose(mr::approach_pose(found[0], 0.65, headings()), -0.65 * c, -0.65 * s, 0.4636476090008061);
  expect_pose(mr::exit_pose(found[0], 0.5, headings()), 0.8 * c, 0.8 * s, 0.4636476090008061);
}

TEST(Approach, TurnsInPlace)
{
  const std::vector<mr::Pose2> straight{{0.0, 0.0, 0.0}, {0.05, 0.0, 0.0}, {0.1, 0.0, 0.0}, {0.15, 0.0, 0.0}};
  EXPECT_FALSE(mr::turns_in_place(straight, false, false));
  EXPECT_FALSE(mr::turns_in_place({}, false, false));
  auto middle = straight;
  middle.insert(middle.begin() + 2, {0.05, 0.0, 0.2});
  EXPECT_TRUE(mr::turns_in_place(middle, true, true));
  // at the start: two consecutive turning poses at the first position
  const std::vector<mr::Pose2> at_start{{0.0, 0.0, -0.4}, {0.0, 0.0, -0.2}, {0.0, 0.0, 0.0}, {0.05, 0.0, 0.0}};
  EXPECT_TRUE(mr::turns_in_place(at_start, false, true));
  EXPECT_FALSE(mr::turns_in_place(at_start, true, false));
  const std::vector<mr::Pose2> at_end{{0.0, 0.0, 0.0}, {0.05, 0.0, 0.0}, {0.05, 0.0, 0.2}, {0.05, 0.0, 0.4}};
  EXPECT_TRUE(mr::turns_in_place(at_end, true, false));
  EXPECT_FALSE(mr::turns_in_place(at_end, false, true));
  // a position the route comes back to is not its start
  const std::vector<mr::Pose2> back{{0.0, 0.0, 0.0}, {0.05, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.3}, {0.05, 0.0, 0.3}};
  EXPECT_TRUE(mr::turns_in_place(back, true, true));
  // a repeated pose, and one whose yaw differs by a whole turn, turn nothing
  EXPECT_FALSE(mr::turns_in_place({{0.0, 0.0, 0.0}, {0.05, 0.0, 0.0}, {0.05, 0.0, 0.0}, {0.05, 0.0, 2.0 * mr::kPi}, {0.1, 0.0, 0.0}},
                                  false, false));
}

TEST(Approach, EndsAtAndStraightBetween)
{
  const mr::Pose2 from{7.825, 12.95, kHalfPi}, to{7.825, 14.40, kHalfPi};
  const auto straight = line({{7.825, 12.95}, {7.825, 13.45}, {7.825, 13.95}, {7.825, 14.40}});
  EXPECT_TRUE(mr::ends_at(straight, to));
  EXPECT_TRUE(mr::straight_between(straight, from, to));
  EXPECT_FALSE(mr::ends_at(straight, {7.845, 14.40, kHalfPi}));       // 2 cm beside
  EXPECT_FALSE(mr::ends_at(straight, {7.825, 14.40, kHalfPi + 0.01}));
  EXPECT_TRUE(mr::ends_at(straight, {7.825, 14.40, kHalfPi - 2.0 * mr::kPi}));
  EXPECT_FALSE(mr::ends_at({}, to));
  // one point 6 cm off the line, over chords that stay within 0.09 rad
  EXPECT_FALSE(mr::straight_between(line({{7.825, 12.95}, {7.885, 13.68}, {7.825, 14.40}}), from, to));
  EXPECT_TRUE(mr::straight_between(line({{7.825, 12.95}, {7.865, 13.68}, {7.825, 14.40}}), from, to));
  // one chord 0.1 rad off, within 5 cm of the line
  EXPECT_FALSE(mr::straight_between(line({{7.825, 12.95}, {7.825, 13.45}, {7.845, 13.65}, {7.845, 14.40}}), from, to));
  // backwards along the line, and nothing to check
  EXPECT_FALSE(mr::straight_between(line({{7.825, 14.40}, {7.825, 12.95}}), from, to));
  EXPECT_FALSE(mr::straight_between({}, from, to));
}

TEST(Approach, OnAxisAndLength)
{
  const auto p = northwards();
  EXPECT_TRUE(mr::on_axis({7.825, 13.2, kHalfPi}, p));
  EXPECT_TRUE(mr::on_axis({7.865, 12.0, kHalfPi + 0.08}, p));
  EXPECT_FALSE(mr::on_axis({7.885, 13.2, kHalfPi}, p));
  EXPECT_FALSE(mr::on_axis({7.825, 13.2, kHalfPi - 0.1}, p));
  EXPECT_FALSE(mr::on_axis({7.825, 13.2, -kHalfPi}, p));
  EXPECT_NEAR(mr::length_m(line({{0.0, 0.0}, {3.0, 4.0}, {3.0, 5.0}})), 6.0, 1e-12);
  EXPECT_EQ(mr::length_m({}), 0.0);
}

TEST(Approach, ValidateRejects)
{
  const auto with = [](auto change) {
    mr::ApproachSettings s;
    s.given_passages = {kR4};
    change(s);
    return s;
  };
  EXPECT_NO_THROW(mr::validate(with([](auto &) {})));
  EXPECT_NO_THROW(mr::validate(with([](auto & s) { s.run_in_steps_m.clear(); })));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const std::vector<mr::ApproachSettings> bad{
    with([](auto & s) { s.run_in_m = -1.0; }),
    with([](auto & s) { s.run_in_m = 0.0; }),
    with([nan](auto & s) { s.run_in_m = nan; }),
    with([](auto & s) { s.run_out_m = 0.0; }),
    with([](auto & s) { s.narrow_width_m = 0.0; }),
    with([](auto & s) { s.detour_m = -0.1; }),
    with([](auto & s) { s.run_in_steps_m = {0.45, 0.55}; }),
    with([](auto & s) { s.run_in_steps_m = {0.65}; }),
    with([](auto & s) { s.run_in_steps_m = {0.5, 0.5}; }),
    with([](auto & s) { s.run_in_steps_m = {0.5, 0.0}; }),
    with([](auto & s) { s.max_passages = 0; }),
    with([](auto & s) { s.leg_iterations = -1; }),
    with([](auto & s) { s.given_passages[0].b = s.given_passages[0].a; }),
    with([](auto & s) { s.given_passages[0].width_m = 0.0; }),
    with([nan](auto & s) { s.given_passages[0].a.x = nan; }),
  };
  for (std::size_t i = 0; i < bad.size(); ++i) EXPECT_THROW(mr::validate(bad[i]), std::invalid_argument) << i;
}
