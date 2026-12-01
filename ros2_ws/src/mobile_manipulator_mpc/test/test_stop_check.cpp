// The whole-body stop check (perception plan Task 6).
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "mobile_manipulator_mpc/stop_check.hpp"
#include "test_support.hpp"

using namespace mpc_test;
namespace mmn = mobile_manipulator_navigation;
using Eigen::Vector3d;

namespace
{
Joints joints(const std::string & name)
{
  Joints q;
  const auto & values = payload().at("poses_rad").at(name);
  for (int i = 0; i < 6; ++i) q(i) = values.at(i).get<double>();
  return q;
}
CollisionModel model() { return CollisionModel(primitives(), CollisionConfig{}); }
StopCheckConfig bounds()
{
  StopCheckConfig c;
  c.delay_s = 0.05;
  c.base_decel = 0.5;
  c.yaw_decel = 1.0;
  c.arm_decel.setConstant(2.0);
  c.margin_m = 0.01;
  c.step_s = 0.02;
  return c;
}
const State kStart = state(0.0, 0.0, 0.0, joints("carry"));

// The robot's foremost reach along +x at kStart: where a wall's near face would touch it.
double front()
{
  static const double reach = [] {
    const World far = world_of({mmn::Box{"probe", Vector3d(10.5, 0.0, 1.25), Vector3d(1.0, 6.0, 2.5), 0.0}});
    return 10.0 - model().nearest(kStart, far.at(0.0, 0.0))->distance;
  }();
  return reach;
}
// A wall across the robot's path with its near face `gap` ahead of the robot's front.
World wall_ahead(double gap)
{
  return world_of({mmn::Box{"wall", Vector3d(front() + gap + 0.5, 0.0, 1.25), Vector3d(1.0, 6.0, 2.5), 0.0}});
}
Control drive(double v)
{
  Control u = Control::Zero();
  u(0) = v;
  return u;
}
// The distance the base travels from speed v under `bounds()`: the delay at v, then braking.
double travel(double v) { return v * 0.05 + v * v / (2.0 * 0.5); }
}  // namespace

TEST(StopCheck, FreeSweepPasses)
{
  const StopCheck check(model(), bounds());
  const auto result = check.check(kStart, drive(0.5), Control::Zero(), World{}, 0.0);
  EXPECT_TRUE(result.ok);
  EXPECT_FALSE(result.incident);
  EXPECT_TRUE(result.reason.empty());
  EXPECT_TRUE(std::isinf(result.min_distance_m));
  EXPECT_NEAR(result.stop_time_s, 0.05 + 0.5 / 0.5, 0.021);  // the delay, then 0.5 m/s at 0.5 m/s^2
}

TEST(StopCheck, AWallBeyondTheStoppingDistancePasses)
{
  const StopCheck check(model(), bounds());
  const auto result = check.check(kStart, drive(0.5), Control::Zero(), wall_ahead(travel(0.5) + 0.05), 0.0);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_NEAR(result.min_distance_m, 0.05, 0.012);  // what is left when it has stopped (the step's travel at most)
  EXPECT_EQ(result.obstacle, "wall");
}

TEST(StopCheck, BrakingIntoABoxFails)
{
  const StopCheck check(model(), bounds());
  const auto result = check.check(kStart, drive(0.5), Control::Zero(), wall_ahead(travel(0.5) - 0.05), 0.0);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.reason, "would_collide");
  EXPECT_FALSE(result.incident);  // the robot is at rest: not sending the command is enough
  EXPECT_EQ(result.obstacle, "wall");
  EXPECT_FALSE(result.link.empty());
  EXPECT_LT(result.min_distance_m, 0.01);
}

TEST(StopCheck, NoStoppingRoomIsAnIncident)
{
  const StopCheck check(model(), bounds());
  // already at 0.5 m/s with the wall inside the stopping distance: even braking now does not keep the margin
  const auto result = check.check(kStart, drive(0.5), drive(0.5), wall_ahead(travel(0.5) - 0.05), 0.0);
  EXPECT_FALSE(result.ok);
  EXPECT_TRUE(result.incident);
  EXPECT_EQ(result.reason, "no_stopping_room");
  // the executed speed counts although the command asks for less
  const auto slower = check.check(kStart, drive(0.1), drive(0.5), wall_ahead(travel(0.5) - 0.05), 0.0);
  EXPECT_FALSE(slower.ok);
  EXPECT_TRUE(slower.incident);
}

TEST(StopCheck, PanelSweepIntoABeamFails)
{
  const StopCheck check(model(), bounds());
  // a beam 0.03 m above the highest point of the robot (the carried panel), the base at rest
  const World high = world_of({mmn::Box{"probe", Vector3d(0.0, 0.0, 6.0), Vector3d(8.0, 8.0, 2.0), 0.0}});
  const auto top = model().nearest(kStart, high.at(0.0, 0.0));
  ASSERT_TRUE(top.has_value());
  const double top_z = 5.0 - top->distance;
  const World beam = world_of({mmn::Box{"beam", Vector3d(0.0, 0.0, top_z + 0.03 + 0.1), Vector3d(8.0, 8.0, 0.2), 0.0}});
  // the shoulder lift turns the rigid panel about the shoulder: one of its edges rises whichever way it turns
  Control turn = Control::Zero();
  turn(3) = 0.5;
  const auto still = check.check(kStart, Control::Zero(), Control::Zero(), beam, 0.0);
  EXPECT_TRUE(still.ok);
  EXPECT_NEAR(still.min_distance_m, 0.03, 1e-6);
  const auto moving = check.check(kStart, turn, Control::Zero(), beam, 0.0);
  EXPECT_FALSE(moving.ok);
  EXPECT_EQ(moving.reason, "would_collide");
  EXPECT_EQ(moving.obstacle, "beam");
  EXPECT_EQ(moving.link, top->link);  // the arm's sweep, not the base's: the base never moved
  // the same turn under a beam half a metre up is free
  const World far = world_of({mmn::Box{"beam", Vector3d(0.0, 0.0, top_z + 0.5 + 0.1), Vector3d(8.0, 8.0, 0.2), 0.0}});
  EXPECT_TRUE(check.check(kStart, turn, Control::Zero(), far, 0.0).ok);
  // an arm already turning that fast has no room left: braking now still reaches the beam
  const auto late = check.check(kStart, Control::Zero(), turn, beam, 0.0);
  EXPECT_FALSE(late.ok);
  EXPECT_TRUE(late.incident);
  EXPECT_EQ(late.reason, "no_stopping_room");
}

TEST(StopCheck, TheArmsBrakingTravelCounts)
{
  // the panel's rise while the shoulder lift brakes from 0.5 rad/s at 2 rad/s^2 (0.25 s, 0.0625 rad) comes on top of
  // its rise during the delay (0.05 s, 0.025 rad)
  const World high = world_of({mmn::Box{"probe", Vector3d(0.0, 0.0, 6.0), Vector3d(8.0, 8.0, 2.0), 0.0}});
  const double top_z = 5.0 - model().nearest(kStart, high.at(0.0, 0.0))->distance;
  const auto beam_at = [&](double above) {
    return world_of({mmn::Box{"beam", Vector3d(0.0, 0.0, top_z + above + 0.1), Vector3d(8.0, 8.0, 0.2), 0.0}});
  };
  Control turn = Control::Zero();
  turn(3) = 0.5;
  StopCheckConfig instant = bounds();
  instant.arm_decel.setConstant(1e6);  // an arm that stops at once: the delay's rise alone
  const double rise_delay = 0.5 - StopCheck(model(), instant).check(kStart, turn, Control::Zero(), beam_at(0.5), 0.0).min_distance_m;
  const double rise_full = 0.5 - StopCheck(model(), bounds()).check(kStart, turn, Control::Zero(), beam_at(0.5), 0.0).min_distance_m;
  EXPECT_GT(rise_delay, 0.005);
  EXPECT_GT(rise_full, 2.0 * rise_delay);  // 0.0875 rad against 0.025 rad
  // a beam between the two: free for the arm that stops at once, not for the real one
  const World between = beam_at((rise_delay + rise_full) / 2.0 + 0.01);
  EXPECT_TRUE(StopCheck(model(), instant).check(kStart, turn, Control::Zero(), between, 0.0).ok);
  EXPECT_FALSE(StopCheck(model(), bounds()).check(kStart, turn, Control::Zero(), between, 0.0).ok);
}

TEST(StopCheck, PresentIntrusionIsAnIncident)
{
  const StopCheck check(model(), bounds());
  const World inside = wall_ahead(-0.02);
  const auto forward = check.check(kStart, drive(0.2), Control::Zero(), inside, 0.0);
  EXPECT_FALSE(forward.ok);
  EXPECT_TRUE(forward.incident);
  EXPECT_EQ(forward.reason, "intrusion");
  // standing still does not make it worse: the command passes, the incident is still recorded
  const auto still = check.check(kStart, Control::Zero(), Control::Zero(), inside, 0.0);
  EXPECT_TRUE(still.ok);
  EXPECT_TRUE(still.incident);
  EXPECT_EQ(still.reason, "intrusion");
}

TEST(StopCheck, ACommandThatRetreatsFromACloseObstaclePasses)
{
  const StopCheck check(model(), bounds());
  const World close = wall_ahead(0.005);  // inside the 0.01 m margin
  EXPECT_FALSE(check.check(kStart, drive(0.2), Control::Zero(), close, 0.0).ok);
  const auto back = check.check(kStart, drive(-0.2), Control::Zero(), close, 0.0);
  EXPECT_TRUE(back.ok) << back.reason;
  EXPECT_FALSE(back.incident);
}

TEST(StopCheck, PredictsTracksOverTheSweep)
{
  const StopCheck check(model(), bounds());
  const Vector3d size(0.5, 0.5, 1.8);
  const double clear = front() + travel(0.5) + 0.25;  // a standing worker's near face here would pass
  {
    World world;
    world.update_track("track/1", Vector3d(clear + 0.25, 0.0, 0.9), 0.0, size, Vector3d::Zero(), 0.0);
    EXPECT_TRUE(check.check(kStart, drive(0.5), Control::Zero(), world, 0.0).ok);
  }
  {
    World world;  // the same worker walking towards the robot at 1 m/s
    world.update_track("track/1", Vector3d(clear + 0.25, 0.0, 0.9), 0.0, size, Vector3d(-1.0, 0.0, 0.0), 0.0);
    const auto result = check.check(kStart, drive(0.5), Control::Zero(), world, 0.0);
    EXPECT_FALSE(result.ok);
    EXPECT_EQ(result.obstacle, "track/1");
  }
  {
    World world;  // a worker inside the stopping distance, walking away faster than the robot follows
    world.update_track("track/1", Vector3d(front() + travel(0.5) - 0.05 + 0.25, 0.0, 0.9), 0.0, size, Vector3d(1.0, 0.0, 0.0), 0.0);
    EXPECT_TRUE(check.check(kStart, drive(0.5), Control::Zero(), world, 0.0).ok);
  }
}

TEST(StopCheck, PerceivedBoxesCount)
{
  const StopCheck check(model(), bounds());
  World world;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Vector3d(front() + travel(0.5) - 0.05 + 0.5, 0.0, 1.25);  // as tall as the wall: the panel leads
  world.set_perceived({ObstacleBox{"perceived/1", pose, Vector3d(1.0, 1.0, 2.5)}});
  const auto result = check.check(kStart, drive(0.5), Control::Zero(), world, 0.0);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.obstacle, "perceived/1");
}

TEST(StopCheck, ConfigFromTheProfile)
{
  MpcConfig c = config();
  c.tracking.base_delay_s = 0.0;
  c.tracking.arm_delay_s = 0.03;
  const StopCheckConfig bounds = stop_check_config(c, limits());
  EXPECT_NEAR(bounds.delay_s, c.dt + 0.03, 1e-12);
  EXPECT_DOUBLE_EQ(bounds.base_decel, limits().decel);
  EXPECT_DOUBLE_EQ(bounds.yaw_decel, limits().yaw_decel);
  EXPECT_EQ((bounds.arm_decel - limits().qdd_max).norm(), 0.0);
  EXPECT_THROW(StopCheck(model(), StopCheckConfig{0.05, 0.0}), std::invalid_argument);  // no deceleration
}
