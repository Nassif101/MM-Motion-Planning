// The whole-body stop check (perception plan Task 6).
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>

#include "mobile_manipulator_mpc/controller.hpp"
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
  // nothing in the world: the closest things are the floor under the panel or the robot's own links, well clear
  EXPECT_TRUE(result.obstacle == "floor" || result.obstacle == "self") << result.obstacle;
  EXPECT_GT(result.min_distance_m, 0.05);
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
  // the panel's rise while the shoulder lift stops from 0.5 rad/s (B5's hold: over 0.5 s, 0.125 rad) comes on top of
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
  instant.arm_hold_min_s = 0.0;
  const double rise_delay = 0.5 - StopCheck(model(), instant).check(kStart, turn, Control::Zero(), beam_at(0.5), 0.0).min_distance_m;
  const double rise_full = 0.5 - StopCheck(model(), bounds()).check(kStart, turn, Control::Zero(), beam_at(0.5), 0.0).min_distance_m;
  EXPECT_GT(rise_delay, 0.005);
  EXPECT_GT(rise_full, 2.0 * rise_delay);  // 0.15 rad against 0.025 rad
  // a beam between the two: free for the arm that stops at once, not for the real one
  const World between = beam_at((rise_delay + rise_full) / 2.0 + 0.01);
  EXPECT_TRUE(StopCheck(model(), instant).check(kStart, turn, Control::Zero(), between, 0.0).ok);
  EXPECT_FALSE(StopCheck(model(), bounds()).check(kStart, turn, Control::Zero(), between, 0.0).ok);
}

TEST(StopCheck, TheArmStopsAsTheHoldDoes)
{
  // Task 6 qualification: B5's hold (safe_arm_hold) stops all joints together along a parabola over
  // T = max(kArmHoldMinS = 0.5 s, the largest |v_j| / qdd_max_j): a joint at 0.1 rad/s travels 0.025 rad, not the
  // 0.0025 rad of braking at its own limit. The check's arm sweep is that stop (measured on the plant: 0.027-0.033 rad
  // from 0.10-0.12 rad/s, the delay included).
  const StopCheck check(model(), bounds());  // arm_decel 2 rad/s^2, arm_hold_min_s 0.5
  EXPECT_DOUBLE_EQ(StopCheckConfig{}.arm_hold_min_s, kArmHoldMinS);
  Control slow = Control::Zero();
  slow(3) = 0.1;
  EXPECT_NEAR(check.check(kStart, slow, Control::Zero(), World{}, 0.0).stop_time_s, 0.05 + 0.5, 0.021);
  Control fast = Control::Zero();
  fast(3) = 0.1;
  fast(5) = -1.5;  // 1.5 / 2 = 0.75 s: longer than the minimum, for every joint
  EXPECT_NEAR(check.check(kStart, fast, Control::Zero(), World{}, 0.0).stop_time_s, 0.05 + 0.75, 0.021);
  // the travel: the panel's rise under a far beam from the slow turn alone is that of 0.005 + 0.025 rad
  const World high = world_of({mmn::Box{"probe", Vector3d(0.0, 0.0, 6.0), Vector3d(8.0, 8.0, 2.0), 0.0}});
  const double top_z = 5.0 - model().nearest(kStart, high.at(0.0, 0.0))->distance;
  const World beam = world_of({mmn::Box{"beam", Vector3d(0.0, 0.0, top_z + 0.5 + 0.1), Vector3d(8.0, 8.0, 0.2), 0.0}});
  const double rise = 0.5 - check.check(kStart, slow, Control::Zero(), beam, 0.0).min_distance_m;
  State turned = kStart;
  turned(4) += 0.030;  // the shoulder lift 0.030 rad on
  const double expected = 0.5 - model().nearest(turned, beam.at(0.0, 0.0))->distance;
  EXPECT_NEAR(rise, expected, 0.002);
  EXPECT_GT(rise, 0.005);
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
  // Task 6a review I1: the delay is the CONTROL period (0.02 s; MpcConfig::dt is B5's 0.1 s stage) plus the command
  // delay of the active plant profile
  const StopCheckConfig bounds = stop_check_config(config(), limits(), 0.02, 0.03);
  EXPECT_NEAR(bounds.delay_s, 0.05, 1e-12);
  EXPECT_DOUBLE_EQ(bounds.base_decel, limits().decel);
  EXPECT_DOUBLE_EQ(bounds.yaw_decel, limits().yaw_decel);
  EXPECT_EQ((bounds.arm_decel - limits().qdd_max).norm(), 0.0);
  EXPECT_EQ(bounds.tracking.map_parameters(), config().tracking.map_parameters());  // review I3: B5's own base model
  EXPECT_THROW(stop_check_config(config(), limits(), 0.0, 0.03), std::invalid_argument);
  EXPECT_THROW(StopCheck(model(), StopCheckConfig{0.05, 0.0}), std::invalid_argument);  // no deceleration
}

// --- Task 6a review ---

TEST(StopCheck, EachObstacleIsJudgedOnItsOwnDistance)
{
  // review C1: something already inside the margin (a worker's track brushing the base) must not let a command
  // drive another part into another obstacle "because the closest distance did not get worse"
  const StopCheck check(model(), bounds());
  const Vector3d size(0.5, 0.5, 1.8);
  // behind the robot, 5 mm from its rear: inside the 0.01 m margin, and the robot drives away from it
  World rear_only;
  const World probe = world_of({mmn::Box{"probe", Vector3d(-10.5, 0.0, 1.25), Vector3d(1.0, 6.0, 2.5), 0.0}});
  const double rear = 10.0 - model().nearest(kStart, probe.at(0.0, 0.0))->distance;
  const Vector3d behind(-rear - 0.005 - 0.25, 0.0, 0.9);
  rear_only.update_track("track/behind", behind, 0.0, size, Vector3d::Zero(), 0.0);
  EXPECT_TRUE(check.check(kStart, drive(0.5), Control::Zero(), rear_only, 0.0).ok);  // a retreat from it
  // the same, with a wall inside the stopping distance ahead
  World both = wall_ahead(travel(0.5) - 0.05);
  both.update_track("track/behind", behind, 0.0, size, Vector3d::Zero(), 0.0);
  const auto result = check.check(kStart, drive(0.5), Control::Zero(), both, 0.0);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.obstacle, "wall");
  EXPECT_EQ(result.reason, "would_collide");
}

TEST(StopCheck, SlidingAlongAnObstacleInsideTheMarginIsRefused)
{
  // review I6: inside the margin only standing still or a motion that ends farther away passes
  const StopCheck check(model(), bounds());
  // a wall along the robot's left side, 5 mm from it: driving forward keeps the distance and is refused
  const World probe = world_of({mmn::Box{"probe", Vector3d(0.0, 10.5, 1.25), Vector3d(12.0, 1.0, 2.5), 0.0}});
  const double left = 10.0 - model().nearest(kStart, probe.at(0.0, 0.0))->distance;
  const World beside = world_of({mmn::Box{"side", Vector3d(0.0, left + 0.005 + 0.5, 1.25), Vector3d(12.0, 1.0, 2.5), 0.0}});
  EXPECT_FALSE(check.check(kStart, drive(0.3), Control::Zero(), beside, 0.0).ok);
  EXPECT_TRUE(check.check(kStart, Control::Zero(), Control::Zero(), beside, 0.0).ok);  // standing still
  // 5 cm away (outside the margin) the same drive passes
  const World clear = world_of({mmn::Box{"side", Vector3d(0.0, left + 0.05 + 0.5, 1.25), Vector3d(12.0, 1.0, 2.5), 0.0}});
  EXPECT_TRUE(check.check(kStart, drive(0.3), Control::Zero(), clear, 0.0).ok);
}

TEST(StopCheck, FailsClosedOnValuesThatAreNotNumbers)
{
  // review I8
  const StopCheck check(model(), bounds());
  Control bad = drive(0.2);
  bad(4) = std::numeric_limits<double>::quiet_NaN();
  for (const auto & result : {check.check(kStart, bad, Control::Zero(), World{}, 0.0),
                              check.check(kStart, drive(0.2), bad, World{}, 0.0)}) {
    EXPECT_FALSE(result.ok);
    EXPECT_EQ(result.reason, "invalid");
  }
  State lost = kStart;
  lost(1) = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(check.check(lost, drive(0.2), Control::Zero(), World{}, 0.0).ok);
}

TEST(StopCheck, OppositeSignsSweepTheMotionTheRobotHas)
{
  // review M1: commanded to back up while still rolling forward at 0.5 m/s into a wall inside the stopping distance:
  // the forward motion is what must stop
  const StopCheck check(model(), bounds());
  const auto result = check.check(kStart, drive(-0.5), drive(0.5), wall_ahead(travel(0.5) - 0.05), 0.0);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.obstacle, "wall");
}

TEST(StopCheck, ACommandOpposingTheMotionIsSweptToo)
{
  // Task 6b (the perception review's Critical): creeping forward at 0.02 m/s, commanded back at 0.3 m/s towards a wall
  // behind the robot inside the reverse stopping distance. Sweeping only the motion the robot has (forward) passes it;
  // the command must be swept too. Mutant caught: the opposing axis takes the executed velocity alone.
  const StopCheck check(model(), bounds());
  const World probe = world_of({mmn::Box{"probe", Vector3d(-10.5, 0.0, 1.25), Vector3d(1.0, 6.0, 2.5), 0.0}});
  const double rear = 10.0 - model().nearest(kStart, probe.at(0.0, 0.0))->distance;  // the robot's rearmost reach
  const World behind = world_of({mmn::Box{"wall", Vector3d(-(rear + travel(0.3) - 0.04) - 0.5, 0.0, 1.25),
                                          Vector3d(1.0, 6.0, 2.5), 0.0}});
  const auto result = check.check(kStart, drive(-0.3), drive(0.02), behind, 0.0);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.obstacle, "wall");
  EXPECT_EQ(result.reason, "would_collide");  // refusing it is enough: the forward creep stops clear
  // with the wall out of reach the same command passes, and so does the creep alone
  const World far = world_of({mmn::Box{"wall", Vector3d(-(rear + travel(0.3) + 0.05) - 0.5, 0.0, 1.25),
                                       Vector3d(1.0, 6.0, 2.5), 0.0}});
  EXPECT_TRUE(check.check(kStart, drive(-0.3), drive(0.02), far, 0.0).ok);
  EXPECT_TRUE(check.check(kStart, drive(0.02), drive(0.02), behind, 0.0).ok);
}

TEST(StopCheck, TheYawBrakesAtItsOwnLimit)
{
  // a turn in place at 1 rad/s stops in the delay plus 1 / yaw_decel
  const StopCheck check(model(), bounds());  // yaw_decel 1.0, base_decel 0.5
  Control turn = Control::Zero();
  turn(1) = 1.0;
  EXPECT_NEAR(check.check(kStart, turn, Control::Zero(), World{}, 0.0).stop_time_s, 0.05 + 1.0, 0.021);
  // and its sweep carries the panel's corner round: a post the standing robot clears by 0.05 m is reached
  const World probe = world_of({mmn::Box{"probe", Vector3d(0.0, 10.5, 1.25), Vector3d(12.0, 1.0, 2.5), 0.0}});
  const double left = 10.0 - model().nearest(kStart, probe.at(0.0, 0.0))->distance;
  const World post = world_of({mmn::Box{"post", Vector3d(front() - 0.1, left + 0.05 + 0.1, 1.25), Vector3d(0.2, 0.2, 2.5), 0.0}});
  EXPECT_TRUE(check.check(kStart, Control::Zero(), Control::Zero(), post, 0.0).ok);
  const auto turning = check.check(kStart, turn, Control::Zero(), post, 0.0);
  Control other = turn;
  other(1) = -1.0;
  const auto away = check.check(kStart, other, Control::Zero(), post, 0.0);
  EXPECT_NE(turning.ok, away.ok);  // one way swings the corner into the post, the other away from it
  EXPECT_EQ((turning.ok ? away : turning).obstacle, "post");
}

TEST(StopCheck, ThePrefilterReachesAsFarAsTheSweepTravels)
{
  // an obstacle beyond the reach from where the robot stands, inside it from where it would stop
  StopCheckConfig c = bounds();
  c.reach_m = front() + 0.05;
  const StopCheck check(model(), c);
  const auto result = check.check(kStart, drive(0.5), Control::Zero(), wall_ahead(travel(0.5) - 0.05), 0.0);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.obstacle, "wall");
}

TEST(StopCheck, TheSweepIsSampledFinelyWhateverTheStep)
{
  // review I4: no more than max_sample_travel_m between samples; a coarse step_s must not step over a thin obstacle.
  // A rod 2 cm thick across the path at the panel's height, 0.10 m ahead: the sweep goes 0.275 m, through it and past.
  StopCheckConfig coarse = bounds();
  coarse.step_s = 0.5;
  const World rod = world_of({mmn::Box{"rod", Vector3d(front() + 0.10 + 0.01, 0.0, 1.25), Vector3d(0.02, 6.0, 2.5), 0.0}});
  for (const StopCheckConfig & c : {bounds(), coarse, StopCheckConfig{}}) {
    const auto result = StopCheck(model(), c).check(kStart, drive(0.5), Control::Zero(), rod, 0.0);
    EXPECT_FALSE(result.ok) << c.step_s;
    EXPECT_LT(result.min_distance_m, 0.0) << c.step_s;  // a sample inside it, not one before and one after
  }
}

TEST(StopCheck, TheFloorAndTheRobotItselfAreObstaclesToo)
{
  // review I5: the arm's braking sweep can put the panel into the floor or into the robot's own base
  const StopCheck check(model(), bounds());
  // lower the panel towards the ground until the collision model's floor distance is 0.02 m
  State low = kStart;
  double step = 0.4;
  for (int i = 0; i < 60; ++i) {  // bisect the shoulder lift for a 0.02 m floor distance
    State trial = low;
    trial(4) += step;
    if (model().floor_distance(trial) > 0.02) low = trial;
    else step /= 2.0;
  }
  ASSERT_LT(model().floor_distance(low), 0.03);
  ASSERT_GT(model().floor_distance(low), 0.0);
  Control down = Control::Zero();
  down(3) = 0.5;  // the direction the bisection lowered it in
  const auto result = check.check(low, down, Control::Zero(), World{}, 0.0);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.obstacle, "floor");
  Control up = Control::Zero();
  up(3) = -0.5;
  EXPECT_TRUE(check.check(low, up, Control::Zero(), World{}, 0.0).ok);
}

TEST(StopCheck, NearestEachGivesEveryObstaclesOwnDistance)
{
  const auto obstacles = wall_ahead(0.30).at(0.0, 0.0);
  std::vector<ObstacleBox> two = obstacles;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Vector3d(front() + 1.0 + 0.5, 0.0, 1.25);
  two.push_back({"far", pose, Vector3d(1.0, 6.0, 2.5)});
  const auto each = model().nearest_each(kStart, two);
  ASSERT_EQ(each.size(), 2u);
  EXPECT_EQ(each[0].obstacle, "wall");
  EXPECT_NEAR(each[0].distance, 0.30, 1e-6);
  EXPECT_EQ(each[1].obstacle, "far");
  EXPECT_NEAR(each[1].distance, 1.0, 1e-6);
  EXPECT_NEAR(model().nearest(kStart, two)->distance, 0.30, 1e-6);  // the smallest of them is nearest()'s
  EXPECT_TRUE(model().nearest_each(kStart, {}).empty());
}

// A diagnostic, not a gate (run with --gtest_also_run_disabled_tests; review I7): the check's wall time per call in the
// V2 site at R4's door (604 known boxes), driving and turning with the arm moving, against the 20 ms control period.
TEST(StopCheck, DISABLED_TimePerCall)
{
  World world;
  world.set_static(mmn::known_boxes(share("mobile_manipulator_navigation") + "/maps/construction_site_v2.boxes.yaml", nullptr));
  const StopCheck check(model(), stop_check_config(config(), limits(), 0.02, 0.03));
  const State at_door = state(7.8, 13.0, M_PI / 2.0, joints("vertical_carry"));
  Control u = Control::Zero();
  u << 0.4, 0.5, 0.2, 0.2, -0.2, 0.0, 0.1, 0.0;
  std::vector<double> ms;
  StopCheckResult last;
  for (int k = 0; k < 200; ++k) {
    const auto t0 = std::chrono::steady_clock::now();
    last = check.check(at_door, u, u, world, 0.0);
    ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
  }
  std::sort(ms.begin(), ms.end());
  std::printf("stop check at R4's door: ok %d reason '%s' obstacle '%s' min %.3f m, sweep %.2f s; ms p50 %.3f p99 %.3f max %.3f\n",
              last.ok, last.reason.c_str(), last.obstacle.c_str(), last.min_distance_m, last.stop_time_s, ms[100], ms[198], ms[199]);
}
