// Perception plan Task 6 step 3, Task 6b steps 6 and 6b: the stop check's sweep against the realistic plant's real
// hold. The check assumes that a refused command is followed by a hold, sent in the same cycle, that brings every axis
// to rest within the transport delay (StopCheckConfig::hold_delay_s; perception checkpoint 2) plus braking at the
// configured decelerations. Here the plant drives, the session's hold is triggered (a
// canceled goal: the same controlled hold a refused command gets), and what the plant travels until it is at rest is
// compared with the check's own sweep of that hold (mmm::hold_path, with the session's own configuration:
// Session::stop_check_config, B5's tracking map included, and the velocities the plant executes, as Task 7 will pass
// them). Every case compares the base and the arm, in the frame of the base at the hold. The base by body points (below).
// Each joint at its extremes over the hold (a joint the reference moves: its way ahead against the reference at the
// hold, since the measured joint lags the reference and catches up, and any way back from where it stood; a joint at
// rest: any motion of its own), times its lever: the most a panel corner moves per radian of it. The base's travel
// beyond the sweeps plus the joints' must stay within kExcessM.
//
// The base is compared by body points (the stop-check-2b and -2c reviews' I-1): the plant stops its turn much sooner
// than the check's yaw braking for the distance it drives, and brakes its speed harder, so its stop runs straighter
// than the swept turn. The check sweeps the full turn and the turn stopped at once, and near an obstacle three stops
// between (the turn's motion scaled to 1/4, 1/2, 3/4; StopCheckConfig::between_sweeps); a stop between two swept ones
// is not covered by construction. So the plant is compared with those five: the corners of the robot's collision
// boxes (the arm at its pose at the hold), in plan view, at each of the plant's samples, against the same points along
// any of the five (each sweep's samples interpolated tenfold): a point's distance to the nearest is its travel beyond
// the sweeps (against the two alone it was up to 8 mm). The joints are compared one by one, at their extremes over the
// hold.
//
// The cases' seeds and moments come from the given ensembles' logs (perception/base_given, the 220 lattice runs) through
// tools/plant/stack_extremes.py (its docstring has the commands), and from live runs of those seeds. They need the
// closed loop as it is: a change to F2, B5 or the routing, or another host, can move them, and a case then fails with
// "the plant never reached the state to brake from" until it is measured again that way.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "mobile_manipulator_campaign/session.hpp"
#include "mobile_manipulator_geometry/footprint_projection.hpp"
#include "mobile_manipulator_geometry/robot_model.hpp"
#include "mobile_manipulator_medium/bench_setup.hpp"
#include "mobile_manipulator_mpc/model.hpp"
#include "mobile_manipulator_mpc/stop_check.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmm = mobile_manipulator_mpc;
namespace mmp = mobile_manipulator_plant;

namespace
{
using Vec6 = Eigen::Matrix<double, 6, 1>;
// The plant's travel beyond the check's sweep, at the robot's farthest point: half the check's 1 cm margin
// (StopCheckConfig::margin_m). The other half is also the sweep's sampling allowance: the check judges distances at its
// samples, up to max_sample_travel_m (2 cm) of a point's travel apart, and two points passing each other between
// samples come closer than at either (the stop-check-2 review's M-7).
constexpr double kExcessM = 0.005;
constexpr double kRestRadS = 1e-3;  // a joint whose reference is slower than this is at rest (the review's M-2)

struct Extent
{
  double lo = 0.0, hi = 0.0;
  void take(double value)
  {
    lo = std::min(lo, value);
    hi = std::max(hi, value);
  }
};
// A base pose in the base's frame at the hold
struct Pose
{
  double along = 0.0, lateral = 0.0, yaw = 0.0;
};
using Path = std::vector<Pose>;
// A hold's travel from the state at the hold: the base's poses (and their extents, for the report), each joint against
// the arm's reference then (`ahead`) and against its own position then (`own`)
struct Travel
{
  Path poses;
  Extent along, lateral, yaw;
  std::array<Extent, 6> ahead, own;
  void take(const mmp::PlantState & from, double x, double y, double yaw_now, const Vec6 & q, const Vec6 & q_from)
  {
    const double c = std::cos(from.base.yaw), sn = std::sin(from.base.yaw), dx = x - from.base.x, dy = y - from.base.y;
    const Pose pose{c * dx + sn * dy, -sn * dx + c * dy, std::remainder(yaw_now - from.base.yaw, 2.0 * M_PI)};
    poses.push_back(pose);
    along.take(pose.along);
    lateral.take(pose.lateral);
    yaw.take(pose.yaw);
    for (int j = 0; j < 6; ++j) {
      ahead[j].take(q(j) - from.q_ref(j));
      own[j].take(q(j) - q_from(j));
    }
  }
};
// `path` with `n` poses interpolated between each two
Path densified(const Path & path, int n = 10)
{
  Path out;
  for (std::size_t i = 0; i + 1 < path.size(); ++i)
    for (int k = 0; k < n; ++k) {
      const double f = static_cast<double>(k) / n;
      out.push_back({path[i].along + f * (path[i + 1].along - path[i].along),
                     path[i].lateral + f * (path[i + 1].lateral - path[i].lateral),
                     path[i].yaw + f * (path[i + 1].yaw - path[i].yaw)});
    }
  if (!path.empty()) out.push_back(path.back());
  return out;
}
// The robot's body points at `x`'s arm pose, in plan view in the base's frame: the corners of every collision box (a
// cylinder's bounding box), the payload's included, reduced to their convex hull
std::vector<Eigen::Vector2d> body_points(const mmm::State & x)
{
  namespace geo = mobile_manipulator_geometry;
  static const std::vector<geo::Primitive> primitives = geo::load_primitives(
    mobile_manipulator_medium::read_text_file(mobile_manipulator_medium::package_share("mobile_manipulator_description") +
                                              "/urdf/mobile_manipulator.urdf"),
    geo::payload_from_json(nlohmann::ordered_json::parse(mobile_manipulator_medium::read_text_file(
      mobile_manipulator_medium::package_share("mobile_manipulator_control") + "/config/qualified_payload.json"))));
  mmm::State at_origin = x;
  at_origin(0) = at_origin(1) = at_origin(2) = 0.0;
  std::vector<Eigen::Vector2d> points;
  for (const auto & primitive : primitives) {
    const Eigen::Vector3d half = primitive.shape == geo::Shape::Box ?
      primitive.dims : Eigen::Vector3d(primitive.dims.x(), primitive.dims.x(), primitive.dims.y());
    const Eigen::Isometry3d pose = mmm::link_pose(mmm::link_index(primitive.link), at_origin) * primitive.pose;
    for (int corner = 0; corner < 8; ++corner)
      points.push_back((pose * Eigen::Vector3d((corner & 1 ? 1.0 : -1.0) * half.x(), (corner & 2 ? 1.0 : -1.0) * half.y(),
                                               (corner & 4 ? 1.0 : -1.0) * half.z())).head<2>());
  }
  // convex hull (monotone chain)
  std::sort(points.begin(), points.end(), [](const Eigen::Vector2d & a, const Eigen::Vector2d & b) {
    return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
  });
  const auto cross = [](const Eigen::Vector2d & o, const Eigen::Vector2d & a, const Eigen::Vector2d & b) {
    return (a - o).x() * (b - o).y() - (a - o).y() * (b - o).x();
  };
  std::vector<Eigen::Vector2d> hull(2 * points.size());
  std::size_t k = 0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    while (k >= 2 && cross(hull[k - 2], hull[k - 1], points[i]) <= 0.0) --k;
    hull[k++] = points[i];
  }
  for (std::size_t i = points.size() - 1, t = k + 1; i > 0; --i) {
    while (k >= t && cross(hull[k - 2], hull[k - 1], points[i - 1]) <= 0.0) --k;
    hull[k++] = points[i - 1];
  }
  hull.resize(k > 1 ? k - 1 : k);
  return hull;
}
// A body point `p` (base frame) at `pose`, in the frame of the base at the hold
Eigen::Vector2d at(const Pose & pose, const Eigen::Vector2d & p)
{
  const double c = std::cos(pose.yaw), sn = std::sin(pose.yaw);
  return {pose.along + c * p.x() - sn * p.y(), pose.lateral + sn * p.x() + c * p.y()};
}
// How far the plant's body points lie from the sweeps': the largest, over the plant's poses and the body points, of the
// distance from the point to the same point at the nearest pose of any of the sweeps
double base_beyond(const std::vector<Path> & sweeps, const Path & plant, const std::vector<Eigen::Vector2d> & points)
{
  double worst = 0.0;
  for (const Pose & pose : plant)
    for (const auto & p : points) {
      const Eigen::Vector2d made = at(pose, p);
      double nearest = std::numeric_limits<double>::infinity();
      for (const Path & sweep : sweeps)
        for (const Pose & f : sweep) nearest = std::min(nearest, (made - at(f, p)).norm());
      worst = std::max(worst, nearest);
    }
  return worst;
}
// Each joint's lever at `x`: the most a corner of the panel, the arm's farthest part, moves per radian of that joint
// (point_jacobian at the panel's eight corners), in place of lever_m for every joint (the turn cases' arm deflection
// came to the tolerance under lever_m)
Vec6 joint_levers(const mmm::State & x)
{
  static const Eigen::Vector3d half = 0.5 * mobile_manipulator_geometry::payload_from_json(nlohmann::ordered_json::parse(
    mobile_manipulator_medium::read_text_file(mobile_manipulator_medium::package_share("mobile_manipulator_control") +
                                              "/config/qualified_payload.json"))).size;
  const int panel = mmm::link_index("panel");
  Vec6 lever = Vec6::Zero();
  for (int corner = 0; corner < 8; ++corner) {
    const Eigen::Vector3d p((corner & 1 ? 1.0 : -1.0) * half.x(), (corner & 2 ? 1.0 : -1.0) * half.y(),
                            (corner & 4 ? 1.0 : -1.0) * half.z());
    const auto J = mmm::point_jacobian(panel, x, p).J;
    for (int j = 0; j < 6; ++j) lever(j) = std::max(lever(j), J.col(3 + j).norm());
  }
  return lever;
}
// The plant's travel beyond the check's: the base's (base_beyond, at the body points) and each joint's lever times its
// own (a moving joint: ahead of the sweep along the reference's direction, and
// back from where it stood; a joint at rest: any motion). The arm's part and its largest joint beside it.
struct Excess
{
  double total_m = 0.0, base_m = 0.0, arm_m = 0.0, joint_rad = 0.0, joint_lever_m = 0.0;
  int joint = -1;
};
Excess excess_of(const std::vector<Path> & sweeps, const Travel & check, const Travel & plant, const Vec6 & reference_v,
                 const std::vector<Eigen::Vector2d> & points, const Vec6 & levers)
{
  Excess e;
  double arm = 0.0;
  for (int j = 0; j < 6; ++j) {
    double beyond_j;
    if (std::abs(reference_v(j)) < kRestRadS) {
      beyond_j = std::max(plant.own[j].hi, -plant.own[j].lo);
    } else if (reference_v(j) > 0.0) {
      beyond_j = std::max(0.0, plant.ahead[j].hi - check.ahead[j].hi) + std::max(0.0, -plant.own[j].lo);
    } else {
      beyond_j = std::max(0.0, check.ahead[j].lo - plant.ahead[j].lo) + std::max(0.0, plant.own[j].hi);
    }
    arm += levers(j) * beyond_j;
    if (beyond_j > e.joint_rad) {
      e.joint_rad = beyond_j;
      e.joint = j;
      e.joint_lever_m = levers(j);
    }
  }
  e.arm_m = arm;
  e.base_m = base_beyond(sweeps, plant.poses, points);
  e.total_m = e.base_m + e.arm_m;
  return e;
}
struct Qualified
{
  std::string what;
  double t = 0.0;                          // the hold's time
  double v = 0.0, omega = 0.0, arm = 0.0;  // at the hold: the executed base, the arm reference's fastest joint
  Travel check, plant;
  Excess excess;
};
// Advances until `ready` holds (at most `limit_s`), takes the check's sweep of the hold from there, cancels the goal,
// then follows the plant until it is at rest (half a second without motion) and compares the two.
template <class Ready>
Qualified qualify(mmc::Session & s, double limit_s, Ready ready, const std::string & what)
{
  Qualified out;
  out.what = what;
  while (s.time() < limit_s && !ready(s.plant().plant().true_state())) s.advance();
  const mmp::PlantState before = s.plant().plant().true_state();
  EXPECT_TRUE(ready(before)) << what << ": the plant never reached the state to brake from (measure the case again)";
  // the velocities the robot has, as the plant executes them (the base's measured, the arm reference's: B5's executed
  // arm part), and B5's state (its arm part is the reference)
  const mmm::Control executed = s.plant().executed();
  const Vec6 reference_v = executed.tail<6>();
  out.t = s.time();
  out.v = executed(0);
  out.omega = executed(1);
  out.arm = reference_v.cwiseAbs().maxCoeff();
  mmm::State x;
  x << before.base.x, before.base.y, before.base.yaw, before.q_ref;
  const mmm::StopCheckConfig config = s.stop_check_config();
  for (const mmm::State & at : mmm::hold_path(config, x, executed))
    out.check.take(before, at(0), at(1), at(2), at.tail<6>(), before.q_ref);
  // the check's sweeps of the hold near an obstacle: the turn, the turn stopped at once, and between_sweeps between, the
  // turn's motion scaled evenly (the base's poses; the stop-check-2d review's M-4: from the check's own configuration)
  std::vector<Path> sweeps;
  for (int k = 0; k <= config.between_sweeps + 1; ++k) {
    mmm::Control hold = executed;
    hold(1) *= static_cast<double>(k) / (config.between_sweeps + 1);
    Travel member;
    for (const mmm::State & state : mmm::hold_path(config, x, hold))
      member.take(before, state(0), state(1), state(2), state.tail<6>(), before.q_ref);
    sweeps.push_back(densified(member.poses));
  }
  EXPECT_EQ(s.cancel_goal().action, mmc::GoalAction::Applied) << what;
  out.plant.take(before, before.base.x, before.base.y, before.base.yaw, before.q, before.q);
  int still = 0;
  for (int k = 0; k < 500 && still < 25; ++k) {
    s.advance();
    const auto & p = s.plant().plant().true_state();
    out.plant.take(before, p.base.x, p.base.y, p.base.yaw, p.q, before.q);
    still = std::abs(p.v) < 1e-3 && std::abs(p.omega) < 1e-3 && p.qd.cwiseAbs().maxCoeff() < 1e-3 ? still + 1 : 0;
  }
  EXPECT_EQ(still, 25) << what << ": the plant did not come to rest within 10 s";
  out.excess = excess_of(sweeps, out.check, out.plant, reference_v, body_points(x), joint_levers(x));
  EXPECT_LE(out.excess.total_m, kExcessM) << what << " from v " << out.v << ", yaw rate " << out.omega << ", arm " << out.arm;
  EXPECT_EQ(s.plant().plant().substep_contacts(), 0) << what;
  return out;
}
// One line per case and the worst of a test (the review's M-5: the hold's time, the arm's part and its joint)
void report(const char * test, const std::vector<Qualified> & cases)
{
  double worst = -1.0;
  for (const auto & c : cases) {
    std::printf("  %s, held at %.2f s: v %.3f yaw %.3f arm %.2f | along [%.4f, %.4f]/[%.4f, %.4f] lateral [%.4f, %.4f]/"
                "[%.4f, %.4f] yaw [%.4f, %.4f]/[%.4f, %.4f] | excess %.4f m: the base's %.4f, the arm's %.4f (joint %d, %.4f rad at %.2f m)\n",
                c.what.c_str(), c.t, c.v, c.omega, c.arm, c.plant.along.lo, c.plant.along.hi, c.check.along.lo,
                c.check.along.hi, c.plant.lateral.lo, c.plant.lateral.hi, c.check.lateral.lo, c.check.lateral.hi,
                c.plant.yaw.lo, c.plant.yaw.hi, c.check.yaw.lo, c.check.yaw.hi, c.excess.total_m, c.excess.base_m, c.excess.arm_m,
                c.excess.joint, c.excess.joint_rad, c.excess.joint_lever_m);
    worst = std::max(worst, c.excess.total_m);
  }
  std::printf("%s: %zu cases, the plant's travel beyond the check's sweep at most %.4f m (tolerance %.3f)\n", test,
              cases.size(), worst, kExcessM);
}

mmc::SessionConfig realistic()
{
  mmc::SessionConfig c;
  c.mode = mmp::PlantMode::Realistic;
  c.generated_routes = true;
  c.auto_goal = false;
  return c;
}
// A cell run as the given ensembles run it (plant_campaign --routes lattice): its own destination, submitted at reset.
mmc::SessionConfig realistic_cell()
{
  mmc::SessionConfig c = realistic();
  c.auto_goal = true;
  return c;
}
mmc::GoalSubmission goal(const mmc::Session & s, double ahead_m, double lateral_m, double yaw_offset)
{
  const auto & x = s.start_state();
  const double c = std::cos(x(2)), sn = std::sin(x(2));
  return {s.goal_manager().epoch(), "test", 1,
          {x(0) + ahead_m * c - lateral_m * sn, x(1) + ahead_m * sn + lateral_m * c, std::remainder(x(2) + yaw_offset, 2.0 * M_PI)}, 120.0};
}
}  // namespace

TEST(StopCheckQualification, TheCheckIsConfiguredAsTheSessionsB5)
{
  // run-evidence review I-1: the qualification loaded the installed B5 configuration (the identity map) while the plant
  // sessions give B5 the MuJoCo tracking model. The bounds are now the session's own. Mutant: the installed
  // configuration's identity map (turn_delta_zero 0)
  mmc::Session s(realistic());
  EXPECT_THROW(s.stop_check_config(), std::logic_error);
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  const auto c = s.stop_check_config();
  EXPECT_NEAR(c.tracking.turn_delta_zero, -0.974567, 1e-9);  // tracking_model_mujoco.yaml
  EXPECT_NEAR(c.tracking.turn_scale, 0.0225, 1e-12);
  EXPECT_GT(c.delay_s, 0.02);  // B5's period and the command's transport delay
  EXPECT_NEAR(c.hold_delay_s, c.delay_s - 0.02, 1e-12);  // the hold's: the transport delay alone (checkpoint 2)
  EXPECT_GT(c.base_decel, 0.0);
  EXPECT_GT(c.yaw_decel, 0.0);
  std::printf("the session's stop check: delay %.3f s (the hold's %.3f s), decelerations %.2f m/s^2 and %.2f rad/s^2\n",
              c.delay_s, c.hold_delay_s, c.base_decel, c.yaw_decel);
}

TEST(StopCheckQualification, BaseBraking)
{
  // straight across the open yard: the hold from each speed the plant reaches, ten seeds each
  std::vector<Qualified> cases;
  for (const double speed : {0.15, 0.25, 0.0}) {  // 0: the fastest the run reaches (from its own cruise)
    for (uint64_t seed = 1; seed <= 10; ++seed) {
      mmc::Session s(realistic());
      s.reset("v2_open_yard_nav", "", std::nullopt, seed);
      ASSERT_EQ(s.submit_goal(goal(s, 8.0, 0.0, 0.0)).action, mmc::GoalAction::Accepted);
      // at 0: the hold from the cruise, the first moment the speed stops rising (three samples within 1 mm/s)
      double last = 0.0;
      int steady = 0;
      cases.push_back(qualify(s, 40.0, [&](const mmp::PlantState & x) {
        if (speed > 0.0) return x.v >= speed;
        steady = x.v > 0.1 && std::abs(x.v - last) < 1e-3 ? steady + 1 : 0;
        last = x.v;
        return steady >= 3;
      }, "seed " + std::to_string(seed) + " at " + (speed > 0.0 ? std::to_string(speed) : std::string("cruise"))));
    }
  }
  report("base braking", cases);
}

TEST(StopCheckQualification, TurnBraking)
{
  // a goal behind the robot: the route starts with a turn in place
  std::vector<Qualified> cases;
  for (uint64_t seed = 1; seed <= 10; ++seed) {
    for (const double rate : {0.2, 0.4}) {
      mmc::Session s(realistic());
      s.reset("v2_open_yard_nav", "", std::nullopt, seed);
      ASSERT_EQ(s.submit_goal(goal(s, -3.0, 0.0, M_PI)).action, mmc::GoalAction::Accepted);
      cases.push_back(qualify(s, 30.0, [&](const mmp::PlantState & x) { return std::abs(x.omega) >= rate; },
                              "seed " + std::to_string(seed) + " at " + std::to_string(rate) + " rad/s"));
    }
  }
  report("turn braking", cases);
}

TEST(StopCheckQualification, ArmBraking)
{
  // the right-swing gate: the arm swings the panel to the side while the base drives; the hold from the moment a
  // joint's reference first moves faster than 0.1 rad/s
  std::vector<Qualified> cases;
  for (uint64_t seed = 1; seed <= 10; ++seed) {
    mmc::Session s(realistic());
    s.reset("v2_gate_right_swing_nav", "", std::nullopt, seed);
    ASSERT_EQ(s.submit_goal(goal(s, 8.0, 0.0, 0.0)).action, mmc::GoalAction::Accepted);
    cases.push_back(qualify(s, 40.0, [&](const mmp::PlantState &) {
      return s.plant().executed().tail<6>().cwiseAbs().maxCoeff() >= 0.1;
    }, "seed " + std::to_string(seed)));
  }
  report("arm braking", cases);
}

TEST(StopCheckQualification, ArmBrakingFromTheFastestSwings)
{
  // Task 6b step 6: the joint speeds the shipped stack produces. In the given ensembles every joint's reference
  // reaches its 0.6 rad/s limit at some time. Door then beam (the panel on edge through the gate, then lowered under
  // the beam) swings the arm at 0.3 rad/s in every seed within 26 s, at 0.5 rad/s in seeds 4, 6, 8, 14 and 19 within
  // 27 s, and at the 0.6 rad/s limit in seed 14 (27.3 s). The hold from the first moment a joint's reference is that
  // fast.
  struct Case
  {
    uint64_t seed;
    double speed;
  };
  std::vector<Case> chosen;
  for (uint64_t seed = 1; seed <= 10; ++seed) chosen.push_back({seed, 0.3});
  for (const uint64_t seed : {4, 6, 8, 14, 19}) chosen.push_back({seed, 0.5});
  chosen.push_back({14, 0.595});  // the limit: 0.6 rad/s
  std::vector<Qualified> cases;
  for (const auto & c : chosen) {
    mmc::Session s(realistic_cell());
    s.reset("v2_door_then_beam_nav", "", std::nullopt, c.seed);
    cases.push_back(qualify(s, 40.0, [&](const mmp::PlantState &) {
      return s.plant().executed().tail<6>().cwiseAbs().maxCoeff() >= c.speed;
    }, "seed " + std::to_string(c.seed) + " at " + std::to_string(c.speed) + " rad/s"));
  }
  report("arm braking from the fastest swings", cases);
}

TEST(StopCheckQualification, CombinedBrakingWhileTheArmPushesTheBase)
{
  // Task 6b steps 6 and 6b: the base driving and turning while the arm swings fast enough to push the wheeled base past
  // its command. B5 never commands more than the envelope's 0.3 m/s, yet the plant measures up to 0.46 m/s. The
  // check sweeps from the measured speed where it exceeds the command. Door then beam: seeds 1, 6, 7 and 17 at the
  // first moment a joint is at 0.4 rad/s or more and the base above 0.30 m/s; and the strongest moments of the given
  // lattice runs (run-evidence review I-2), each in a time window: seed 5 at 46.32 s (0.459 m/s, yaw -0.235 rad/s, arm
  // 0.42: the fastest base), seed 6 at 41.80 s (0.381 m/s, yaw 0.190, arm 0.50), seed 14 at 31.86 s (0.314 m/s, a
  // joint at its 0.6 rad/s limit). A joint at 0.55 rad/s or more while turning at 0.15 rad/s or more happened in the
  // lattice runs only with the base nearly at rest (3 runs, at most 0.061 m/s), and the worker cell's seed 15 at
  // 74.62 s was the one a cancel can hold (the two r4 runs follow goal scripts). Since perception Task 8 (D1-D3: the
  // movers' times in F2) that moment is gone: no given worker run (g_workers_d) has the combination, and the given
  // lattice runs keep it only in the two r4 runs (stack_extremes.py, perception Task 10's full suites). That
  // combination is not qualified now, as the review's other moment, e3_gap_straight_4 seed 14 at 97.1 s (0.399 m/s, yaw
  // 0.207, a joint at 0.6), on a recorded route, which a cancel cannot hold (the stop-check-2 review's M-4).
  struct Case
  {
    const char * cell;
    uint64_t seed;
    double from_s, to_s, speed, arm, yaw;
  };
  const char * door = "v2_door_then_beam_nav";
  const std::vector<Case> chosen{{door, 1, 0.0, 50.0, 0.30, 0.4, 0.0},          {door, 6, 0.0, 50.0, 0.30, 0.4, 0.0},
                                 {door, 7, 0.0, 50.0, 0.30, 0.4, 0.0},          {door, 17, 0.0, 50.0, 0.30, 0.4, 0.0},
                                 {door, 5, 46.0, 46.6, 0.45, 0.0, 0.0},         {door, 6, 41.5, 42.0, 0.37, 0.45, 0.0},
                                 {door, 14, 31.5, 32.0, 0.30, 0.595, 0.0}};
  std::vector<Qualified> cases;
  for (const auto & c : chosen) {
    mmc::Session s(realistic_cell());
    s.reset(c.cell, "", std::nullopt, c.seed);
    cases.push_back(qualify(s, c.to_s, [&](const mmp::PlantState & x) {
      return s.time() >= c.from_s && x.v > c.speed && std::abs(x.omega) >= c.yaw &&
             s.plant().executed().tail<6>().cwiseAbs().maxCoeff() >= c.arm;
    }, std::string(c.cell) + " seed " + std::to_string(c.seed)));
  }
  report("combined braking", cases);
}

TEST(StopCheckQualification, TheComparisonCountsTravelBeyondTheSweep)
{
  // the stop-check-2 review's M-1, the -2b and -2c reviews' I-1 and the -2b review's M-2: the comparison on made-up
  // travels. The two sweeps: one turning left to 20 mrad over 0.10 m, one straight to 0.10 m; one body point 1.6 m
  // ahead of the base; joint 0 moving ahead by up to 30 mrad, joint 2 back by up to 20 mrad (a negative reference); a
  // joint lever of 1.6 m
  const auto path = [](double yaw_end) {
    Path p;
    for (int i = 0; i <= 100; ++i) p.push_back({0.001 * i, 0.0, yaw_end * i / 100.0});
    return p;
  };
  const std::vector<Path> sweeps{path(0.020), path(0.0)};
  const std::vector<Eigen::Vector2d> points{{1.6, 0.0}};
  Travel check;
  check.ahead[0] = {0.0, 0.030};
  check.ahead[2] = {-0.020, 0.0};
  Vec6 reference_v = Vec6::Zero();
  reference_v(0) = 0.3;
  reference_v(2) = -0.2;
  const auto total = [&](const Travel & plant) {
    return excess_of(sweeps, check, plant, reference_v, points, Vec6::Constant(1.6)).total_m;
  };
  const auto at = [](std::initializer_list<Pose> poses) {  // a plant's travel of these base poses
    Travel t;
    t.poses = poses;
    return t;
  };
  // on the turning path, then on the straight one, the joint lagging its reference: nothing beyond
  Travel inside = at({{0.05, 0.0, 0.010}, {0.08, 0.0, 0.0}});
  inside.ahead[0] = {-0.005, 0.030};
  EXPECT_DOUBLE_EQ(total(inside), 0.0);
  // the base, at the body point. Mutants: the across, the yaw, the along left out; the straight sweep left out (the
  // -2b review's I-1: a stop straighter than the swept turn)
  EXPECT_NEAR(total(at({{0.05, -0.006, 0.0}})), 0.006, 1e-9);    // 6 mm across, where neither sweep goes
  EXPECT_NEAR(total(at({{0.10, 0.0, 0.0232}})), 0.00512, 1e-5);  // 3.2 mrad more than the turn: 5.12 mm
  EXPECT_NEAR(total(at({{0.05, 0.0, -0.005}})), 0.008, 1e-5);    // a right turn neither sweep makes
  EXPECT_NEAR(total(at({{0.102, 0.0, 0.0}})), 0.002, 1e-9);      // 2 mm further along
  EXPECT_DOUBLE_EQ(total(at({{0.10, 0.0, 0.0}})), 0.0);          // straight on: the straight sweep
  // a stop between the two (half the turn over the whole distance): the body point 15.3 mm from either. Mutant: the
  // stops between the sweeps credited (the -2c review's I-1)
  EXPECT_NEAR(total(at({{0.10, 0.0, 0.010}})), 0.0153, 1e-4);
  // the joints. A joint at rest moving 4 mrad: 6.4 mm, also below 1 mrad/s. Mutant: rest only at exactly 0
  Travel moved = inside;
  moved.own[1] = {-0.004, 0.0};
  EXPECT_NEAR(total(moved), 0.0064, 1e-12);
  reference_v(1) = 1e-4;
  EXPECT_NEAR(total(moved), 0.0064, 1e-12);
  reference_v(1) = 0.0;
  // a moving joint 4 mrad ahead of the sweep, or back from where it stood. Mutants: the ahead term, the back term left out
  Travel ahead = inside;
  ahead.ahead[0] = {0.0, 0.034};
  EXPECT_NEAR(total(ahead), 0.0064, 1e-12);
  Travel back = inside;
  back.own[0] = {-0.004, 0.0};
  EXPECT_NEAR(total(back), 0.0064, 1e-12);
  // the same for a negative reference. Mutant: the two sides swapped
  Travel negative = inside;
  negative.ahead[2] = {-0.024, 0.0};
  EXPECT_NEAR(total(negative), 0.0064, 1e-12);
  Travel negative_back = inside;
  negative_back.own[2] = {0.0, 0.004};
  EXPECT_NEAR(total(negative_back), 0.0064, 1e-12);
}
