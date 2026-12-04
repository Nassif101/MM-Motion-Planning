// Perception plan Task 6 step 3: the stop check's bounds against the realistic plant's real hold. The check assumes
// that a refused command is followed by a hold that brings every axis to rest within the command delay plus braking
// at the configured decelerations (stop_check_config). Here the plant drives, the session's hold is triggered (a
// cancelled goal: the same controlled hold a refused command gets), and the measured stopping distance, yaw and joint
// travel are compared with the check's own sweep. The check must be the longer one (conservative).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "mobile_manipulator_campaign/session.hpp"
#include "mobile_manipulator_mpc/formulation.hpp"
#include "mobile_manipulator_mpc/stop_check.hpp"
#include "mobile_manipulator_plant/robot_profile.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmm = mobile_manipulator_mpc;
namespace mmp = mobile_manipulator_plant;

namespace
{
constexpr double kControlPeriodS = 0.02;
std::string share(const std::string & package) { return ament_index_cpp::get_package_share_directory(package); }
std::string read_file(const std::string & path)
{
  std::ifstream in(path);
  std::stringstream s;
  s << in.rdbuf();
  return s.str();
}
// The stop check's bounds as the session will derive them: the installed B5 configuration, the operating envelope's
// limits, the control period and the plant profile's larger command delay.
const mmm::StopCheckConfig & bounds()
{
  static const mmm::StopCheckConfig instance = [] {
    const auto profile = mmp::load_profile(share("mobile_manipulator_plant") + "/robots/mobile_manipulator/profile.yaml", share);
    const auto limits = mmm::load_limits(share("mobile_manipulator_navigation") + "/config/nav_operating_envelope.yaml",
                                         read_file(share("mobile_manipulator_description") + "/urdf/mobile_manipulator.urdf"));
    const auto config = mmm::load_mpc_config(share("mobile_manipulator_mpc") + "/config/wholebody_mpc.yaml");
    return mmm::stop_check_config(config, limits, kControlPeriodS, std::max(profile.base_command_delay_s, profile.arm_command_delay_s));
  }();
  return instance;
}
// What the check's sweep travels on one axis from speed `speed`: the delay at that speed, then braking at `decel`.
double assumed(double speed, double decel) { return speed * bounds().delay_s + speed * speed / (2.0 * decel); }
// ... and a joint of the arm: the delay, then the hold's stop of all joints together over T (StopCheckConfig).
double assumed_joint(const Eigen::Matrix<double, 6, 1> & v, int j)
{
  double hold = bounds().arm_hold_min_s;
  for (int i = 0; i < 6; ++i) hold = std::max(hold, std::abs(v(i)) / bounds().arm_decel(i));
  return std::abs(v(j)) * (bounds().delay_s + hold / 2.0);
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
// Advances until `ready` holds (at most `limit_s`), cancels the goal, then advances until the plant is at rest.
// Returns the plant's state at the cancel and at rest.
template <class Ready>
std::pair<mmp::PlantState, mmp::PlantState> hold_from(mmc::Session & s, double limit_s, Ready ready)
{
  while (s.time() < limit_s && !ready(s.plant().plant().true_state())) s.advance();
  const mmp::PlantState before = s.plant().plant().true_state();
  EXPECT_TRUE(ready(before)) << "the plant never reached the state to brake from";
  EXPECT_EQ(s.cancel_goal().action, mmc::GoalAction::Applied);
  int still = 0;
  for (int k = 0; k < 500 && still < 25; ++k) {  // at rest: half a second without motion
    s.advance();
    const auto & x = s.plant().plant().true_state();
    still = std::abs(x.v) < 1e-3 && std::abs(x.omega) < 1e-3 && x.qd.cwiseAbs().maxCoeff() < 1e-3 ? still + 1 : 0;
  }
  EXPECT_EQ(still, 25) << "the plant did not come to rest within 10 s";
  return {before, s.plant().plant().true_state()};
}
// Each joint's rest position against its reference at the hold, within the hold's stop from the reference's velocity
// then (assumed_joint) plus 2 mrad: the joint's position tracking at rest (about 3 mm at the panel corner, 1.6 m out).
// Returns the most any joint travelled beyond the check's sweep (negative: every joint stopped inside it); `what` names
// the case in a failure.
double arm_excess(const mmp::PlantState & before, const mmp::PlantState & rest, const Eigen::Matrix<double, 6, 1> & reference_v,
                  const std::string & what)
{
  double worst = -1e9;
  for (int i = 0; i < 6; ++i) {
    const double travelled = std::abs(rest.q(i) - before.q_ref(i));
    const double allowed = assumed_joint(reference_v, i);
    worst = std::max(worst, travelled - allowed);
    EXPECT_LE(travelled, allowed + 2e-3) << what << ": joint " << i << " from " << reference_v(i) << " rad/s";
  }
  return worst;
}
}  // namespace

TEST(StopCheckQualification, BaseBraking)
{
  // straight across the open yard: the hold from each speed the plant reaches, ten seeds each
  double worst_margin = 1e9;
  double cruise = 0.0;
  for (const double speed : {0.15, 0.25, 0.0}) {  // 0: the fastest the run reaches (from its own cruise)
    for (uint64_t seed = 1; seed <= 10; ++seed) {
      mmc::Session s(realistic());
      s.reset("v2_open_yard_nav", "", std::nullopt, seed);
      ASSERT_EQ(s.submit_goal(goal(s, 8.0, 0.0, 0.0)).action, mmc::GoalAction::Accepted);
      // at 0: the hold from the cruise, the first moment the speed stops rising (three samples within 1 mm/s)
      double last = 0.0;
      int steady = 0;
      const auto [before, rest] = hold_from(s, 40.0, [&](const mmp::PlantState & x) {
        if (speed > 0.0) return x.v >= speed;
        steady = x.v > 0.1 && std::abs(x.v - last) < 1e-3 ? steady + 1 : 0;
        last = x.v;
        return steady >= 3;
      });
      cruise = std::max(cruise, before.v);
      const double travelled = std::hypot(rest.base.x - before.base.x, rest.base.y - before.base.y);
      const double allowed = assumed(before.v, bounds().base_decel);
      worst_margin = std::min(worst_margin, allowed - travelled);
      EXPECT_LE(travelled, allowed) << "from " << before.v << " m/s, seed " << seed;
      EXPECT_EQ(s.plant().plant().substep_contacts(), 0);
    }
  }
  std::printf("base braking: the check's sweep is longer than the plant's stop by at least %.3f m (fastest %.2f m/s, decel %.2f m/s^2, delay %.3f s)\n",
              worst_margin, cruise, bounds().base_decel, bounds().delay_s);
}

TEST(StopCheckQualification, TurnBraking)
{
  // a goal behind the robot: the route starts with a turn in place
  double worst_margin = 1e9, fastest = 0.0;
  for (uint64_t seed = 1; seed <= 10; ++seed) {
    for (const double rate : {0.2, 0.4}) {
      mmc::Session s(realistic());
      s.reset("v2_open_yard_nav", "", std::nullopt, seed);
      ASSERT_EQ(s.submit_goal(goal(s, -3.0, 0.0, M_PI)).action, mmc::GoalAction::Accepted);
      const auto [before, rest] = hold_from(s, 30.0, [&](const mmp::PlantState & x) { return std::abs(x.omega) >= rate; });
      const double turned = std::abs(std::remainder(rest.base.yaw - before.base.yaw, 2.0 * M_PI));
      const double allowed = assumed(std::abs(before.omega), bounds().yaw_decel);
      worst_margin = std::min(worst_margin, allowed - turned);
      fastest = std::max(fastest, std::abs(before.omega));
      EXPECT_LE(turned, allowed) << "from " << before.omega << " rad/s, seed " << seed;
    }
  }
  std::printf("turn braking: the check's sweep is longer than the plant's stop by at least %.3f rad (fastest %.2f rad/s, decel %.2f rad/s^2)\n",
              worst_margin, fastest, bounds().yaw_decel);
}

TEST(StopCheckQualification, ArmBraking)
{
  // the right-swing gate: the arm swings the panel to the side while the base drives; the hold from the moment a
  // joint's reference first moves faster than 0.1 rad/s. The check sweeps B5's state, whose arm part is the arm's
  // REFERENCE (the measured joints lag it and arrive where it stops): each joint's rest position against its
  // reference at the hold, and the reference's velocity then.
  double worst_excess = -1e9, fastest = 0.0, largest_lag = 0.0;
  for (uint64_t seed = 1; seed <= 10; ++seed) {
    mmc::Session s(realistic());
    s.reset("v2_gate_right_swing_nav", "", std::nullopt, seed);
    ASSERT_EQ(s.submit_goal(goal(s, 8.0, 0.0, 0.0)).action, mmc::GoalAction::Accepted);
    Eigen::Matrix<double, 6, 1> reference_v = Eigen::Matrix<double, 6, 1>::Zero();
    const auto [before, rest] = hold_from(s, 40.0, [&](const mmp::PlantState &) {
      reference_v = s.plant().executed().tail<6>();  // the arm reference's velocity (B5's executed arm part)
      return reference_v.cwiseAbs().maxCoeff() >= 0.1;
    });
    worst_excess = std::max(worst_excess, arm_excess(before, rest, reference_v, "seed " + std::to_string(seed)));
    for (int i = 0; i < 6; ++i) {
      fastest = std::max(fastest, std::abs(reference_v(i)));
      largest_lag = std::max(largest_lag, std::abs(before.q_ref(i) - before.q(i)));
    }
  }
  std::printf("arm braking: the joints stopped at most %.4f rad beyond the check's sweep (tolerance 0.002; fastest joint %.2f rad/s; "
              "the measured joints lagged their reference by up to %.4f rad)\n", worst_excess, fastest, largest_lag);
}

TEST(StopCheckQualification, ArmBrakingFromTheFastestSwings)
{
  // Task 6b step 6: the joint speeds the shipped stack produces. In the given ensembles (540 runs) every joint's
  // reference reaches its 0.6 rad/s limit at some time. Door then beam (the panel on edge through the gate, then
  // lowered under the beam) swings the arm at 0.3 rad/s in every seed within 26 s, and at 0.5 rad/s in seeds 4, 6, 8,
  // 14 and 19 within 27 s, and at the 0.6 rad/s limit in seed 14 (27.3 s). The hold from the first moment a joint's
  // reference is that fast.
  struct Case
  {
    uint64_t seed;
    double speed;
  };
  std::vector<Case> cases;
  for (uint64_t seed = 1; seed <= 10; ++seed) cases.push_back({seed, 0.3});
  for (const uint64_t seed : {4, 6, 8, 14, 19}) cases.push_back({seed, 0.5});
  cases.push_back({14, 0.595});  // the limit: 0.6 rad/s
  double worst_excess = -1e9, fastest = 0.0;
  for (const auto & c : cases) {
    mmc::Session s(realistic_cell());
    s.reset("v2_door_then_beam_nav", "", std::nullopt, c.seed);
    Eigen::Matrix<double, 6, 1> reference_v = Eigen::Matrix<double, 6, 1>::Zero();
    const auto [before, rest] = hold_from(s, 40.0, [&](const mmp::PlantState &) {
      reference_v = s.plant().executed().tail<6>();
      return reference_v.cwiseAbs().maxCoeff() >= c.speed;
    });
    worst_excess = std::max(worst_excess, arm_excess(before, rest, reference_v,
                                                     "seed " + std::to_string(c.seed) + " at " + std::to_string(c.speed)));
    fastest = std::max(fastest, reference_v.cwiseAbs().maxCoeff());
    EXPECT_EQ(s.plant().plant().substep_contacts(), 0) << "seed " << c.seed;
  }
  std::printf("arm braking from the fastest swings: the joints stopped at most %.4f rad beyond the check's sweep (tolerance 0.002; "
              "fastest joint %.2f rad/s)\n", worst_excess, fastest);
}

TEST(StopCheckQualification, CombinedBrakingWhileTheArmPushesTheBase)
{
  // Task 6b step 6: the base driving and turning while the arm swings fast enough to push the wheeled base past its
  // command. B5 never commands more than the envelope's 0.3 m/s, yet the given ensembles measure up to 0.46 m/s; door
  // then beam seeds 1, 6, 7 and 17 measure above 0.30 m/s with a joint at 0.4 rad/s or more (commands 0.19-0.24 m/s).
  // The check sweeps from the executed (measured) speed where it exceeds the command: base, yaw and arm against it.
  double base_margin = 1e9, yaw_margin = 1e9, arm_worst = -1e9, fastest_v = 0.0;
  for (const uint64_t seed : {1, 6, 7, 17}) {
    mmc::Session s(realistic_cell());
    s.reset("v2_door_then_beam_nav", "", std::nullopt, seed);
    Eigen::Matrix<double, 6, 1> reference_v = Eigen::Matrix<double, 6, 1>::Zero();
    const auto [before, rest] = hold_from(s, 50.0, [&](const mmp::PlantState & x) {
      reference_v = s.plant().executed().tail<6>();
      return reference_v.cwiseAbs().maxCoeff() >= 0.4 && std::abs(x.v) > 0.30;
    });
    const std::string what = "seed " + std::to_string(seed);
    const double travelled = std::hypot(rest.base.x - before.base.x, rest.base.y - before.base.y);
    const double turned = std::abs(std::remainder(rest.base.yaw - before.base.yaw, 2.0 * M_PI));
    const double allowed_base = assumed(std::abs(before.v), bounds().base_decel);
    const double allowed_yaw = assumed(std::abs(before.omega), bounds().yaw_decel);
    EXPECT_LE(travelled, allowed_base) << what << " from " << before.v << " m/s";
    EXPECT_LE(turned, allowed_yaw) << what << " from " << before.omega << " rad/s";
    base_margin = std::min(base_margin, allowed_base - travelled);
    yaw_margin = std::min(yaw_margin, allowed_yaw - turned);
    arm_worst = std::max(arm_worst, arm_excess(before, rest, reference_v, what));
    fastest_v = std::max(fastest_v, std::abs(before.v));
    EXPECT_EQ(s.plant().plant().substep_contacts(), 0) << what;
  }
  std::printf("combined braking: margins base %.3f m (from up to %.2f m/s), yaw %.3f rad; the joints stopped at most %.4f rad "
              "beyond the check's sweep\n", base_margin,
              fastest_v, yaw_margin, arm_worst);
}
