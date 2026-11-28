// The frozen B5 (tag b5-frozen-2026-10-22) as a fixture (Phase 4B-B spec Sections 2 and 10): two closed loops
// built from the frozen wholebody_mpc.yaml (test/data/frozen_wholebody_mpc.yaml) must reproduce the recorded
// statuses, iterations and commands of every cycle, so every new switch at its default leaves B5 unchanged.
// MPC_WRITE_GOLDEN=1 rewrites test/data/frozen_golden.json instead (only on the frozen code).
#include <gtest/gtest.h>
#include <sstream>
#include <filesystem>

#include <cstdlib>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include "closed_loop.hpp"
#include "mobile_manipulator_mpc/controller.hpp"
#include "mobile_manipulator_mpc/replay.hpp"
#include "test_support.hpp"

using namespace mobile_manipulator_mpc;
using namespace mpc_test;
using Eigen::Vector2d;
using Eigen::Vector3d;

namespace
{
const std::string kDataDir = MPC_TEST_DATA_DIR;

const MpcConfig & frozen()
{
  static const MpcConfig instance = load_mpc_config(kDataDir + "/frozen_wholebody_mpc.yaml");
  return instance;
}

// As the node builds it (build_controller, wholebody_mpc_node.cpp), from the frozen configuration, at the loop's
// rate (one cycle per plan stage).
std::unique_ptr<Controller> frozen_controller(const MpcConfig * config = nullptr)
{
  const MpcConfig & c = config ? *config : frozen();
  return build_controller(c, limits(), mpc_test::urdf(), payload(), 1.0 / c.dt, false);
}

// The fixture holds one architecture's numbers: the 500-iteration cycles and 1e-9 commands depend on floating-point
// detail (FMA, vectorization), so another architecture skips rather than fail. Inputs not pinned to the tag: the
// installed URDF, payload, operating envelope and construction_site boxes (a change there is no B5 change).
const char * architecture()
{
#if defined(__aarch64__)
  return "aarch64";
#elif defined(__x86_64__)
  return "x86_64";
#else
  return "other";
#endif
}

PostureTargets frozen_targets()
{
  return posture_targets(payload(), frozen().comfort_pose, frozen().posture_mode, frozen().tight_poses);
}

// Every cycle's status, iterations and command of a closed loop of `cycles` cycles at the plan's dt.
Json run_loop(Controller & c, Plant & plant, const World & world, int cycles)
{
  Json out = Json::array();
  const double period = frozen().dt;
  for (int i = 0; i < cycles; ++i) {
    const CycleOutput & o = c.step(i * period, plant.x, true, world, plant.at_rest());
    Json cycle;
    cycle["status"] = to_string(o.status);
    cycle["iterations"] = o.iterations;
    cycle["command"] = std::vector<double>(o.command.data(), o.command.data() + o.command.size());
    out.push_back(cycle);
    if (o.status == CycleStatus::GoalReached || o.status == CycleStatus::Failed) break;
    plant.step(o.command, period);
  }
  return out;
}

// Guard.LowBeamKeepsComfortAndLowers's world: the panel is lowered under a 1.34 m beam.
Json beam_loop(const MpcConfig * config = nullptr)
{
  auto c = frozen_controller(config);
  const World world = world_of({mmn::Box{"beam", Vector3d(4.0, 0.0, 1.34 + 0.1), Vector3d(0.6, 4.0, 0.2), 0.0}});
  const PostureTargets targets = frozen_targets();
  Plant plant{state(0.0, 0.0, 0.0, targets.comfort)};
  c->start(Route({Vector2d(0, 0), Vector2d(8, 0)}), {8.0, 0.0, 0.0}, {}, targets);
  return run_loop(*c, plant, world, 160);
}

// RightSwing.ShelfLeftOfTheApproachSwingsRight's world: the side picker swings right at the 1.05 m gate.
Json shelf_loop(const MpcConfig * config = nullptr)
{
  auto c = frozen_controller(config);
  const World world = world_of_map_plus({mmn::Box{"shelf", Vector3d(-5.0, kGateY - 0.32 - 0.5, 1.475),
                                                  Vector3d(4.0, 1.0, 1.45), 0.0}});
  const PostureTargets targets = frozen_targets();
  Plant plant{state(-1.0, kGateY, M_PI, targets.comfort)};
  c->start(Route({Vector2d(-1.0, kGateY), Vector2d(-13.0, kGateY)}), {-13.0, kGateY, M_PI}, {}, targets);
  return run_loop(*c, plant, world, 130);
}

void expect_same(const Json & expected, const Json & actual, const std::string & name)
{
  ASSERT_EQ(expected.size(), actual.size()) << name << ": cycle count";
  for (size_t i = 0; i < expected.size(); ++i) {
    ASSERT_EQ(expected[i]["status"], actual[i]["status"]) << name << " cycle " << i;
    ASSERT_EQ(expected[i]["iterations"], actual[i]["iterations"]) << name << " cycle " << i;
    for (size_t j = 0; j < expected[i]["command"].size(); ++j) {
      ASSERT_NEAR(expected[i]["command"][j].get<double>(), actual[i]["command"][j].get<double>(), 1e-9)
        << name << " cycle " << i << " command " << j;
    }
  }
}
}  // namespace

TEST(Golden, DefaultsReproduceFrozenOutput)
{
  Json actual;
  actual["arch"] = architecture();
  actual["beam"] = beam_loop();
  actual["shelf"] = shelf_loop();
  const std::string path = kDataDir + "/frozen_golden.json";
  const char * write = std::getenv("MPC_WRITE_GOLDEN");
  if (write != nullptr && std::string(write) == "1") {
    std::ofstream(path) << actual.dump(1) << "\n";
    GTEST_SKIP() << "wrote " << path;
  }
  std::ifstream file(path);
  ASSERT_TRUE(file.good()) << "missing " << path << " (generate it on the frozen code with MPC_WRITE_GOLDEN=1)";
  const Json expected = Json::parse(file);
  if (expected.value("arch", std::string()) != architecture()) {
    GTEST_SKIP() << "the fixture was generated on " << expected.value("arch", std::string("?")) << ", this is "
                 << architecture();
  }
  expect_same(expected["beam"], actual["beam"], "beam");
  expect_same(expected["shelf"], actual["shelf"], "shelf");
}

TEST(Golden, AnIdentityTrackingModelReproducesTheFrozenOutput)
{
  // E2 Task 7: the frozen configuration with tracking_model pointing at a file of explicit zeros (and adaptation off):
  // the same commands as the golden, so an identity model is today's B5
  const auto dir = std::filesystem::temp_directory_path() / "e2_golden_identity";
  std::filesystem::create_directories(dir);
  std::ofstream(dir / "zeros.yaml") << "turn_delta_inf: 0\nturn_delta_zero: 0\nturn_scale: 0.05\nspeed_turn: 0\n"
                                       "sideslip: 0\nbase_delay_s: 0\narm_delay_s: 0\n";
  std::ifstream frozen_yaml(kDataDir + "/frozen_wholebody_mpc.yaml");
  std::stringstream text;
  text << frozen_yaml.rdbuf() << "tracking_model: zeros.yaml\ntracking_adaptation: false\n";
  std::ofstream(dir / "config.yaml") << text.str();
  const MpcConfig config = load_mpc_config((dir / "config.yaml").string());
  ASSERT_TRUE(config.tracking.identity());
  EXPECT_EQ(config.tracking_model, (dir / "zeros.yaml").string());
  std::ifstream file(kDataDir + "/frozen_golden.json");
  ASSERT_TRUE(file.good());
  const Json expected = Json::parse(file);
  if (expected.value("arch", std::string()) != architecture()) GTEST_SKIP() << "the fixture is for another architecture";
  expect_same(expected["beam"], beam_loop(&config), "beam");
  expect_same(expected["shelf"], shelf_loop(&config), "shelf");
}

TEST(MpcConfig, TrackingModelPathsResolveAndFail)
{
  // a relative tracking_model resolves against the config file's directory; a missing file is named
  const auto dir = std::filesystem::temp_directory_path() / "e2_tracking_paths";
  std::filesystem::create_directories(dir / "sub");
  std::ofstream(dir / "sub" / "m.yaml") << "sideslip: 0.2\n";
  std::ifstream frozen_yaml(kDataDir + "/frozen_wholebody_mpc.yaml");
  std::stringstream base;
  base << frozen_yaml.rdbuf();
  std::ofstream(dir / "rel.yaml") << base.str() << "tracking_model: sub/m.yaml\n";
  EXPECT_DOUBLE_EQ(load_mpc_config((dir / "rel.yaml").string()).tracking.sideslip, 0.2);
  std::ofstream(dir / "missing.yaml") << base.str() << "tracking_model: nowhere/tracking_e2_missing.yaml\n";
  try {
    load_mpc_config((dir / "missing.yaml").string());
    ADD_FAILURE() << "a missing tracking model loaded";
  } catch (const std::exception & e) {
    EXPECT_NE(std::string(e.what()).find("tracking_e2_missing.yaml"), std::string::npos) << e.what();
  }
  EXPECT_TRUE(frozen().tracking.identity());
  EXPECT_TRUE(frozen().tracking_model.empty());
  EXPECT_FALSE(frozen().tracking_adaptation);
}

TEST(MpcConfig, TrackingAdaptSideslipIsReadAndDefaultsOn)
{
  // Task 10c (user ruling 2026-11-14): tracking_adapt_sideslip false freezes the correction's sideslip; absent, it
  // stays on (the Task 10 candidates)
  EXPECT_TRUE(frozen().tracking_adapt_sideslip);
  const auto dir = std::filesystem::temp_directory_path() / "e2_adapt_sideslip";
  std::filesystem::create_directories(dir);
  std::ifstream frozen_yaml(kDataDir + "/frozen_wholebody_mpc.yaml");
  std::stringstream base;
  base << frozen_yaml.rdbuf();
  std::ofstream(dir / "c.yaml") << base.str() << "tracking_adapt_sideslip: false\n";
  EXPECT_FALSE(load_mpc_config((dir / "c.yaml").string()).tracking_adapt_sideslip);
  EXPECT_FALSE(controller_options(load_mpc_config((dir / "c.yaml").string()), 0.02).tracking_adapt_sideslip);
}

// Phase 4B-B Task 11: the installed wholebody_mpc.yaml is campaign 1's chosen configuration (the golden keeps
// pinning the frozen copy in test/data).
TEST(MpcConfig, InstalledYamlIsTheChosenConfiguration)
{
  const MpcConfig & c = config();
  EXPECT_EQ(c.solver.backend, "hpipm");
  EXPECT_TRUE(c.collision.self_rows);
  EXPECT_DOUBLE_EQ(c.collision.margin_m, 0.05);
  EXPECT_EQ(c.horizon, 20);
  EXPECT_EQ(c.qp_iterations, 1);
  EXPECT_FALSE(c.rti_split);
  EXPECT_FALSE(c.solver.deadline_cap);
  // No lead: 0.04 s lowered the scripted cell's clearance (0.009-0.021 m against 0.031-0.036 m at 0; ADR 0014).
  EXPECT_DOUBLE_EQ(c.arm_stream_lead_s, 0.0);
  // Phase 4B-C's switches stay off (user decision 2026-10-24: the plan layer improved, the measured clearance did not).
  EXPECT_FALSE(c.collision.midstage_rows);
  EXPECT_DOUBLE_EQ(c.stream_dense_s, 0.0);
  EXPECT_DOUBLE_EQ(c.slack_gate.arm_tolerance_m, -1.0);
  EXPECT_DOUBLE_EQ(c.weights.slack_entry, -1.0);
  // E1 (user decision 2026-11-09): the absolute inside-margin rule and the infeasibility fallback on; the
  // measured-depth guard stays off.
  EXPECT_EQ(c.slack_gate.inside_rule, GateInsideRule::Absolute);
  EXPECT_DOUBLE_EQ(c.medium_max_infeasible_s, 2.0);
  EXPECT_LT(c.slack_gate.depth_guard_m, 0.0);
}

TEST(MpcConfig, TheFrozenStreamHasNoLead)
{
  EXPECT_DOUBLE_EQ(frozen().arm_stream_lead_s, 0.0);
}

TEST(MpcConfig, FrozenYamlLoadsWithDefaults)
{
  // The frozen file has none of the Phase 4B-B keys: every switch takes the frozen behaviour.
  const MpcConfig & c = frozen();
  EXPECT_EQ(c.solver.backend, "osqp");
  EXPECT_TRUE(c.solver.warm_start);
  EXPECT_FALSE(c.solver.deadline_cap);
  EXPECT_DOUBLE_EQ(c.solver.publish_margin_s, 0.002);
  EXPECT_EQ(c.solver.hpipm.partial_condensing_blocks, 0);
  EXPECT_EQ(c.qp_iterations, 1);
  EXPECT_DOUBLE_EQ(c.iter2_budget, 0.5);
  EXPECT_DOUBLE_EQ(c.iter2_cost_tolerance, 0.01);
  EXPECT_FALSE(c.rti_split);
  EXPECT_DOUBLE_EQ(c.rti_max_deviation.base_m, 0.05);
  EXPECT_DOUBLE_EQ(c.rti_max_deviation.yaw_rad, 0.05);
  EXPECT_DOUBLE_EQ(c.rti_max_deviation.joint_rad, 0.05);
  EXPECT_FALSE(c.collision.self_rows);
  EXPECT_EQ(c.collision.self_pairs_per_stage, 2);
  EXPECT_TRUE(c.collision.self_links.empty());
  // E1's keys are absent from the frozen file: the frozen gate and medium mode
  EXPECT_EQ(c.slack_gate.inside_rule, GateInsideRule::Increment);
  EXPECT_LT(c.slack_gate.depth_guard_m, 0.0);
  EXPECT_LT(c.medium_max_infeasible_s, 0.0);
}

TEST(MpcConfig, SweepKeysLoadAndDefaultToFrozen)
{
  // Phase 4B-B Stage A factors: OSQP's rho adaptation interval and the collision fidelity, optional in the YAML.
  EXPECT_EQ(frozen().solver.osqp_adaptive_rho_interval, 100);
  EXPECT_EQ(frozen().collision.pairs_per_stage, 8);
  EXPECT_DOUBLE_EQ(frozen().collision.activation_m, 0.8);
  const std::string path = ::testing::TempDir() + "/sweep_keys.yaml";
  std::string text;
  {
    std::ifstream in(kDataDir + "/frozen_wholebody_mpc.yaml");
    text.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  }
  text.replace(text.find("solver:\n"), 8, "solver:\n  adaptive_rho_interval: 25\n");
  text.replace(text.find("collision:\n"), 11, "collision:\n  pairs_per_stage: 12\n  activation_m: 1.0\n  margin_m: 0.07\n");
  std::ofstream(path) << text;
  const MpcConfig c = load_mpc_config(path);
  EXPECT_EQ(c.solver.osqp_adaptive_rho_interval, 25);
  EXPECT_EQ(c.collision.pairs_per_stage, 12);
  EXPECT_DOUBLE_EQ(c.collision.activation_m, 1.0);
  EXPECT_DOUBLE_EQ(c.collision.margin_m, 0.07);
  EXPECT_DOUBLE_EQ(frozen().collision.margin_m, 0.05);
}

TEST(MpcConfig, MidstageKeysDefaultOff)
{
  EXPECT_FALSE(frozen().collision.midstage_rows);
  EXPECT_DOUBLE_EQ(frozen().collision.midstage_horizon_s, 1.0);
}

namespace
{
// The frozen YAML with `collision_extra` added under collision:, `weights_extra` under weights: and `root_extra`
// appended.
mobile_manipulator_mpc::MpcConfig load_with(const std::string & collision_extra, const std::string & root_extra,
                                            const std::string & weights_extra = "")
{
  const std::string path = ::testing::TempDir() + "/midstage_keys.yaml";
  std::string text;
  {
    std::ifstream in(kDataDir + "/frozen_wholebody_mpc.yaml");
    text.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  }
  text.replace(text.find("collision:\n"), 11, "collision:\n" + collision_extra);
  text.replace(text.find("weights:\n"), 9, "weights:\n" + weights_extra);
  text += root_extra;
  std::ofstream(path) << text;
  return load_mpc_config(path);
}
}  // namespace

TEST(MpcConfig, MidstageKeysLoadAndAreValidated)
{
  const auto c = load_with("  midstage_rows: true\n  midstage_horizon_s: 0.5\n", "stream_dense_s: 0.5\n");
  EXPECT_TRUE(c.collision.midstage_rows);
  EXPECT_DOUBLE_EQ(c.collision.midstage_horizon_s, 0.5);
  EXPECT_DOUBLE_EQ(c.stream_dense_s, 0.5);
  EXPECT_THROW(load_with("  midstage_horizon_s: 0.0\n", ""), std::runtime_error);
  // The second QP iteration builds its rows without mid-stage rows (Phase 4B-C review): the pair is refused.
  EXPECT_THROW(load_with("  midstage_rows: true\n", "qp_iterations: 2\n"), std::runtime_error);
}

// Phase 5B Task 1 review M5: medium_speed_index is arc (the frozen behaviour) unless set; arc or time, else refused
// with the file's message (a non-string included).
TEST(MpcConfig, GoalTaperLoadsLinearByDefaultAndIsValidated)
{
  // Phase 5B Task 10: B5's progress cap towards the goal: linear (today) or a constant deceleration
  EXPECT_EQ(frozen().goal_taper, GoalTaper::Linear);
  EXPECT_EQ(load_with("", "goal_taper: decel\n").goal_taper, GoalTaper::Decel);
  EXPECT_DOUBLE_EQ(frozen().goal_taper_decel_share, 0.5);
  EXPECT_DOUBLE_EQ(load_with("", "goal_taper_decel_share: 0.3\n").goal_taper_decel_share, 0.3);
  for (const char * bad : {"sqrt", "1"})
    EXPECT_THROW(load_with("", std::string("goal_taper: ") + bad + "\n"), std::runtime_error) << bad;
  for (const char * bad : {"0.0", "1.5", ".nan"})
    EXPECT_THROW(load_with("", std::string("goal_taper_decel_share: ") + bad + "\n"), std::runtime_error) << bad;
}

TEST(MpcConfig, MediumSpeedIndexLoadsAndIsValidated)
{
  EXPECT_EQ(frozen().medium_speed_index, MediumSpeedIndex::Arc);
  EXPECT_EQ(load_with("", "medium_speed_index: time\n").medium_speed_index, MediumSpeedIndex::Time);
  EXPECT_EQ(load_with("", "medium_speed_index: arc\n").medium_speed_index, MediumSpeedIndex::Arc);
  for (const char * bad : {"frame", "3", "[time]"})
    EXPECT_THROW(load_with("", std::string("medium_speed_index: ") + bad + "\n"), std::runtime_error) << bad;
  // slice 2: how B5 judges a plan for its infeasible limit: F2's status (default) or feasible_b5
  EXPECT_EQ(frozen().medium_feasibility, MediumFeasibility::Status);
  EXPECT_EQ(load_with("", "medium_feasibility: b5\n").medium_feasibility, MediumFeasibility::B5);
  EXPECT_EQ(load_with("", "medium_feasibility: status\n").medium_feasibility, MediumFeasibility::Status);
  for (const char * bad : {"margin", "1"})
    EXPECT_THROW(load_with("", std::string("medium_feasibility: ") + bad + "\n"), std::runtime_error) << bad;
  // Task 2a: trajectory (B5 follows F2's plan by time) and its lag lead
  EXPECT_EQ(load_with("", "medium_speed_index: trajectory\n").medium_speed_index, MediumSpeedIndex::Trajectory);
  EXPECT_DOUBLE_EQ(frozen().medium_max_lead_m, 0.3);
  EXPECT_DOUBLE_EQ(load_with("", "medium_max_lead_m: 0.5\n").medium_max_lead_m, 0.5);
  for (const char * bad : {"0.0", "-0.1", ".nan", ".inf"})
    EXPECT_THROW(load_with("", std::string("medium_max_lead_m: ") + bad + "\n"), std::runtime_error) << bad;
}

// Phase 4B-C Task 3 review: the entry keys load from their places (weights.slack_entry, the root's
// slack_gate_arm_tolerance_m), default to the frozen -1, and are -1 or a finite value >= 0.
TEST(MpcConfig, EntryKeysLoadAndAreValidated)
{
  EXPECT_DOUBLE_EQ(frozen().weights.slack_entry, -1.0);
  EXPECT_DOUBLE_EQ(frozen().slack_gate.arm_tolerance_m, -1.0);
  const auto c = load_with("", "slack_gate_arm_tolerance_m: 0.0001\n", "  slack_entry: 1000.0\n");
  EXPECT_DOUBLE_EQ(c.weights.slack_entry, 1000.0);
  EXPECT_DOUBLE_EQ(c.slack_gate.arm_tolerance_m, 0.0001);
  for (const char * bad : {"-0.5", ".nan", ".inf"}) {
    EXPECT_THROW(load_with("", "", std::string("  slack_entry: ") + bad + "\n"), std::runtime_error) << bad;
    EXPECT_THROW(load_with("", std::string("slack_gate_arm_tolerance_m: ") + bad + "\n", ""), std::runtime_error) << bad;
  }
}
