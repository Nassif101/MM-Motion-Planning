#pragma once
// One closed-loop run as medium_bench closed sets it up (MuJoCo plant plan Task 4): a cell's route, goal and start
// state (from a recorded run's first goal, or the scenario's start and goal on a straight route), B5's configuration
// and the medium planner, run on any plant.
#include <memory>
#include <string>

#include "mobile_manipulator_medium/bench_setup.hpp"
#include "mobile_manipulator_medium/closed_loop.hpp"
#include "mobile_manipulator_mpc/closed_loop_plant.hpp"
#include "mobile_manipulator_mpc/route.hpp"

namespace mobile_manipulator_campaign
{
struct ClosedLoopCase
{
  std::shared_ptr<mobile_manipulator_medium::BenchSetup> bench;
  mobile_manipulator_mpc::MpcConfig b5_config;
  mobile_manipulator_mpc::Route route{{Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(1.0, 0.0)}};
  mobile_manipulator_navigation::Pose2 goal{};
  mobile_manipulator_mpc::State start = mobile_manipulator_mpc::State::Zero();
};

// Spec 3 Task 2: the seed's start perturbation (+-1 mm, +-1 mrad on x, y, yaw, CP1), then `nudge_rad` on the yaw (E1's
// twin runs keep the seed's noise stream). The session and the ROS bridge share it, so every baseline starts from the
// same pose for the same seed.
struct StartPerturbation
{
  mobile_manipulator_mpc::State start;
  Eigen::Vector3d perturbation = Eigen::Vector3d::Zero();
};
StartPerturbation perturbed_start(mobile_manipulator_mpc::State start, uint64_t seed, bool perturb, double nudge_rad);

// `bag` empty: the scenario's start and goal on a straight route, or on the scenario's own `route` ([[x, y], ...] from
// the start to the goal; std::runtime_error when it does not run between them) (synthetic cells). `medium_config`
// empty: medium.yaml.
// `b5_config` empty: the installed wholebody_mpc.yaml (E1: a variant file, as plant_campaign --b5-config gives it).
ClosedLoopCase make_case(const std::string & scenario, const std::string & bag, const std::string & medium_config = "",
                         const std::string & b5_config = "");
// The B5 config file make_case loads for `b5_config` (empty: the installed wholebody_mpc.yaml).
std::string b5_config_path(const std::string & b5_config);
// The tracking model a B5 config names, as B5's loader resolves it ("" for none; empty `b5_config`: the installed
// one). The scripts ask it through plant_campaign --print-config-tracking-model (E2 final review C3).
std::string config_tracking_model(const std::string & b5_config);

struct CaseOptions
{
  bool medium = true;          // false: B5 alone
  // > 0: reproducible plans (cap 10 s), latency fixed at the profile's cap; 30 is the 2.5 Hz profile's gate budget, the
  // hot host's compute (Phase 5A, phase5a.md "Compute options")
  int iteration_budget = 30;
  double timeout_s = 120.0;
  std::function<void(double, const mobile_manipulator_mpc::State &, const mobile_manipulator_medium::PlanOutput &)> on_plan;
  std::function<void(double, const mobile_manipulator_mpc::State &)> on_cycle;
};

mobile_manipulator_medium::ClosedLoopResult run_case(const ClosedLoopCase & c, mobile_manipulator_mpc::ClosedLoopPlant & plant,
                                                     const CaseOptions & options);
}  // namespace mobile_manipulator_campaign
