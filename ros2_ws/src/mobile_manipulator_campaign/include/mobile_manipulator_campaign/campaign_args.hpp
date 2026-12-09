#pragma once
// Spec 3 Task 5: plant_campaign's options and its run as functions, so the framework's ROS node takes the same options
// and runs the same loop (plant_campaign's main is these two calls). See plant_campaign.cpp for the options.
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "mobile_manipulator_campaign/goal_script.hpp"
#include "mobile_manipulator_campaign/session.hpp"

namespace mobile_manipulator_campaign
{
struct CampaignArgs
{
  SessionConfig config;  // stall_s 45 s: a campaign run without progress for 45 s ends as stalled (user, 2026-11-07)
  std::string scenario, bag, out, routes = "recorded";
  uint64_t seed = 1;
  bool lattice = false;           // --routes lattice
  bool scripted = false;          // --goals given
  GoalScript script;              // the lattice run's goals (or none: the scenario's destination) and time limit
  std::vector<std::string> args;  // the run's arguments but --out, into its summary (resume compares them)
};

// Throws std::invalid_argument on an unknown option or a combination plant_campaign refuses.
CampaignArgs parse_campaign_args(int argc, char ** argv);
// The run into args.out (summary.json, run.mmlog), on args.config.plant_factory's plant; prints the one-line result.
// Returns 0; throws on a failure.
int run_campaign(const CampaignArgs & args);
}  // namespace mobile_manipulator_campaign
