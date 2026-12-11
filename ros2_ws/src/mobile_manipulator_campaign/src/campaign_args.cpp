// Spec 3 Task 5: plant_campaign's options and its run as functions (moved from plant_campaign.cpp unchanged), so the
// framework's ROS node takes the same options and runs the same loop.
#include "mobile_manipulator_campaign/campaign_args.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>

#include "mobile_manipulator_campaign/routing_inputs.hpp"

namespace mmp = mobile_manipulator_plant;

namespace mobile_manipulator_campaign
{
CampaignArgs parse_campaign_args(int argc, char ** argv)
{
  CampaignArgs result;
  SessionConfig & config = result.config;
  config.stall_s = 45.0;  // campaigns: a run without progress for 45 s ends as stalled (user, 2026-11-07); 0: off
  std::string & scenario = result.scenario;
  std::string & bag = result.bag;
  std::string & out = result.out;
  std::string & routes = result.routes;
  std::string mode, goals, approach;
  std::optional<double> sim_time_limit;
  uint64_t & seed = result.seed;
  std::vector<std::string> & args = result.args;
  for (int i = 1; i < argc; ++i)
    if (std::string(argv[i]) == "--out") ++i;
    else args.push_back(argv[i]);
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) throw std::invalid_argument(a + " needs a value");
      return argv[++i];
    };
    if (a == "--scenario") scenario = next();
    else if (a == "--bag") bag = next();
    else if (a == "--mode") mode = next();
    else if (a == "--b5-only") config.medium = false;
    else if (a == "--medium-config") config.medium_config = next();
    else if (a == "--b5-config") config.b5_config = next();
    else if (a == "--start-nudge") config.start_nudge_rad = std::stod(next());
    else if (a == "--diagnostics") config.diagnostics = true;
    else if (a == "--row-trace") config.row_trace = true;  // E3 Task 1
    else if (a == "--row-trace-all") config.row_trace_all_stages = true;  // review-fixes: every stage (and the trace)
    else if (a == "--prediction") config.prediction = true;  // spec 4B-2: B5's solved plan in the run log
    else if (a == "--seed-detail") config.seed_detail = true;  // medium diagnosis Task 1: the richer seed rows
    else if (a == "--fork-at") config.fork.at = std::stod(next());  // medium diagnosis Task 4: the fork
    else if (a == "--fork-set") {
      const std::string kv = next();
      const auto eq = kv.find('=');
      if (eq == std::string::npos || eq == 0) throw std::invalid_argument("--fork-set key=value");
      config.fork.set[kv.substr(0, eq)] = kv.substr(eq + 1);
    } else if (a == "--fork-cycles") config.fork.cycles = std::stoi(next());
    else if (a == "--tracking-model") config.tracking_model = next();  // E2 Task 7: a file, or none
    else if (a == "--tracking-adaptation") {
      const std::string v = next();
      if (v != "on" && v != "off" && v != "gain") throw std::invalid_argument("--tracking-adaptation on|off|gain");
      config.tracking_adaptation = v == "on" ? 1 : v == "gain" ? 2 : 0;
    }
    else if (a == "--seed") seed = std::stoull(next());
    else if (a == "--lidar") config.lidar = true;
    else if (a == "--scan-decimation") {  // perception plan Task 1: every n-th scan into the log (the lidar's consumers get them all)
      config.scan_decimation = std::stoi(next());
    }
    else if (a == "--perception") {  // perception plan Task 1: given (default) | perceived
      const std::string v = next();
      if (v != "given" && v != "perceived") throw std::invalid_argument("--perception given|perceived");
      config.perception = v == "perceived" ? PerceptionCondition::Perceived : PerceptionCondition::Given;
    }
    else if (a == "--map-error") {  // BOX:DX,DY: the plant's copy of a known scenario box moved (m)
      const std::string v = next();
      const auto colon = v.rfind(':'), comma = v.find(',', v.rfind(':') == std::string::npos ? 0 : v.rfind(':'));
      if (colon == std::string::npos || comma == std::string::npos || comma < colon || colon == 0)
        throw std::invalid_argument("--map-error BOX:DX,DY");
      const auto number = [](const std::string & text) {  // the whole text, or nothing (review M4)
        std::size_t used = 0;
        const double value = text.empty() ? 0.0 : std::stod(text, &used);
        if (text.empty() || used != text.size()) throw std::invalid_argument("--map-error BOX:DX,DY: " + text + " is not a number");
        return value;
      };
      config.map_error.push_back({v.substr(0, colon), number(v.substr(colon + 1, comma - colon - 1)), number(v.substr(comma + 1))});
    }
    else if (a == "--stop-check") config.stop_check = true;  // perception plan Task 7
    else if (a == "--movers-no-yield") config.movers_yield = false;  // perception plan Task 9 (the stress case)
    else if (a == "--worker-policy") config.worker_policy = true;  // phase 5C: the worker policy on ...
    else if (a == "--no-worker-policy") config.worker_policy = false;  // ... or off, whatever the medium config says
    else if (a == "--profile") config.profile = next();
    else if (a == "--timeout-s") config.timeout_s = std::stod(next());
    else if (a == "--profile-timing") config.profile_timing = true;
    else if (a == "--stall-s") config.stall_s = std::stod(next());
    else if (a == "--iteration-budget") {  // Phase 5B: F2's SCP iterations per cycle (the session's default 30)
      config.iteration_budget = std::stoi(next());
      // review plan item 2: 0 is the time cap only (the timing set)
      if (config.iteration_budget < 0) throw std::invalid_argument("--iteration-budget must be an integer of at least 0");
    }
    else if (a == "--cell") config.cell = next();
    else if (a == "--out") out = next();
    else if (a == "--routes") routes = next();
    else if (a == "--route-approach") approach = next();
    else if (a == "--goals") goals = next();
    else if (a == "--sim-time-limit") sim_time_limit = std::stod(next());
    else throw std::invalid_argument("unknown option " + a);
  }
  if (scenario.empty() || out.empty() || (mode != "ideal" && mode != "realistic"))
    throw std::invalid_argument("--scenario, --mode ideal|realistic and --out are required");
  config.mode = mode == "realistic" ? mmp::PlantMode::Realistic : mmp::PlantMode::Ideal;
  // (Second whole-branch review I3) the worker policy is the medium layer's: B5 alone would record the option and run
  // without the policy. --no-worker-policy is what B5 alone is anyway.
  if (!config.medium && config.worker_policy && *config.worker_policy)
    throw std::invalid_argument("--worker-policy needs the medium layer: B5 alone (--b5-only) has no worker policy");
  if (routes != "recorded" && routes != "lattice") throw std::invalid_argument("--routes recorded|lattice");
  const bool lattice = routes == "lattice";
  if (lattice && !bag.empty()) throw std::invalid_argument("--routes lattice plans its own routes: no --bag");
  if (!approach.empty()) {
    if (!lattice) throw std::invalid_argument("--route-approach needs --routes lattice");
    config.routing_search.approach = load_approach_settings(approach);
  }
  if (!lattice && (!goals.empty() || sim_time_limit)) throw std::invalid_argument("--goals and --sim-time-limit need --routes lattice");
  if (config.fork.cycles > 0 && !goals.empty())  // Task 4 review I2: a script would go on (or wait) after the stop
    throw std::invalid_argument("--fork-cycles does not end a --goals run: fork it closed loop");
  GoalScript script;
  if (lattice) {
    if (!goals.empty()) script = load_goal_script(goals);
    if (sim_time_limit) {
      if (!std::isfinite(*sim_time_limit) || *sim_time_limit <= 0.0) throw std::invalid_argument("--sim-time-limit must be positive");
      script.time_limit_s = script.time_limit_s ? std::min(*script.time_limit_s, *sim_time_limit) : *sim_time_limit;
    }
    config.generated_routes = true;
    config.auto_goal = goals.empty();  // without a script: the scenario's destination, submitted at reset
  }
  result.lattice = lattice;
  result.scripted = !goals.empty();
  result.script = script;
  return result;
}

int run_campaign(const CampaignArgs & a)
{
  SessionConfig config = a.config;
  const std::string & scenario = a.scenario;
  const std::string & bag = a.bag;
  const std::string & out = a.out;
  const std::string & routes = a.routes;
  const uint64_t seed = a.seed;
  const bool lattice = a.lattice;
  const GoalScript & script = a.script;
  const std::vector<std::string> & args = a.args;
  config.provenance = git_provenance();
  std::filesystem::create_directories(out);
  // perception plan Task 6b (the run-evidence review's I-4): a rerun into an earlier run's directory removes that run's
  // summary first, so a rerun that fails (a refused log, a throw) leaves no summary beside its own, short log
  const std::string done = out + "/summary.json", partial = done + ".partial";
  const std::string timing_file = out + "/timing.json";  // Phase 6 Task 3: the raw timing samples, with --profile-timing
  std::filesystem::remove(done);
  std::filesystem::remove(partial);
  std::filesystem::remove(timing_file);
  config.log_path = out + "/run.mmlog";
  nlohmann::json summary, timing;
  {
    Session session(config);
    session.reset(scenario, bag, std::nullopt, seed);
    if (lattice) {
      const auto run = run_goal_script(session, script);
      summary = session.summary();
      summary["goal_script"] = to_json(run);
      // Task 8 review I4: a scripted run's success is the script's (every goal reached or superseded, the last one
      // reached); `reached` keeps the session's current-destination meaning
      if (a.scripted) summary["script_success"] = run.success;
      summary["goal_script_sha256"] = !a.scripted ? nlohmann::json(nullptr) : nlohmann::json(script.sha256);
    } else {
      while (session.step_cycle()) {
      }
      summary = session.summary();
    }
    summary["routes"] = routes;
    timing = session.timing_record();
    // perception plan Task 6b (the plant review's F5): the run's last frames reach the disk only at the close, and a
    // refused close fails the run here (the session's destructor would swallow it), before a summary marks it done
    session.close_log();
  }
  summary["args"] = args;  // what tools/plant/plant_campaign.py's resume compares
  if (!timing.empty()) {  // before the summary: a run that is done has its samples
    std::ofstream file(timing_file);
    file << timing.dump() << "\n";
    if (!file.flush()) throw std::runtime_error("cannot write " + timing_file);
  }
  {
    std::ofstream file(partial);
    file << summary.dump(1) << "\n";
    if (!file.flush()) throw std::runtime_error("cannot write " + partial);
  }
  std::filesystem::rename(partial, done);  // atomic: a summary is whole or absent
  std::cout << scenario << " seed " << seed << ": " << summary.at("end_status").get<std::string>() << " after "
            << summary.at("time_s").get<double>() << " s (" << summary.at("real_time_factor").get<double>() << "x real time)\n";
  return 0;
}
}  // namespace mobile_manipulator_campaign
