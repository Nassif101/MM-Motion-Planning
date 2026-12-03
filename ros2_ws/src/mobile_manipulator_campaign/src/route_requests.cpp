// Plans recorded route requests with the session's router settings, no closed loop (passage approach slice 1, Task 5):
//
//   route_requests --scenario NAME --requests FILE [--route-approach FILE] [--cold]
//
// FILE: {"requests": [{"start": [x, y, yaw], "goal": [x, y, yaw], ...}, ...], ...}. The map is the site's with the
// scenario's obstacles (given), the budget the default tick's. One planner serves the requests in order and keeps its
// heuristic between two with the same goal, as a session's does; with --cold each request has a new planner (the first
// request of a session). One JSON object per request on stdout, in order; tools/plant/route_approach_report.py compares
// two such files.
#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "mobile_manipulator_campaign/goal_records.hpp"
#include "mobile_manipulator_campaign/routing_inputs.hpp"
#include "mobile_manipulator_medium/bench_setup.hpp"
#include "mobile_manipulator_routing/search.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmd = mobile_manipulator_medium;
namespace routing = mobile_manipulator_routing;
using json = nlohmann::json;

namespace
{
routing::Pose2 pose(const json & v)
{
  if (!v.is_array() || v.size() != 3) throw std::invalid_argument("a pose is [x, y, yaw]: " + v.dump());
  return {v[0].get<double>(), v[1].get<double>(), v[2].get<double>()};
}
json values(const routing::Pose2 & p) { return {p.x, p.y, p.yaw}; }
}  // namespace

int main(int argc, char ** argv)
{
  try {
    std::string scenario, requests_file, approach;
    bool cold = false;
    for (int i = 1; i < argc; ++i) {
      const std::string a = argv[i];
      if (a == "--cold") {
        cold = true;
        continue;
      }
      if (a != "--scenario" && a != "--requests" && a != "--route-approach")
        throw std::invalid_argument("unknown argument: " + a);
      if (i + 1 == argc) throw std::invalid_argument(a + " needs a value");
      (a == "--scenario" ? scenario : a == "--requests" ? requests_file : approach) = argv[++i];
    }
    if (scenario.empty() || requests_file.empty()) throw std::invalid_argument("--scenario and --requests are required");
    json data;
    {
      std::ifstream stream(requests_file);
      if (!stream) throw std::invalid_argument("cannot read " + requests_file);
      stream >> data;
    }

    const mmd::BenchSetup bench(
      mmd::load_medium_config(mmd::package_share("mobile_manipulator_medium") + "/config/medium.yaml"), scenario);
    // the scenario's own obstacles come after the site's boxes (as Session takes them in the given condition)
    const auto & scene = bench.scene();
    const std::size_t obstacles = scene.scenario ? scene.scenario->value("obstacles", json::array()).size() : 0;
    const std::vector<mobile_manipulator_navigation::Box> additions(
      scene.boxes.end() - static_cast<std::ptrdiff_t>(obstacles), scene.boxes.end());
    const auto inputs = mmc::load_routing_inputs(mmd::package_share("mobile_manipulator_navigation"), bench.urdf(),
                                                 bench.payload(), "", "", additions);
    routing::SearchConfiguration configuration;  // as Session builds its planner
    configuration.lattice = inputs.lattice;
    configuration.costmap = inputs.costmap;
    if (!approach.empty()) configuration.approach = mmc::load_approach_settings(approach);
    routing::smac::Footprint costmap_footprint;
    for (const auto & p : inputs.costmap_footprint) costmap_footprint.push_back({p.x, p.y});
    const auto new_planner = [&] {
      return std::make_shared<routing::RoutePlanner>(inputs.grid, costmap_footprint, inputs.footprint, configuration);
    };
    auto planner = new_planner();

    for (const auto & item : data.at("requests")) {
      if (cold) planner = new_planner();
      routing::SearchRequest request{pose(item.at("start")), pose(item.at("goal")), {}};
      request.revisions.map = inputs.grid->revision();
      routing::Search search(planner, request);
      std::vector<double> calls_ms;
      while (search.result().status == routing::SearchStatus::Pending) {
        const auto t0 = std::chrono::steady_clock::now();
        search.advance();
        calls_ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
      }
      const auto & r = search.result();
      json poses = json::array();
      for (const auto & p : r.poses) poses.push_back(values(p));
      std::cout << json{{"status", routing::to_string(r.status)}, {"reason", r.reason}, {"smoothed", r.smoothed},
                        {"length_m", r.length_m}, {"poses", poses}, {"passages", mmc::passage_records(r.passages)},
                        {"expansions", r.statistics.expansions}, {"cell_tests", r.statistics.cell_tests},
                        {"first_pass_expansions", r.statistics.first_pass_expansions},
                        {"first_pass_cell_tests", r.statistics.first_pass_cell_tests}, {"legs", r.statistics.legs},
                        {"calls_ms", calls_ms}}
                     .dump()
                << std::endl;
    }
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "route_requests: " << error.what() << "\n";
    return 2;
  }
}
