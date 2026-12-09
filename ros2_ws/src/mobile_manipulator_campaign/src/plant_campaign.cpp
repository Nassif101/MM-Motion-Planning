// One campaign run on the MuJoCo plant (MuJoCo plant plan Task 8): a cell through a Session to its end (every recorded
// goal in order with a bag, else the scenario's start and goal), DIR/summary.json and DIR/run.mmlog.
//   plant_campaign --scenario NAME [--bag DIR] --mode ideal|realistic [--b5-only] [--medium-config FILE] [--seed N]
//                  [--lidar] [--profile FILE] [--timeout-s T] [--profile-timing] [--stall-s 45] [--cell NAME] --out DIR
//                  [--perception given|perceived] [--map-error BOX:DX,DY ...] [--scan-decimation N] [--stop-check] [--movers-no-yield] [--worker-policy | --no-worker-policy]
//                  [--routes recorded|lattice] [--goals FILE] [--sim-time-limit S] [--prediction] [--seed-detail]
//                  [--fork-at T --fork-set KEY=VALUE ... [--fork-cycles N]] [--iteration-budget N (default 30; 0: the time cap only)]
// Spec 4B-2: --prediction adds B5's Prediction frames to the run log (off by default; the run is unchanged).
//   plant_campaign --print-routing-fingerprint [--route-approach FILE] (the routing inputs' fingerprint of this build,
//                  for resume)
// Passage approach (2026-12-03): --route-approach FILE (with --routes lattice) plans routes through narrow passages with
// the file's settings (routing_inputs.hpp load_approach_settings).
// Spec 2 Task 8: --routes lattice plans the routes with the Smac Lattice port (no bag): the scenario's destination, or
// the goal script's goals (--goals, goal_script.hpp); the run ends by the script's policy or --sim-time-limit.
#include <cmath>
#include <filesystem>
#include <optional>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "mobile_manipulator_campaign/campaign_args.hpp"
#include "mobile_manipulator_campaign/goal_script.hpp"
#include "mobile_manipulator_campaign/routing_inputs.hpp"
#include "mobile_manipulator_campaign/session.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmp = mobile_manipulator_plant;

int main(int argc, char ** argv)
{
  try {
    // plant_campaign [--b5-config FILE] --print-config-tracking-model: the tracking model the B5 config names, as B5's
    // loader resolves it ("" for none), then exit (E2 final review C3: the ensemble scripts decide from it)
    for (int i = 1; i < argc; ++i)
      if (std::string(argv[i]) == "--print-config-tracking-model") {
        std::string b5;
        for (int j = 1; j + 1 < argc; ++j)
          if (std::string(argv[j]) == "--b5-config") b5 = argv[j + 1];
        std::cout << mmc::config_tracking_model(b5) << "\n";
        return 0;
      }
    // plant_campaign --print-routing-fingerprint: the routing inputs' fingerprint as a lattice run of this build would
    // record it (its summary's `routing`), then exit; resume compares the two (Task 9 review I5, I6)
    for (int i = 1; i < argc; ++i)
      if (std::string(argv[i]) == "--print-routing-fingerprint") {
        mmc::SessionConfig probe;
        probe.generated_routes = true;
        probe.auto_goal = false;
        for (int j = 1; j < argc; ++j)
          if (std::string(argv[j]) == "--route-approach") {
            if (j + 1 == argc) throw std::invalid_argument("--route-approach needs a value");
            probe.routing_search.approach = mmc::load_approach_settings(argv[j + 1]);
          }
        mmc::Session session(probe);
        session.reset("v2_open_yard_nav", "", std::nullopt, 1);
        std::cout << session.summary().at("routing").dump() << "\n";
        return 0;
      }
    return mmc::run_campaign(mmc::parse_campaign_args(argc, argv));  // spec 3 Task 5: campaign_args.hpp
  } catch (const std::exception & e) {
    std::cerr << "plant_campaign: " << e.what() << "\n";
    return 1;
  }
}
