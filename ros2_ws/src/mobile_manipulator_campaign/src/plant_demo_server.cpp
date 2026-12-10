// The MuJoCo plant's demo server (MuJoCo plant plan Task 9): a session behind one TCP client.
//   plant_demo_server [--port 7700] [--profile FILE] --mode ideal|realistic [--b5-only] [--lidar] [--log FILE]
//                     [--routes recorded|lattice] [--no-prediction] [--perception given|perceived] [--stop-check]
// Campaign revision (checkpoint 2): --perception perceived (with --lidar and --routes lattice) and --stop-check, as
// plant_campaign's: the planners learn the scenario's unknown obstacles through the lidar, and every command passes
// the whole-body stop check. The options are parsed by parse_demo_options (demo_server.cpp).
// Spec 4B-2: B5's Prediction frames are made unless --no-prediction (in the --log file too), and sent only to a client
// whose hello accepts them.
// Spec 4C: --log FILE keeps one run log per session: FILE, then FILE-2, -3... (an existing file is never overwritten).
// Spec 2 Task 8: --routes lattice serves a generated-route session; clients send submit_goal / schedule_goal /
// request_replan, and the session runs on while idle. A disconnect pauses the run (the demo's policy).
#include <atomic>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <string>

#include "mobile_manipulator_campaign/demo_server.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmp = mobile_manipulator_plant;

namespace
{
std::atomic<bool> stop{false};
void on_signal(int) { stop = true; }
}  // namespace

int main(int argc, char ** argv)
{
  try {
    mmc::DemoOptions o = mmc::parse_demo_options(argc, argv);
    o.session.provenance = mmc::git_provenance();
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    std::signal(SIGHUP, on_signal);  // spec 4C: a closed terminal ends the server cleanly, its log complete
    mmc::DemoServer server(o);
    std::cout << "plant_demo_server: listening on port " << server.port() << " ("
              << (o.session.mode == mmp::PlantMode::Realistic ? "realistic" : "ideal")
              << (o.session.perception == mmc::PerceptionCondition::Perceived ? ", perceived" : "")
              << (o.session.stop_check ? ", stop check" : "") << ")" << std::endl;
    server.serve(stop);
    std::cout << "plant_demo_server: stopped (" << server.dropped() << " frames dropped)" << std::endl;
    return 0;
  } catch (const std::exception & e) {
    std::cerr << "plant_demo_server: " << e.what() << "\n";
    return 1;
  }
}
