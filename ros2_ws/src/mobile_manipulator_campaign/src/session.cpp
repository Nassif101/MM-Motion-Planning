#include "mobile_manipulator_campaign/session.hpp"
#include "mobile_manipulator_campaign/goal_records.hpp"

#include <openssl/evp.h>

#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <sstream>

#include <sys/resource.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>

#include "mobile_manipulator_campaign/scenario_setup.hpp"
#include "mobile_manipulator_campaign/routing_inputs.hpp"
#include "mobile_manipulator_geometry/footprint_projection.hpp"
#include "mobile_manipulator_geometry/polygon_ops.hpp"
#include "mobile_manipulator_medium/bench_setup.hpp"
#include "mobile_manipulator_mpc/tracking_model.hpp"
#include "mobile_manipulator_mpc/replay.hpp"
#include "mobile_manipulator_mpc/replay_bag.hpp"
#include "mobile_manipulator_perception/route_layer.hpp"
#include "mobile_manipulator_plant/frames.hpp"
#include "mobile_manipulator_plant/model_builder.hpp"
#include "mobile_manipulator_routing/smac/collision_checker.hpp"
#include "mobile_manipulator_routing/smac/node_lattice.hpp"
#include "mobile_manipulator_routing/smac/smoother.hpp"

namespace mobile_manipulator_campaign
{
std::string free_log_path(const std::string & path)
{
  namespace fs = std::filesystem;
  const fs::path p(path);
  if (!fs::exists(p)) return path;
  for (int n = 2;; ++n) {
    const fs::path candidate = p.parent_path() / (p.stem().string() + "-" + std::to_string(n) + p.extension().string());
    if (!fs::exists(candidate)) return candidate.string();
  }
}

namespace mmd = mobile_manipulator_medium;
namespace mmm = mobile_manipulator_mpc;
namespace mmp = mobile_manipulator_plant;
namespace routing = mobile_manipulator_routing;

namespace
{
// E1's Plans trace: [name, merit, feasible 0/1, progress_m, merged 0/1] per seed (SeedStats without its timings; merged:
// its solution is an earlier seed's, CP1). Medium diagnosis Task 1, with `detail`: then slack, collision_m, torque,
// speed_mps, hull, iterations, converged 0/1, resumed 0/1, homotopy, deepest_link, deepest_obstacle, deepest_distance,
// deepest_t (NaN as null), interrupted 0/1 (the cap cut the seed short: dropped this cycle; review I1), cost_terms (an object; Task 4b)
nlohmann::json seed_rows(const std::vector<mmd::SeedStats> & seeds, bool detail)
{
  nlohmann::json rows = nlohmann::json::array();
  for (const auto & st : seeds) {
    nlohmann::json row = {st.name, st.merit, st.feasible ? 1 : 0, st.progress_m, st.merged ? 1 : 0};
    if (detail) {
      const auto & v = st.violations;
      for (const nlohmann::json & field :
           {nlohmann::json(st.slack), nlohmann::json(v.collision_m), nlohmann::json(v.torque), nlohmann::json(v.speed_mps),
            nlohmann::json(v.hull), nlohmann::json(st.iterations), nlohmann::json(st.converged ? 1 : 0),
            nlohmann::json(st.resumed ? 1 : 0), nlohmann::json(st.homotopy), nlohmann::json(v.deepest_link),
            nlohmann::json(v.deepest_obstacle), nlohmann::json(v.deepest_distance), nlohmann::json(v.deepest_t),
            nlohmann::json(st.interrupted ? 1 : 0), nlohmann::json(st.cost_terms)})
        row.push_back(field);
    }
    rows.push_back(row);
  }
  return rows;
}

// SHA-256 of a file's bytes, lowercase hex ("" when it cannot be read): the Hello's provenance (spec Section 6.4)
std::string sha256_file(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) return "";
  const std::string bytes(std::istreambuf_iterator<char>(in), {});
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int n = 0;
  EVP_Digest(bytes.data(), bytes.size(), digest, &n, EVP_sha256(), nullptr);
  std::ostringstream hex;
  for (unsigned int i = 0; i < n; ++i) hex << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(digest[i]);
  return hex.str();
}
}  // namespace
using json = nlohmann::json;

namespace
{
constexpr double kCycleS = 0.02;  // B5's period (50 Hz)
constexpr double kRowTracePeriodS = 0.1;  // E3 Task 1: one row trace per 0.1 s of the plant's clock
constexpr double kStallBaseM = 0.05, kStallYawRad = 0.1, kStallJointRad = 0.05;  // what counts as progress
// Turn in place before driving when the route starts this far from the base's heading: RPP's
// rotate_to_heading_min_angle in the Nav2 baselines (nav2_controllers.yaml). F2's plan cannot start with a turn on
// the spot; B5 turns in place through the stationary route's heading goal (Task 5).
constexpr double kTurnFirstRad = 0.785;

double now_s() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
// Perception Task 4 review M1: how far along the tracked route its index may move in one tick (the robot covers about
// 5 mm of it; 0.25 m lets the index catch up after a corner cut and stays within the robot's own length)
constexpr double kRouteIndexWindowM = 0.25;
// the adoption connector shorter than this is not a leg of its own (the first direction of travel is taken from the
// route's first point further than this as well, see advance_search)
constexpr double kConnectorDirectM = 1e-3;

std::vector<float> floats(const Eigen::VectorXd & v) { return std::vector<float>(v.data(), v.data() + v.size()); }

json finite_or_null(double v) { return std::isfinite(v) ? json(v) : json(nullptr); }

std::string hostname()
{
  char name[256] = "";
  gethostname(name, sizeof(name) - 1);
  return name;
}
}  // namespace

namespace
{
json map_error_json(const std::vector<MapErrorOffset> & offsets)
{
  json out = json::array();
  for (const MapErrorOffset & offset : offsets) out.push_back({{"box", offset.box}, {"dx", offset.dx}, {"dy", offset.dy}});
  return out;
}
}  // namespace

Session::Session(SessionConfig config) : config_(std::move(config))
{
  // E3 Task 1 (review I1): the row trace's analysis needs the command sent each cycle and the tracking estimate
  // (diag_cmd, diag_track), which the diagnostics carry: a traced run records both
  if (config_.row_trace_all_stages) config_.row_trace = true;
  if (config_.row_trace) config_.diagnostics = true;
  const std::string share = mmd::package_share("mobile_manipulator_plant");
  profile_path_ = config_.profile.empty() ? share + "/robots/mobile_manipulator/profile.yaml" : config_.profile;
  site_mjcf_ = share + "/models/site_v2.xml";
  if (config_.scan_decimation < 1) throw std::invalid_argument("Session: scan_decimation must be at least 1");
  if (config_.perception == PerceptionCondition::Perceived && !config_.lidar)
    throw std::invalid_argument("Session: the perceived condition needs the lidar");
  for (const MapErrorOffset & offset : config_.map_error)
    if (offset.box.empty() || !std::isfinite(offset.dx) || !std::isfinite(offset.dy))
      throw std::invalid_argument("Session: a map error names a box and finite offsets");
  if (config_.generated_routes && (!config_.routing_budget.expansions || !config_.routing_budget.cell_tests))
    throw std::invalid_argument("Session: generated routing needs positive per-tick work budgets");
  fork_ = parse_fork(config_.fork);
}

Session::ForkSettings Session::parse_fork(const ForkConfig & fork)
{
  ForkSettings f;
  if (!fork.active()) {
    if (!fork.set.empty() || fork.cycles != 0) throw std::invalid_argument("Session: fork settings need a fork time");
    return f;
  }
  if (fork.cycles < 0) throw std::invalid_argument("Session: fork cycles must be >= 0");
  auto number = [](const std::string & key, const std::string & text) {
    size_t used = 0;
    double v = 0.0;
    try {
      v = std::stod(text, &used);
    } catch (const std::exception &) {
      used = 0;
    }
    if (used != text.size() || !std::isfinite(v)) throw std::invalid_argument("Session: fork " + key + "=" + text + ": not a number");
    return v;
  };
  auto positive_int = [&](const std::string & key, const std::string & text) {
    const double v = number(key, text);
    if (v < 1.0 || v != std::floor(v)) throw std::invalid_argument("Session: fork " + key + " must be an integer > 0");
    return static_cast<int>(v);
  };
  for (const auto & [key, text] : fork.set) {
    if (key == "iteration_budget") f.iteration_budget = positive_int(key, text);
    else if (key == "max_iter") f.max_iter = positive_int(key, text);
    else if (key == "waiting_iterations") f.waiting_iterations = positive_int(key, text);
    else if (key == "medium_arm_margin") {
      const double v = number(key, text);
      if (!(v > 0.0)) throw std::invalid_argument("Session: fork " + key + " must be positive");
      f.medium_arm_margin = v;
    } else if (key == "b5_arm_margin") {
      // Task 4 review I1: the realistic plant's arm hold (ArmCommandPath) keeps its own collision model at the
      // installed margin, so a forked B5 margin would differ between the plant modes
      throw std::invalid_argument("Session: fork b5_arm_margin is not supported (the plant's arm hold keeps its margin)");
    } else if (key == "b5_max_infeasible_s") {
      const double v = number(key, text);
      if (!(v == -1.0 || v >= 0.0)) throw std::invalid_argument("Session: fork b5_max_infeasible_s: -1 (off) or >= 0");
      f.b5_max_infeasible_s = v;
    } else if (key == "skid") {  // Phase 5B Task 2: F2's cost of body-frame lateral (sideways) base velocity
      const double v = number(key, text);
      if (!(v >= 0.0)) throw std::invalid_argument("Session: fork skid must be >= 0");
      f.skid = v;
    } else if (key == "b5_medium_speed_index") {  // Phase 5B Task 2: B5 reads F2's plans by arc or by time
      if (text != "arc" && text != "time" && text != "trajectory")
        throw std::invalid_argument("Session: fork b5_medium_speed_index: arc, time or trajectory");
      f.b5_medium_speed_index = text == "time"         ? mobile_manipulator_mpc::MediumSpeedIndex::Time
                                : text == "trajectory" ? mobile_manipulator_mpc::MediumSpeedIndex::Trajectory
                                                       : mobile_manipulator_mpc::MediumSpeedIndex::Arc;
    } else if (key == "medium_plan_extra") {  // review-fixes: F2 plans every collision row at B5's margins + this
      const double v = number(key, text);
      if (!(v >= 0.0)) throw std::invalid_argument("Session: fork medium_plan_extra must be >= 0");
      f.medium_plan_extra = v;
    } else if (key == "b5_medium_feasibility") {  // review-fixes: B5 judges F2's plans by its status or its own margins
      if (text != "status" && text != "b5") throw std::invalid_argument("Session: fork b5_medium_feasibility: status or b5");
      f.b5_medium_feasibility =
        text == "b5" ? mobile_manipulator_mpc::MediumFeasibility::B5 : mobile_manipulator_mpc::MediumFeasibility::Status;
    } else if (key == "b5_heading_weight") {  // review-fixes: B5's heading weight (weights.heading)
      const double v = number(key, text);
      if (!(v >= 0.0)) throw std::invalid_argument("Session: fork b5_heading_weight must be >= 0");
      f.b5_heading_weight = v;
    } else if (key == "full_every_cycle") {
      if (text != "0" && text != "1") throw std::invalid_argument("Session: fork full_every_cycle: 0 or 1");
      f.full_every_cycle = text == "1";
    } else if (key == "seeds") {
      std::vector<std::string> names;
      std::stringstream in(text);
      for (std::string name; std::getline(in, name, ',');)
        if (!name.empty()) names.push_back(name);
      if (names.empty()) throw std::invalid_argument("Session: fork seeds: no seed");
      f.seeds = names;
    } else {
      throw std::invalid_argument("Session: unknown fork key " + key);
    }
  }
  return f;
}

void Session::plan_for_workers(double t, mmd::ClosedLoopStepper & stepper)
{
  // Phase 5C Task 4 (design D1, D3): every cycle, who the workers are and which of them stand still (the policy),
  // then what F2 keeps clear for them: a walking worker's strips and box, a standing worker's box, the slow zones. B5
  // and the stop check keep the stepper's own world. Every cycle, not only before a medium plan: the stepper's hold
  // (a worker's strip over the robot, a worker stopped in front of it) reads these boxes each cycle. The world is the
  // stepper's as of the cycle before (its movers and the perception's update are applied inside the step).
  const mmd::MediumConfig & mc = case_.bench->config();
  PolicyInput in;
  in.t = t;
  in.workers = mmd::workers_of(stepper.world(), t);
  // the route the robot is on: the drive leg's while it turns onto it; the last one tracked while a new one is planned
  const mmm::Route & route = drive_leg_ ? drive_leg_->route : stepper.route();
  // (the whole-branch review's I1) only the route of the goal the stepper executes: a goal that has ended, or a new
  // one that has no route yet, has no way a worker could stand in (the old goal's route went on making its blocks,
  // and the new goal's first route was judged against what was left of the old one)
  bool own_route = true;
  if (config_.generated_routes && goal_manager_) {
    const auto & goal = goal_manager_->current();
    own_route = goal && goal->search_token.goal == executing_goal_id_ &&
                (goal->state == GoalState::Planning || goal->state == GoalState::Tracking);
  }
  if (own_route && !route.is_stationary()) {  // the route ahead of the robot, to the policy's reach and a little beyond
    const double s0 = route.project_range(plant_->state().head<2>(), 0.0, route.length()).s;
    const double s1 = std::min(route.length(), s0 + mc.workers.reach_m + 1.0);
    for (double at = s0; at < s1; at += 0.25) in.route_ahead.push_back(route.at(at));
    in.route_ahead.push_back(route.at(s1));
  }
  const PolicyOutput out = worker_policy_->update(in);
  mmd::WorkerPlanInputs inputs;
  inputs.grown_m = std::max(0.0, mc.workers.clearance_m - mc.arm_margin_m);
  inputs.reserved = mmd::reservations(in.workers, out.still, mc.workers, mc.arm_margin_m);
  inputs.slow = mmd::slow_zones(in.workers, out.still, mc.workers);
  stepper.set_worker_inputs(std::move(inputs));
  ++worker_plan_cycles_;
  worker_still_cycles_ += !out.still.empty();
  // Task 5: the blocks go into the route map (advance(), after this cycle); a "blocked" report likewise
  if (out.blocks_changed) {
    if (out.blocks.size() > worker_blocks_.size()) {
      ++worker_block_count_;
      if (std::isnan(first_block_s_)) first_block_s_ = t;
    }
    worker_blocks_ = out.blocks;
    worker_layer_dirty_ = true;
  }
  worker_policy_event_ = out.blocked_event;
  // I3 (design G2): the workers the long way was taken for have left: plan again, the short way may be open. Given
  // condition only: with perception the robot has turned away from the worker, and what it then sees of it is no
  // evidence that it left (the detour cell's smokes: the track of a worker standing for good, half hidden behind the
  // robot, wandered 0.8 m; the robot turned back to it twice). There the long way is kept
  if (out.resume && !feed_) worker_replan_pending_ = true;
  // what is left of the blocked route from where the robot is (the policy's "not much longer"); the robot holds
  // while the way is blocked, so this stands still. Infinite without such a route: whatever is found is taken.
  if (own_route && worker_policy_->blocked() && !route.is_stationary())
    blocked_remainder_m_ = std::max(0.0, route.length() - route.project_range(plant_->state().head<2>(), 0.0, route.length()).s);
}

// Phase 5C Task 5: the route map's observed layer: the perception's latest (the map's own without one) with the cells
// under every worker block Occupied.
std::vector<routing::Cell> Session::composed_route_layer() const
{
  std::vector<routing::Cell> cells = perception_layer_.empty() ? base_observed_ : perception_layer_;
  const routing::GridSnapshot & grid = *routing_inputs_->grid;
  const double res = grid.resolution();
  const routing::Point2 origin = grid.origin();
  for (const RouteBlock & block : worker_blocks_) {
    const int x0 = std::max(0, static_cast<int>(std::floor((block.center.x() - block.half.x() - origin.x) / res)));
    const int x1 = std::min(grid.width() - 1, static_cast<int>(std::floor((block.center.x() + block.half.x() - origin.x) / res)));
    const int y0 = std::max(0, static_cast<int>(std::floor((block.center.y() - block.half.y() - origin.y) / res)));
    const int y1 = std::min(grid.height() - 1, static_cast<int>(std::floor((block.center.y() + block.half.y() - origin.y) / res)));
    for (int y = y0; y <= y1; ++y)
      for (int x = x0; x <= x1; ++x) cells[static_cast<std::size_t>(y) * static_cast<std::size_t>(grid.width()) + static_cast<std::size_t>(x)] = routing::Cell::Occupied;
  }
  return cells;
}

// Phase 5C Task 5 (design D2, G1 step 4): while a standing worker blocks the robot's way, a search that ends without
// a route does not fail the goal. The policy is told (it reports "blocked" at the wait's end), and the search starts again when
// the map changes or after wait_s. The goal ends by its own deadline, or goes on when the worker leaves.
bool Session::worker_keeps_goal(const std::string & why)
{
  // only while a worker blocks the way of the route the robot is on (the Task 5 review: not for a block it has
  // passed, which stays in the map, nor for a goal that never had a way)
  if (!worker_policy_ || !worker_policy_->blocked()) return false;
  worker_policy_->no_route(time());
  worker_search_retry_at_ = time() + case_.bench->config().workers.wait_s;
  worker_search_failed_revision_ = routing_inputs_->grid->revision();
  ++worker_no_route_;
  event("worker_no_route", {{"reason", why}, {"blocks", worker_blocks_.size()}});
  if (backoff_report_owed_) {  // the back-off amendment (B4): backed off, and still no route: "blocked" after all
    backoff_report_owed_ = false;
    worker_blocked_pending_ = true;
  }
  search_.reset();
  adoption_check_.reset();
  return true;
}

// The back-off amendment (B1, B2). To go round a block the robot must be able to turn where it stands: the circle its
// footprint sweeps against the block's box. The block is drawn on the route map's grid and the search places its
// start on a cell's centre: two cells of room are "clear", less is "no room to turn".
namespace
{
constexpr double kBackoffClearCells = 2.0;
constexpr double kBackoffAgainM = 1.0;    // no second back-off before the robot is this far from where the last ended
constexpr double kBackoffMovedM = 0.01;   // less than this: nothing came of it
}  // namespace

double Session::worker_turn_room() const
{
  double room = std::numeric_limits<double>::infinity();
  if (worker_blocks_.empty() || !routing_inputs_ || !plant_) return room;
  const Eigen::Vector2d at = plant_->state().head<2>();
  for (const auto * polygon : {&routing_inputs_->footprint, &routing_inputs_->costmap_footprint}) {
    std::vector<Eigen::Vector2d> footprint;
    for (const auto & p : *polygon) footprint.emplace_back(p.x, p.y);
    for (const RouteBlock & block : worker_blocks_) room = std::min(room, turn_room(footprint, at, block.center, block.half));
  }
  return room;
}

bool Session::start_backoff()
{
  const mmd::WorkerConfig & w = case_.bench->config().workers;
  if (!config_.generated_routes || !goal_manager_ || backoff_ || !(w.backoff_m > 0.0)) return false;
  const auto & goal = goal_manager_->current();
  if (!goal || (goal->state != GoalState::Planning && goal->state != GoalState::Tracking)) return false;
  const Eigen::Vector2d at = plant_->state().head<2>();
  if (last_backoff_at_ && (at - *last_backoff_at_).norm() < kBackoffAgainM) return false;
  if (worker_turn_room() >= kBackoffClearCells * routing_inputs_->grid->resolution()) return false;
  backoff_ = Backoff{at};
  // on record from its first tick (the amendment's review): the state frames say "holding" while the robot backs
  event("worker_backoff_start", {{"room", worker_turn_room()}});
  search_.reset();  // a search from where the robot stands is of no use: it starts again where the back-off ends
  adoption_check_.reset();
  return true;
}

void Session::end_backoff(const std::string & why)
{
  const double travelled = (plant_->state().head<2>() - backoff_->from).norm();
  const double swung = stepper_ ? stepper_->backoff_swung() : 0.0;  // B10: the arm's swing before or between the backing
  worker_backoff_swing_rad_ += swung;
  event("worker_backoff", {{"m", travelled}, {"swung", swung}, {"why", why}, {"by", stepper_ ? stepper_->backoff_refusal() : ""}});
  backoff_.reset();
  last_backoff_at_ = plant_->state().head<2>();
  worker_search_retry_at_ = -std::numeric_limits<double>::infinity();  // B4: the route is searched again at once
  if (travelled < kBackoffMovedM) {  // refused before it moved: the report it took the place of
    backoff_report_owed_ = false;
    worker_blocked_pending_ = true;
    return;
  }
  ++worker_backoffs_;
  worker_backoff_m_ += travelled;
  backoff_replan_pending_ = true;
}

void Session::before_medium_plan(double t, mmd::ClosedLoopStepper & stepper)
{
  if (!config_.fork.active() || t < config_.fork.at - 1e-9) return;
  if (!fork_applied_t_) {  // once, on the objects that persist across steppers
    fork_applied_t_ = t;
    if (fork_.iteration_budget) medium_->set_iteration_budget(*fork_.iteration_budget);
    if (fork_.max_iter) medium_->set_max_iter(*fork_.max_iter);
    if (fork_.waiting_iterations) medium_->set_waiting_iterations(*fork_.waiting_iterations);
    if (fork_.medium_arm_margin) medium_->set_arm_margin(*fork_.medium_arm_margin);
    if (fork_.skid) medium_->set_skid_weight(*fork_.skid);
    if (fork_.seeds) medium_->set_pose_seeds(*fork_.seeds);
    if (fork_.medium_plan_extra) medium_->set_plan_extra(*fork_.medium_plan_extra);
  }
  // every cycle: a stepper built after the fork (a new goal or leg) takes it too
  if (fork_.b5_max_infeasible_s) stepper.set_b5_max_infeasible_s(*fork_.b5_max_infeasible_s);
  if (fork_.b5_medium_speed_index) stepper.set_b5_medium_speed_index(*fork_.b5_medium_speed_index);
  if (fork_.b5_medium_feasibility) stepper.set_b5_medium_feasibility(*fork_.b5_medium_feasibility);
  if (fork_.b5_heading_weight) stepper.set_b5_heading_weight(*fork_.b5_heading_weight);
  if (fork_.full_every_cycle) medium_->request_full_multistart();
}

void Session::after_medium_plan(double t, const mmd::PlanOutput & out)
{
  if (!fork_applied_t_ || t < *fork_applied_t_ - 1e-9) return;
  fork_wall_s_.push_back(out.solve_s);
  fork_deadline_cuts_ += out.deadline_cut ? 1 : 0;
  if (config_.fork.cycles > 0 && ++fork_plans_ >= config_.fork.cycles) fork_done_ = true;
}

Session::~Session() = default;

const mmm::World * Session::world() const { return stepper_ ? &stepper_->world() : nullptr; }

std::shared_ptr<const routing::GridSnapshot> Session::routing_grid() const
{
  return routing_inputs_ ? routing_inputs_->grid : nullptr;
}

std::vector<std::string> Session::list_scenarios()
{
  const YAML::Node root = YAML::LoadFile(mmd::package_share("mobile_manipulator_navigation") + "/config/scenarios_site_v2.yaml");
  std::vector<std::string> names;
  for (const auto & item : root["scenarios"]) names.push_back(item.first.as<std::string>());
  return names;
}

void Session::reset(const std::string & scenario, const std::string & bag, std::optional<mmp::Pose2> start, uint64_t seed)
{
  prediction_cycles_ = 0;  // spec 4B-2 Task 1 review M3: the one-in-five phase starts with each run
  if (config_.generated_routes && !bag.empty())
    throw std::invalid_argument("Session: generated routes do not accept recorded bags");
  // Perception plan Task 1: a recorded route was planned by Nav2 with every obstacle visible
  if (config_.perception == PerceptionCondition::Perceived && !bag.empty())
    throw std::invalid_argument("Session: the perceived condition does not take recorded routes (a bag)");
  // everything that can throw (an unknown scenario, a bag that cannot be read, a scenario outside the V2 site, the
  // profile) is built into locals first: a failed reset leaves the previous run whole (final review)
  ClosedLoopCase c = make_case(scenario, bag, config_.medium_config, config_.b5_config);
  // phase 5C Task 4: the worker policy, on by the session's switch or the medium config's
  std::unique_ptr<WorkerPolicy> worker_policy;
  if (config_.medium && config_.worker_policy.value_or(c.bench->config().workers.policy))
    worker_policy = std::make_unique<WorkerPolicy>(c.bench->config().workers);
  // Phase 5B Task 2a review I3: B5's trajectory index reads F2's plan by time and needs its time samples (sample_dt);
  // the arc (and time) index must not get them (index_at would pick among timed samples at one arc position). The
  // fork's index too: with time samples the run before a fork to trajectory is itself a mismatch.
  if (config_.medium) {
    const bool timed = c.bench->config().sample_dt > 0.0;
    auto paired = [&](mobile_manipulator_mpc::MediumSpeedIndex index) {
      return (index == mobile_manipulator_mpc::MediumSpeedIndex::Trajectory) == timed;
    };
    if (!paired(c.b5_config.medium_speed_index) ||
        (fork_.b5_medium_speed_index && (!paired(*fork_.b5_medium_speed_index) || timed)))
      throw std::invalid_argument(
        "Session: medium_speed_index trajectory and the medium config's sample_dt > 0 go together (Phase 5B)");
  }
  const std::string b5_sha = sha256_file(b5_config_path(config_.b5_config));
  if (config_.tracking_model == "none") {  // E2 Task 7: the run's tracking model and its online correction
    // the unicycle: no correction either (final review C2: an estimator would learn a turn map onto the identity
    // prior); a correction asked for with "none" contradicts it
    if (config_.tracking_adaptation >= 1)
      throw std::invalid_argument("--tracking-model none is the unicycle: it takes no --tracking-adaptation on|gain");
    c.b5_config.tracking_model.clear();
    c.b5_config.tracking = mmm::TrackingModel{};
    c.b5_config.tracking_adaptation = false;
  } else if (!config_.tracking_model.empty()) {
    c.b5_config.tracking = mmm::load_tracking_model(config_.tracking_model);  // throws on a missing or bad file
    c.b5_config.tracking_model = config_.tracking_model;
  } else if (c.b5_config.tracking_model.empty()) {
    // E2 Task 11 (CP4, user 2026-11-14): a plant run whose B5 config names no model predicts with the installed
    // MuJoCo model and corrects its turn gain alone (the ROS node keeps its config's identity until E5)
    c.b5_config.tracking_model = mmd::package_share("mobile_manipulator_mpc") + "/config/tracking_model_mujoco.yaml";
    c.b5_config.tracking = mmm::load_tracking_model(c.b5_config.tracking_model);
    if (config_.tracking_adaptation < 0) {
      c.b5_config.tracking_adaptation = true;
      c.b5_config.tracking_adapt_sideslip = false;
    }
  }
  if (config_.tracking_adaptation >= 0) c.b5_config.tracking_adaptation = config_.tracking_adaptation >= 1;
  if (config_.tracking_adaptation == 2) c.b5_config.tracking_adapt_sideslip = false;  // Task 10c: the turn gain alone
  const std::string tracking_sha =
    c.b5_config.tracking_model.empty() ? std::string() : sha256_file(c.b5_config.tracking_model);
  std::vector<Goal> goals_new;
  if (!bag.empty()) {  // every recorded goal in order (make_case took the first one's route and start)
    std::array<std::string, 6> joints;
    for (int i = 0; i < 6; ++i) joints[i] = mmm::kArmJoints[i];
    for (const auto & g : mission_goals(mmm::read_recording(bag, joints).goals)) goals_new.push_back({mmm::Route(g.points), g.goal});
  } else if (!config_.generated_routes) {
    goals_new.push_back({c.route, c.goal});
  }
  mmm::State start_new = c.start;
  if (start) start_new.head<3>() << start->x, start->y, start->yaw;
  const StartPerturbation perturbed = perturbed_start(start_new, seed, config_.perturb_start, config_.start_nudge_rad);
  start_new = perturbed.start;
  const Eigen::Vector3d perturbation = perturbed.perturbation;
  const auto & bench = *c.bench;
  const auto profile = mmp::load_profile(profile_path_, [](const std::string & p) { return mmd::package_share(p); });
  std::unique_ptr<SessionPlant> plant = config_.plant_factory ? config_.plant_factory(profile, site_mjcf_, config_.mode)
                                                              : std::make_unique<MujocoPlant>(profile, site_mjcf_, config_.mode);
  if (!plant) throw std::invalid_argument("Session: the plant factory gave no plant");
  plant->configure_arm_path(bench.limits(), c.b5_config, bench.primitives());
  // Perception plan Task 1: the scenario's obstacles follow the site's boxes in the scene (mmm::load_scene). The
  // planners' world and the route map take them all (given) or the known ones (perceived); the plant always gets
  // every box, a map error moving its copy of a known scenario box only.
  const mmm::Scene & scene = bench.scene();
  const std::size_t obstacle_count =
    scene.scenario ? scene.scenario->value("obstacles", mobile_manipulator_navigation::Json::array()).size() : 0;
  const std::size_t site_count = scene.boxes.size() - obstacle_count;
  const bool perceived = config_.perception == PerceptionCondition::Perceived;
  std::vector<mobile_manipulator_navigation::Box> planner_boxes, route_additions;
  for (std::size_t i = 0; i < scene.boxes.size(); ++i) {
    if (perceived && !scene.box_known.at(i)) continue;
    planner_boxes.push_back(scene.boxes[i]);
    if (i >= site_count) route_additions.push_back(scene.boxes[i]);
  }
  mmm::World planner_world;
  planner_world.set_static(planner_boxes);
  mmp::ScenarioSetup setup = scenario_setup(scene, scenario);
  for (const MapErrorOffset & offset : config_.map_error) {
    std::size_t index = scene.boxes.size();
    for (std::size_t i = site_count; i < scene.boxes.size(); ++i)
      if (scene.boxes[i].name == offset.box) index = i;
    if (index == scene.boxes.size() || !scene.box_known.at(index))
      throw std::invalid_argument("Session: map error: " + offset.box + " is not a known obstacle of scenario " + scenario +
                                  " (the site's own boxes are part of the plant's site model)");
    setup.boxes.at(index).center.x() += offset.dx;
    setup.boxes.at(index).center.y() += offset.dy;
  }
  double timeout = config_.timeout_s > 0.0 ? config_.timeout_s : 120.0;
  if (config_.timeout_s <= 0.0 && bench.scene().scenario && bench.scene().scenario->contains("timeout_s"))
    timeout = bench.scene().scenario->at("timeout_s").get<double>();
  plant->reset(setup, start_new, seed);
  plant->set_feed_movers(!perceived);
  plant->set_movers_yield(config_.movers_yield);  // Task 9's stress case when false
  if (config_.lidar) plant->enable_lidar();
  auto b5 = mmm::build_controller(c.b5_config, bench.limits(), bench.urdf(), bench.payload(), 50.0, config_.diagnostics,
                                 config_.row_trace ? kRowTracePeriodS : 0.0, config_.row_trace_all_stages);
  auto medium = std::make_unique<mmd::MediumPlanner>(bench.planner());
  medium->set_iteration_budget(config_.iteration_budget);
  if (config_.iteration_budget > 0) medium->set_solve_cap_s(10.0);  // a budget alone cuts the cycles
  medium->set_record_cost_terms(config_.seed_detail);  // Task 4b: the cost split in the seed rows
  if (fork_.seeds) {  // medium diagnosis Task 4: the fork's seed names, against this planner's config
    const auto & names = medium->problem().config().seeds;
    for (const auto & name : *fork_.seeds)
      if (name == "previous" || std::find(names.begin(), names.end(), name) == names.end())
        throw std::invalid_argument("Session: fork seeds: " + name + " is not a pose seed");
  }
  if (fork_.medium_arm_margin && *fork_.medium_arm_margin > medium->problem().config().base_margin_m)  // review M1
    throw std::invalid_argument("Session: fork medium_arm_margin above the medium planner's base margin");
  const auto posture = mmm::posture_targets(bench.payload(), c.b5_config.comfort_pose, c.b5_config.posture_mode,
                                            c.b5_config.tight_poses);
  // the model the plant built: the wheels model only in realistic mode on a wheels profile (Plant::reset)
  const std::string model_path = config_.mode == mmp::PlantMode::Realistic && profile.base_model == mmp::BaseModel::Wheels
                                   ? profile.model_wheels_path
                                   : profile.model_path;

  std::unique_ptr<RoutingInputs> routing_inputs;
  std::unique_ptr<routing::FootprintChecker> routing_checker, clearing_footprint;
  std::shared_ptr<routing::RoutePlanner> routing_planner;
  std::unique_ptr<mmd::ClosedLoopStepper> idle_stepper;
  double routing_setup_s = 0.0;
  std::optional<routing::SearchConfiguration> routing_configuration;
  if (config_.generated_routes) {
    const double setup0 = now_s();
    routing_inputs = std::make_unique<RoutingInputs>(load_routing_inputs(
      mmd::package_share("mobile_manipulator_navigation"), bench.urdf(), bench.payload(),
      config_.routing_map, config_.routing_primitives, route_additions));
    routing_checker = std::make_unique<routing::FootprintChecker>(routing_inputs->grid, routing_inputs->footprint);
    // The Smac Lattice port with the Lattice block of nav2_global_planning.yaml and the global costmap's settings.
    // Building it validates the configuration before a live session is replaced; invalid starts and goals are typed
    // search outcomes.
    auto search_configuration = config_.routing_search;
    search_configuration.lattice = routing_inputs->lattice;
    search_configuration.costmap = routing_inputs->costmap;
    routing::smac::Footprint costmap_footprint;
    for (const auto & p : routing_inputs->costmap_footprint) costmap_footprint.push_back({p.x, p.y});
    routing_planner = std::make_shared<routing::RoutePlanner>(routing_inputs->grid, costmap_footprint,
      routing_inputs->footprint, search_configuration);
    routing_setup_s = now_s() - setup0;
    routing_configuration = search_configuration;
    if (perceived || worker_policy) {  // phase 5C Task 5: the worker layer clears the robot's own cells the same way
      // Review I1: the polygon of the cells cleared under the robot: the validation footprint grown by the costmap's
      // footprint padding (Smac's pose check) or by the swept check's dilation of a motion's first sample (at most the
      // sampling step along each axis: sqrt(2) of it along a normal). At the robot's pose it covers the swept check of
      // a pose there. A search does not test its start there (route-layer reviews I-A, I-1): the validation's first
      // pose and the connector have the lattice heading, and Smac tests at its collision checker's heading with the
      // footprint at the cell's centre; for a search's start the polygon is turned through those (search_start_cells).
      // That covers the start pose's own tests. By design it does not cover (route-layer-3 review m4) the turning
      // primitives' first poses at their own bins (the tested heading +- 5 degrees) when they stay in the start cell,
      // nor the rotation primitives' end poses at the cell's centre at the neighbours' bins: an obstacle there costs
      // the search those primitives, not its start. Nor does it cover what a plan's first primitive sweeps beyond that
      // turn (review m3). Smac tests a pose by the footprint's outline at the cell's centre and a 5-degree bin, the
      // swept validation by the exact footprint at the plan's poses, so beside a body Smac can accept a first arc that
      // the validation refuses at a cell 10 to 14 cm beyond the hull. The refusal's re-plan raises that cell's
      // neighbours below lethal to lethal; some are cells Smac tests the start's first motions on, and the re-plan
      // ended start_occupied (17 of 120 probed poses beside a body, 13 of them reached before the turn and the cell's
      // centre were cleared). Routing's Leg::retry no longer makes a mark that leaves the start no valid first motion
      // (route-layer-4 review I-2): 117 of the 120 reach the goal (16 of them with the body touching the hull from the
      // start), 1 is rejected, 2 end otherwise; without the turn cleared, 83 reached.
      const double grown = std::max(routing_inputs->costmap.footprint_padding,
                                    std::sqrt(2.0) * search_configuration.max_point_step_m);
      mobile_manipulator_geometry::Polygon hull;
      for (const auto & p : routing_inputs->footprint) hull.push_back({p.x, p.y});
      routing::Polygon polygon;
      for (const auto & p : mobile_manipulator_geometry::offset_outward(mobile_manipulator_geometry::convex_hull(hull), grown))
        polygon.push_back({p[0], p[1]});
      clearing_footprint = std::make_unique<routing::FootprintChecker>(routing_inputs->grid, std::move(polygon));
    }
    mmd::ClosedLoopOptions options = loop_options();
    options.timeout_s = timeout;
    options.start_time_s = 0.0;
    if (config_.iteration_budget > 0) options.fixed_latency_s = bench.config().solve_cap_s;
    const auto idle = mmm::Route::stationary(start_new.head<2>(), start_new(2));
    idle_stepper = std::make_unique<mmd::ClosedLoopStepper>(*b5, *medium, c.b5_config, posture, idle,
      mobile_manipulator_navigation::Pose2{start_new(0), start_new(1), start_new(2)}, *plant,
      planner_world, bench.primitives(), options);
  }

  // Perception plan Task 4: the perceived condition's pipeline: the robot's own primitives and kinematics for the
  // self-filter, the planners' known boxes for the map subtraction, the route planner's grid for the route layer
  std::unique_ptr<mobile_manipulator_perception::Perception> perception;
  std::unique_ptr<PerceptionFeed> feed;
  if (perceived) {
    namespace mper = mobile_manipulator_perception;
    const mper::PerceptionConfig pc;
    std::array<std::string, 6> joints;
    for (int i = 0; i < 6; ++i) joints[i] = mmm::kArmJoints[i];
    auto kinematics = std::make_shared<const mobile_manipulator_geometry::FootprintProjector>(
      bench.urdf(), mobile_manipulator_geometry::payload_from_json(bench.payload()));
    perception = std::make_unique<mper::Perception>(
      pc, mper::SelfFilter(bench.primitives(), std::move(kinematics), joints, pc.self_tolerance_m),
      mper::MapSubtraction(planner_boxes, pc.map_tolerance_m), routing_inputs ? routing_inputs->grid : nullptr);
    feed = std::make_unique<PerceptionFeed>(pc.latency_s);
  }
  // Perception plan Task 5: what the planners were not told, as the plant has it (the unknown obstacles; a known box
  // the map error moved), for the audit of the perception's output
  std::unique_ptr<PerceptionAudit> audit;
  if (perceived) {
    std::vector<TrueObstacle> hidden;
    for (std::size_t i = site_count; i < scene.boxes.size(); ++i) {
      const bool moved = std::any_of(config_.map_error.begin(), config_.map_error.end(),
                                     [&](const MapErrorOffset & offset) { return offset.box == scene.boxes[i].name; });
      if (scene.box_known.at(i) && !moved) continue;
      // the scenario's box where the plant's copy stands (a map error moves the copy's centre)
      hidden.push_back(true_obstacle(scene.boxes[i], setup.boxes.at(i).center, plant->scenario_geom(scene.boxes[i].name)));
    }
    // Task 9: the movers, judged against the tracks
    std::vector<TrueMover> movers;
    const auto geoms = plant->mover_geoms();
    for (const auto & m : setup.movers) {
      const auto it = std::find_if(geoms.begin(), geoms.end(), [&](const auto & g) { return g.first == m.name; });
      movers.push_back({m.name, m.size, it == geoms.end() ? -1 : it->second});
    }
    audit = std::make_unique<PerceptionAudit>(std::move(hidden), 0.15, std::move(movers));
  }

  // perception plan Task 7: the stop check, with the bounds stop_check_config() gives (built here: nothing below throws)
  std::unique_ptr<mmm::StopCheck> stop_check;
  if (config_.stop_check) {
    mmm::StopCheckConfig bounds = mmm::stop_check_config(c.b5_config, c.bench->limits(), kCycleS,
      std::max(profile.base_command_delay_s, profile.arm_command_delay_s));
    if (config_.stop_check_margin_m >= 0.0) bounds.margin_m = config_.stop_check_margin_m;
    stop_check = std::make_unique<mmm::StopCheck>(b5->collision(), bounds);
  }

  // commit: nothing below throws before the run starts (the stepper goes first: it refers to b5_, medium_, plant_)
  stepper_.reset();
  stop_check_ = std::move(stop_check);
  stop_record_ = StopCheckRecord{};
  // perception plan Task 6b (the run-evidence review's M-6): the previous run's log is closed here, not dropped (the
  // writer's destructor swallows a refused close), and a refusal is kept for the caller
  previous_log_error_.reset();
  try {
    close_log();
  } catch (const std::exception & e) {
    previous_log_error_ = e.what();
  }
  frames_.clear();
  events_.clear();
  records_.clear();
  scans_ = 0;
  observations_.reset();
  command_delay_s_ = std::max(profile.base_command_delay_s, profile.arm_command_delay_s);
  step_wall_s_.clear();
  medium_round_wall_s_.clear();
  b5_solve_s_.clear();
  b5_cycle_s_.clear();
  b5_linearize_s_.clear();
  b5_collision_s_.clear();
  b5_setup_s_.clear();
  b5_with_stop_s_.clear();
  stop_s_since_b5_ = 0.0;
  scan_cast_s_.clear();
  search_tick_s_.clear();
  routing_setup_s_ = routing_setup_s;
  routing_configuration_ = std::move(routing_configuration);
  tracked_route_.clear();
  tracked_index_ = 0;
  adoption_blocked_.clear();
  tracked_start_part_ = 0;
  search_kept_.clear();
  route_layer_.clear();
  route_cleared_.clear();
  route_layer_ms_.clear();
  route_planner_ms_.clear();
  clearing_footprint_ = std::move(clearing_footprint);
  worker_blocks_.clear();
  perception_layer_.clear();
  worker_layer_dirty_ = worker_blocked_pending_ = worker_policy_event_ = worker_replan_pending_ = false;
  blocked_remainder_m_ = std::numeric_limits<double>::infinity();
  worker_search_retry_at_ = -std::numeric_limits<double>::infinity();
  worker_search_failed_revision_ = 0;
  first_block_s_ = first_blocked_s_ = first_detour_s_ = std::numeric_limits<double>::quiet_NaN();
  worker_block_count_ = worker_replans_ = worker_passes_beside_ = worker_detours_ = worker_blocked_events_ = worker_no_route_ = 0;
  worker_resumes_ = 0;
  worker_backoffs_ = 0;
  worker_backoff_m_ = worker_backoff_swing_rad_ = 0.0;
  backoff_.reset();
  last_backoff_at_.reset();
  backoff_report_owed_ = backoff_replan_pending_ = false;
  perception_note_.reset();
  perception_ms_.clear();
  perception_boxes_max_ = perception_unexplained_ = route_layers_ = routes_invalidated_ = route_refusal_retries_ = 0;
  perception_tracks_.clear();
  perception_releases_ = 0;
  route_start_marks_spared_ = 0;
  fork_applied_t_.reset();
  fork_plans_ = 0;
  fork_deadline_cuts_ = 0;
  fork_wall_s_.clear();
  fork_done_ = false;
  last_contacts_ = 0;
  worker_stats_.clear();
  worker_stats_t_ = std::numeric_limits<double>::quiet_NaN();
  worker_stats_at_rest_ = true;
  last_fallback_.clear();
  wall_s_ = 0.0;
  execution_wall_s_ = 0.0;
  search_wall_s_ = 0.0;
  scenario_ = scenario;
  bag_ = bag;
  seed_ = seed;
  case_ = std::move(c);
  worker_policy_ = std::move(worker_policy);
  if (worker_policy_) blocked_report_ = BlockedReport(case_.bench->config().workers.wait_s, case_.bench->config().workers.still_s);
  worker_hold_cycles_ = worker_plan_cycles_ = worker_still_cycles_ = 0;
  planner_world_ = std::move(planner_world);
  perception_ = std::move(perception);
  feed_ = std::move(feed);
  audit_ = std::move(audit);
  audit_applied_ = 0;
  goals_ = std::move(goals_new);
  start_ = start_new;
  perturbation_ = perturbation;
  b5_config_sha256_ = b5_sha;
  medium_config_sha256_ = config_.medium_config.empty() ? std::string() : sha256_file(config_.medium_config);
  tracking_model_sha256_ = tracking_sha;
  plant_ = std::move(plant);
  plant_->set_perception_feed(feed_.get());  // null when given
  b5_ = std::move(b5);
  medium_ = std::move(medium);
  posture_ = posture;
  timeout_s_ = timeout;
  routing_inputs_ = std::move(routing_inputs);
  base_observed_ = routing_inputs_ ? routing_inputs_->grid->observed() : std::vector<routing::Cell>();
  routing_checker_ = std::move(routing_checker);
  routing_planner_ = std::move(routing_planner);
  search_.reset();
  adoption_check_.reset();
  adoption_poses_.clear();
  drive_leg_.reset();
  executing_goal_id_ = 0;
  legacy_client_request_ = 0;
  if (config_.generated_routes) {
    const GoalEnvironment environment{routing_inputs_->grid->revision(), 1, 1};
    if (!goal_manager_) {
      goal_manager_ = std::make_unique<GoalManager>(GoalManagerLimits{}, [this](const routing::Pose2 & target,
          const GoalEnvironment &) -> std::optional<std::string> {
        if (!routing_checker_->pose_clear(target)) return "destination footprint is occupied, unknown, or outside the map";
        return std::nullopt;
      }, environment);
    } else {
      goal_manager_->take_events();  // reset owns the new run's journal, while reset still advances the epoch
      goal_manager_->reset(0.0, environment);
      goal_manager_->take_events();
    }
    stepper_ = std::move(idle_stepper);
  }

  json boxes = json::array(), movers = json::array();  // what the viewer draws beyond the site
  for (const auto & b : setup.boxes) {
    boxes.push_back({{"name", b.name}, {"center", {b.center.x(), b.center.y(), b.center.z()}},
                     {"size", {b.size.x(), b.size.y(), b.size.z()}}, {"yaw", b.yaw}});
    // campaign revision: a tilted box also carries rpy = [roll, pitch, yaw] (R = Rz Ry Rx); an upright box's entry
    // stays what it was (stream-protocol.md)
    if (b.roll != 0.0 || b.pitch != 0.0) boxes.back()["rpy"] = {b.roll, b.pitch, b.yaw};
  }
  for (const auto & m : setup.movers) movers.push_back({{"name", m.name}, {"size", {m.size.x(), m.size.y(), m.size.z()}}});
  json goals = json::array();
  for (const auto & g : goals_) goals.push_back({g.goal[0], g.goal[1], g.goal[2]});
  json hello = {{"schema", mmp::kSchemaVersion},
                      {"scenario", scenario},
                      {"bag", bag},
                      {"seed", seed},
                      {"mode", config_.mode == mmp::PlantMode::Realistic ? "realistic" : "ideal"},
                      {"medium", config_.medium},
                      {"profile", profile_path_},
                      {"site_checksum", plant_->site_checksum()},
                      {"start", {start_(0), start_(1), start_(2)}},
                      {"goals", goals},
                      {"boxes", boxes},
                      {"movers", movers},
                      {"reserved", reserved_bodies()},
                      {"provenance", config_.provenance},
                      {"profile_sha256", sha256_file(profile_path_)},
                      {"robot_model_sha256", sha256_file(model_path)},
                      {"site_model_sha256", sha256_file(site_mjcf_)},
                      {"config", {{"medium", config_.medium},
                                  {"medium_config", config_.medium_config},
                                  {"lidar", config_.lidar},
                                  {"perception", config_.perception == PerceptionCondition::Perceived ? "perceived" : "given"},
                                  {"map_error", map_error_json(config_.map_error)},
                                  {"stop_check", config_.stop_check}, {"movers_yield", config_.movers_yield},
                                  {"scan_decimation", config_.scan_decimation},
                                  {"timeout_s", timeout_s_},
                                  {"iteration_budget", config_.iteration_budget},
                                  {"perturb_start", config_.perturb_start},
                                  {"b5_config", config_.b5_config},
                                  {"b5_config_sha256", b5_config_sha256_},
                                  {"gate_rule", mmm::to_string(case_.b5_config.slack_gate.inside_rule)},
                                  {"tracking_model", case_.b5_config.tracking_model},
                                  {"tracking_model_sha256", tracking_model_sha256_},
                                  {"tracking_adaptation", case_.b5_config.tracking_adaptation},
                                  {"tracking_adapt_sideslip", case_.b5_config.tracking_adapt_sideslip},
                                  {"start_nudge_rad", config_.start_nudge_rad},
                                  {"stall_s", config_.stall_s},
                                  {"diagnostics", config_.diagnostics}}}};
  if (!config_.medium_config.empty())  // E3 final review I2: an explicit variant's bytes, for a resume to check
    hello["config"]["medium_config_sha256"] = medium_config_sha256_;
  // schema 3 (spec 2 Task 9): the optional record types this session writes; a reader keys on these, not on schema alone
  hello["capabilities"] =
    config_.generated_routes ? json::array({"goal_frames", "route_frames", "cancel_goal"}) : json::array();
  // spec 4B-2: new data beside the old (extra blocks, an opt-in frame type), announced here
  if (config_.medium) hello["capabilities"].push_back("plan_display_samples");
  if (config_.lidar) hello["capabilities"].push_back("scan_point_times");
  if (config_.prediction) hello["capabilities"].push_back("b5_prediction");
  if (config_.generated_routes) {
    hello["config"]["generated_routes"] = true;
    hello["config"]["auto_goal"] = config_.auto_goal;
    hello["routing"] = routing_fingerprint();
    hello["epoch"] = goal_manager_->epoch();
  }
  if (worker_policy_) hello["config"]["worker_policy"] = true;  // phase 5C: only when on (other logs keep their Hello)
  if (config_.row_trace) {  // E3 Task 1: only when on, so logs without the trace keep their Hello (review M1)
    hello["config"]["row_trace"] = kRowTracePeriodS;                // the trace's period (s)
    hello["config"]["row_trace_stage_s"] = case_.b5_config.dt;       // B5's stage: a row's lookahead is stage x this
    // the traced stages, rows_x's order (review-fixes: every stage with row_trace_all_stages)
    hello["config"]["row_trace_stages"] = mmm::row_trace_stages(config_.row_trace_all_stages, case_.b5_config.horizon);
  }
  if (config_.seed_detail) hello["config"]["seed_detail"] = true;  // medium diagnosis Task 1: only when on
  if (config_.fork.active())  // medium diagnosis Task 4: only with a fork
    hello["config"]["fork"] = {{"at", config_.fork.at}, {"set", config_.fork.set}, {"cycles", config_.fork.cycles}};
  if (!config_.log_path.empty())  // writes the Hello; spec 4C: a demo server's sessions each get their own file
    log_ = std::make_unique<mmp::RunLogWriter>(config_.number_logs ? free_log_path(config_.log_path) : config_.log_path,
                                               hello);
  last_hello_frame_ = mmp::encode(mmp::FrameType::Hello, hello, {});  // resync_frames(): this run's header
  last_goal_frame_.clear();
  last_route_frame_.clear();
  if (config_.queue_frames) frames_.push_back(last_hello_frame_);
  goal_index_ = 0;
  if (config_.generated_routes) {
    if (config_.auto_goal) submit_goal({goal_manager_->epoch(), "scenario", 1,
      {case_.goal[0], case_.goal[1], case_.goal[2]}, timeout_s_});
  } else {
    start_next_goal();
  }
}

void Session::set_goal(const mobile_manipulator_navigation::Pose2 & goal)
{
  if (!plant_) throw std::logic_error("Session: set_goal before reset");
  if (config_.generated_routes) {
    submit_goal({goal_manager_->epoch(), "session", ++legacy_client_request_, {goal[0], goal[1], goal[2]}, timeout_s_});
    return;
  }
  const Eigen::Vector2d from = plant_->true_state().base.x == 0.0 && plant_->true_state().base.y == 0.0
                                 ? Eigen::Vector2d(start_(0), start_(1))
                                 : Eigen::Vector2d(plant_->true_state().base.x, plant_->true_state().base.y);
  set_route(mmm::Route({from, Eigen::Vector2d(goal[0], goal[1])}), goal);
}

nlohmann::json git_provenance()
{
  auto run = [](const char * cmd) {
    std::string out;
    if (FILE * f = popen(cmd, "r")) {
      char buf[256];
      while (fgets(buf, sizeof buf, f)) out += buf;
      pclose(f);
    }
    return out;
  };
  std::string commit = run("git rev-parse HEAD 2>/dev/null");
  while (!commit.empty() && (commit.back() == '\n' || commit.back() == '\r')) commit.pop_back();
  if (commit.empty()) return nlohmann::json::object();
  return {{"git_commit", commit}, {"git_dirty", !run("git status --porcelain --untracked-files=no 2>/dev/null").empty()}};
}

std::vector<mmm::RecordedGoal> mission_goals(const std::vector<mmm::RecordedGoal> & plans)
{
  constexpr double kSame = 1e-6;  // as MediumPlanner::set_route's same-goal test
  std::vector<mmm::RecordedGoal> out;
  for (const auto & p : plans) {
    if (p.points.size() < 2) continue;
    if (!out.empty() && std::abs(out.back().goal[0] - p.goal[0]) <= kSame && std::abs(out.back().goal[1] - p.goal[1]) <= kSame &&
        std::abs(std::remainder(out.back().goal[2] - p.goal[2], 2.0 * M_PI)) <= kSame)
      continue;  // a replan of the same goal
    out.push_back(p);
  }
  return out;
}

void Session::set_mission(const std::vector<std::pair<mmm::Route, mobile_manipulator_navigation::Pose2>> & goals)
{
  if (!plant_) throw std::logic_error("Session: set_mission before reset");
  if (config_.generated_routes) throw std::logic_error("Session: generated mode accepts destinations, not recorded missions");
  if (goals.empty()) throw std::invalid_argument("Session: a mission needs a goal");
  records_.clear();  // the summary covers the goals set last (the run log keeps every goal)
  goals_.clear();
  for (const auto & [route, goal] : goals) goals_.push_back({route, goal});
  goal_index_ = 0;
  start_next_goal();
}

void Session::set_route(const mmm::Route & route, const mobile_manipulator_navigation::Pose2 & goal)
{
  if (!plant_) throw std::logic_error("Session: set_route before reset");
  if (config_.generated_routes) throw std::logic_error("Session: generated mode accepts destinations, not external routes");
  records_.clear();  // the summary covers the goals set last (the run log keeps every goal)
  goals_ = {{route, goal}};
  goal_index_ = 0;
  start_next_goal();
}

void Session::start_next_goal()
{
  stepper_.reset();
  if (goal_index_ >= goals_.size()) return;
  progress_ref_ = plant_->state();  // the stall detector's reference: the goal starts as progress
  progress_t_ = time();
  const Goal & g = goals_[goal_index_];
  const auto & bench = *case_.bench;
  auto co = loop_options();
  if (config_.iteration_budget > 0) co.fixed_latency_s = bench.config().solve_cap_s;
  goal_wall_start_ = execution_wall_s_;
  stepper_ = std::make_unique<mmd::ClosedLoopStepper>(*b5_, *medium_, case_.b5_config, posture_, g.route, g.goal, *plant_,
                                                      planner_world_, bench.primitives(), co);
}

mmd::ClosedLoopOptions Session::loop_options()
{
  mmd::ClosedLoopOptions co;
  co.timeout_s = timeout_s_;
  if (config_.stop_check) {  // perception plan Task 7 (the idle stepper is built before reset's commit: the check later)
    co.command_guard = [this](double t, const mmm::State & x, const mmm::CycleOutput & out) { return stop_check_guard(t, x, out); };
    co.hold_observer = [this](double t, const mmm::State & x) { stop_check_hold(t, x); };
  }
  co.medium = config_.medium;
  co.start_time_s = std::round(time() / kCycleS) * kCycleS;  // the plant's clock: its commands are stamped with it
  if (config_.fork.active()) {
    co.before_plan = [this](double t, mmd::ClosedLoopStepper & stepper) { before_medium_plan(t, stepper); };
  }
  co.on_plan = [this](double t, const mmm::State &, const mmd::PlanOutput & out) {
    if (config_.fork.active()) after_medium_plan(t, out);
    std::vector<float> samples;
    for (const auto & s : out.samples) {
      samples.insert(samples.end(), {static_cast<float>(s.x), static_cast<float>(s.y), static_cast<float>(s.yaw)});
      for (int j = 0; j < 6; ++j) samples.push_back(static_cast<float>(s.q(j)));
    }
    json header = {{"t", t}, {"plan_id", out.plan_id}, {"route_id", out.route_id}, {"status", out.status}, {"homotopy", out.homotopy},
          {"capped", out.capped}, {"layout", "x y yaw q0..q5"},
          // E1's decision trace: the winner, the cycle's kind and each seed (no timings: same-seed logs stay identical)
          {"seed", out.seed}, {"full_multistart", out.full_multistart}, {"waiting", out.waiting},
          {"homotopy_switched", out.homotopy_switched}, {"seeds", seed_rows(out.seeds, config_.seed_detail)}};
    // Phase 5B slice 2: B5's judgement of the plan, only when F2 plans wider than B5 (default logs unchanged)
    if (medium_ && medium_->problem().config().plan_extra_arm_m > 0.0) header["feasible_b5"] = out.feasible_b5;
    // review plan item 2: with parallel_seeds above 1 the rounds' SCP iterations per worker (deterministic); their wall
    // times only in the summary, with profile_timing (no wall clock in run logs)
    if (!out.round_lanes.empty()) header["lanes"] = out.round_lanes;
    if (config_.profile_timing && !out.round_wall_s.empty()) medium_round_wall_s_.push_back(out.round_wall_s);
    // Phase 5B slice 3a: the passage and each seed's posture class, only with passage.commitment (logs unchanged off)
    if (medium_ && medium_->problem().config().passage_commitment) {
      header["s0"] = out.s0;
      if (out.passage) {
        header["passage"] = {out.passage->s_start, out.passage->s_end, out.passage->s_narrowest};
        json passable = json::array();
        for (const auto & st : out.seeds) passable.push_back(st.passable ? json(*st.passable) : json(nullptr));
        header["passable"] = passable;
        if (out.passage_target) header["passage_target"] = *out.passage_target;  // Phase 5B Task 12 (A): term on only
        if (std::any_of(out.seeds.begin(), out.seeds.end(), [](const auto & st) { return st.outside.has_value(); })) {
          json outside = json::array();  // Phase 5B Task 13: with the side rule at a passage after a turn only
          for (const auto & st : out.seeds) outside.push_back(st.outside ? json(*st.outside) : json(nullptr));
          header["outside"] = outside;
        }
      }
    }
    if (config_.generated_routes && goal_manager_ && goal_manager_->current()) {
      const auto & token = goal_manager_->current()->search_token;
      header["epoch"] = token.epoch;
      header["goal_id"] = token.goal;
      header["request_id"] = token.request;
    }
    std::vector<float> display;  // spec 4B-2: block 1, the plan every 0.1 s, [t, x, y, yaw, q0..q5] (display only)
    for (const auto & row : out.display)
      for (const double v : row) display.push_back(static_cast<float>(v));
    emit(mmp::FrameType::Plans, header, {samples, display});  // no solve_s: wall clock (E2; the summary has it)
  };
  return co;
}

std::pair<double, double> b5_timing_sample(const mmm::CycleTiming & tm) { return {tm.solve_s, tm.total_s}; }

std::size_t route_index_ahead(const std::vector<routing::Pose2> & route, std::size_t from, const routing::Pose2 & here,
                              double window_m)
{
  if (route.empty()) return 0;
  const auto distance = [&](std::size_t i) { return std::hypot(route[i].x - here.x, route[i].y - here.y); };
  std::size_t best = std::min(from, route.size() - 1);
  double best_d = distance(best), length = 0.0;
  for (std::size_t i = best + 1; i < route.size() && length < window_m; ++i) {
    length += std::hypot(route[i].x - route[i - 1].x, route[i].y - route[i - 1].y);
    const double d = distance(i);
    if (d < best_d) {  // a tie keeps the earlier pose: more of the route stays in the check
      best_d = d;
      best = i;
    }
  }
  return best;
}

namespace
{
// a swept mask's cells for a motion that starts in the cell `start`: row-major indices, those off the map left out
std::vector<std::size_t> mask_cells(const routing::GridSnapshot & grid, const routing::SweptMask & mask,
                                    routing::CellIndex start)
{
  std::vector<std::size_t> cells;
  cells.reserve(mask.offsets.size());
  for (const auto & offset : mask.offsets) {  // sorted by (y, x): ascending indices
    const int x = start.x + offset.x, y = start.y + offset.y;
    if (grid.contains(x, y)) cells.push_back(static_cast<std::size_t>(y) * grid.width() + x);
  }
  return cells;
}
}  // namespace

std::vector<std::size_t> footprint_cells(const routing::GridSnapshot & grid, const routing::FootprintChecker & footprint,
                                         const routing::Pose2 & pose)
{
  const auto start = grid.world_to_cell({pose.x, pose.y});
  if (!start) return {};
  // the checker's own enumeration of a pose's cells, relative to the cell the robot's origin is in
  const auto centre = grid.cell_center(start->x, start->y);
  return mask_cells(grid, footprint.swept_mask({{pose.x - centre.x, pose.y - centre.y, pose.yaw}}), *start);
}

std::vector<std::size_t> footprint_cells(const routing::GridSnapshot & grid, const routing::FootprintChecker & footprint,
                                         const routing::Pose2 & pose, const std::vector<double> & turn,
                                         double max_point_step_m)
{
  const auto start = grid.world_to_cell({pose.x, pose.y});
  if (!start) return {};
  // the checker's own sweep of a motion with these poses: turns in place, each the short way (its interpolation)
  const auto centre = grid.cell_center(start->x, start->y);
  std::vector<routing::Pose2> poses{{pose.x - centre.x, pose.y - centre.y, pose.yaw}};
  for (const double heading : turn) poses.push_back({poses.front().x, poses.front().y, heading});
  return mask_cells(grid, footprint.swept_mask(std::move(poses), max_point_step_m), *start);
}

namespace
{
namespace smac = routing::smac;
// SmacPlannerLattice's collision checker keeps the footprint at this many headings (planner.cpp, the constructor's
// collision_checker_(nullptr, 72u); the planner does not give its checker out, so the count is repeated here)
constexpr unsigned int kSmacCollisionHeadings = 72;

// SmacPlannerLattice::begin: the start pose's yaw goes through a quaternion, then to the motion table's nearest
// heading (its float angle). The table here is the port's own, with the planner's lattice.
float start_bin_angle(const smac::LatticeMetadata & lattice, double yaw)
{
  smac::LatticeMotionTable table;
  table.lattice_metadata = lattice;
  return table.getAngleFromBin(table.getClosestAngularBin(smac::getYaw(smac::orientationAroundZAxis(yaw))));
}
}  // namespace

double lattice_start_heading(const routing::smac::LatticeMetadata & lattice, double yaw)
{
  // finish_plan gives the plan's first pose the start heading through a quaternion again
  return smac::getYaw(smac::quaternion_from_euler_roll(start_bin_angle(lattice, yaw)));
}

double lattice_test_heading(const routing::smac::LatticeMetadata & lattice, double yaw)
{
  // NodeLattice::isNodeValid divides a pose's heading by the checker's bin size in double precision;
  // GridCollisionChecker::inCollision takes the quotient as a float and indexes its oriented footprints with it
  // (truncated). The float matters: float(5 pi / 4) over 5 degrees is 44.9999992, which rounds to 45.
  const smac::GridCollisionChecker checker(nullptr, kSmacCollisionHeadings);
  const std::vector<float> & angles = checker.getPrecomputedAngles();
  const double bin_size = 2.0 * M_PI / angles.size();
  const float angle_bin = std::fmod(start_bin_angle(lattice, yaw), 2.0 * M_PI) / bin_size;
  return angles.at(static_cast<std::size_t>(angle_bin));
}

std::vector<std::size_t> search_start_cells(const routing::GridSnapshot & grid,
                                            const routing::FootprintChecker & footprint,
                                            const routing::smac::LatticeMetadata & lattice, const routing::Pose2 & pose,
                                            const routing::Point2 & cell_centre, double max_point_step_m)
{
  const std::vector<double> turn{lattice_start_heading(lattice, pose.yaw), lattice_test_heading(lattice, pose.yaw)};
  const auto here = footprint_cells(grid, footprint, pose, turn, max_point_step_m);
  const routing::Pose2 at_centre{cell_centre.x, cell_centre.y, pose.yaw};
  const auto centred = footprint_cells(grid, footprint, at_centre, turn, max_point_step_m);
  std::vector<std::size_t> cells;
  std::set_union(here.begin(), here.end(), centred.begin(), centred.end(), std::back_inserter(cells));
  return cells;
}

std::vector<std::size_t> kept_search_cells(const std::vector<std::size_t> & band, const std::vector<std::size_t> & occupied,
                                           int width, int ring)
{
  std::vector<std::size_t> near;
  for (const std::size_t index : occupied) {
    const long x = static_cast<long>(index % static_cast<std::size_t>(width));
    const long y = static_cast<long>(index / static_cast<std::size_t>(width));
    for (long dy = -ring; dy <= ring; ++dy)
      for (long dx = -ring; dx <= ring; ++dx)
        if (x + dx >= 0 && x + dx < width && y + dy >= 0) near.push_back(static_cast<std::size_t>((y + dy) * width + x + dx));
  }
  std::sort(near.begin(), near.end());
  near.erase(std::unique(near.begin(), near.end()), near.end());
  std::vector<std::size_t> kept;
  std::set_intersection(band.begin(), band.end(), near.begin(), near.end(), std::back_inserter(kept));
  return kept;
}

int voxel_ring_cells(double voxel_m, double resolution)
{
  if (!(voxel_m > 0.0) || !(resolution > 0.0)) throw std::invalid_argument("voxel_ring_cells: a voxel and a resolution > 0");
  return static_cast<int>(std::ceil(voxel_m / resolution - 1e-9));
}

std::size_t route_start_part(const routing::GridSnapshot & grid, const routing::FootprintChecker & footprint,
                             const std::vector<routing::Pose2> & route, const std::vector<std::size_t> & cells,
                             double max_point_step_m)
{
  if (cells.empty()) return 0;
  for (std::size_t i = 0; i + 1 < route.size(); ++i) {
    // the checker's own sweep of this motion (a check of the route from pose i sweeps these and the later motions')
    std::vector<std::size_t> swept;
    if (const auto start = grid.world_to_cell({route[i].x, route[i].y})) {
      const auto centre = grid.cell_center(start->x, start->y);
      swept = mask_cells(grid, footprint.swept_mask({{route[i].x - centre.x, route[i].y - centre.y, route[i].yaw},
        {route[i + 1].x - centre.x, route[i + 1].y - centre.y, route[i + 1].yaw}}, max_point_step_m), *start);
    }
    bool touches = false;  // both ascending
    auto b = cells.begin();
    for (auto a = swept.cbegin(); a != swept.cend() && b != cells.end() && !touches;) {
      if (*a < *b) ++a;
      else if (*b < *a) ++b;
      else touches = true;
    }
    if (!touches) return i;
  }
  return route.size();
}

bool BlockedConnectors::replan(std::uint64_t goal, const routing::Pose2 & pose, double time)
{
  if (!counting_ || goal != goal_) {
    counting_ = true;
    goal_ = goal;
    place_ = pose;
    here_ = 0;
    since_ = time;
  } else if (std::hypot(pose.x - place_.x, pose.y - place_.y) > kPlaceM ||
             std::abs(routing::wrap_angle(pose.yaw - place_.yaw)) > kPlaceRad) {
    place_ = pose;  // the robot has moved: a new place, the goal's time goes on
    here_ = 0;
  }
  const bool late = time - since_ > kPerGoalS;  // route-layer-4 review m2: reason() tells the two bounds by here_
  if (here_ >= kPerPlace || late) return false;
  ++here_;
  return true;
}

std::string BlockedConnectors::reason() const
{
  const std::string blocked = "connector_blocked: the connector from the robot to the route stayed blocked ";
  if (here_ >= kPerPlace) return blocked + "over " + std::to_string(kPerPlace) + " re-plans from one place";
  std::ostringstream seconds;
  seconds << kPerGoalS;
  return blocked + "for more than " + seconds.str() + " s of re-plans of the goal";
}

void BlockedConnectors::clear() { *this = BlockedConnectors(); }

bool Session::step_cycle()
{
  if (config_.generated_routes) {
    if (!active()) return false;
    return advance() && active();
  }
  return execute_cycle(false);
}

void Session::accumulate_worker_stats()
{
  // Phase 5C Task 1: the true distances of each mover to the robot and the panel, and its contacts with the robot split
  // by whether the robot moved (ContactSplit; a stop: base speed under 0.02 m/s and yaw rate under 0.05 rad/s, the
  // plan's "into a stopped robot"; measured for "at rest", the command in effect for "a stop"). The distances are
  // measured with the mover within 6 m of the base (beyond, its box is farther than the 3 m the median looks at: the
  // robot reaches at most about 2 m from its base). Once per 50 Hz cycle: a touch between two samples is in the
  // summary's plant_substep_contacts only. Summary only: nothing here reaches a frame.
  if (!plant_) return;
  const SessionPlant & plant = *plant_;
  const auto status = plant.mover_status();
  if (status.empty()) return;
  if (worker_stats_.size() != status.size()) {
    worker_stats_.assign(status.size(), WorkerStat{});
    for (std::size_t i = 0; i < status.size(); ++i) worker_stats_[i].name = status[i].name;
  }
  const mmp::PlantState & truth = plant.true_state();
  const double dt = std::isfinite(worker_stats_t_) ? std::max(0.0, truth.t - worker_stats_t_) : 0.0;
  worker_stats_t_ = truth.t;
  const Eigen::Vector2d base(truth.base.x, truth.base.y);
  const bool at_rest = std::abs(truth.v) < 0.02 && std::abs(truth.omega) < 0.05;
  const mmm::Control & command = stepper_->last_command();
  const bool commanded_stop = std::abs(command(0)) < 0.02 && std::abs(command(1)) < 0.05;
  const auto & contacts = plant_->truth().contacts;
  std::vector<mmp::MoverClearance> clearances;
  bool measured = false;
  for (std::size_t i = 0; i < status.size(); ++i) {
    WorkerStat & w = worker_stats_[i];
    const std::string geom = "mover/" + w.name;
    const bool contact = std::any_of(contacts.begin(), contacts.end(), [&](const mmp::Contact & c) { return c.other_geom == geom; });
    switch (w.split.step(contact, worker_stats_at_rest_, commanded_stop)) {
      case ContactSplit::Tick::Moving: ++w.contact_ticks_moving; break;
      case ContactSplit::Tick::Stopped: ++w.contact_ticks_stopped; break;
      case ContactSplit::Tick::None: break;
    }
    if ((status[i].position - base).norm() > 6.0) continue;
    if (!measured) {
      clearances = plant.mover_clearances();
      measured = true;
    }
    const mmp::MoverClearance & c = clearances[i];
    w.min_robot_m = std::min(w.min_robot_m, c.robot_m);
    w.min_panel_m = std::min(w.min_panel_m, c.panel_m);
    if (c.robot_m <= 3.0) w.near_robot_m.push_back(c.robot_m);
    if (at_rest && c.robot_m <= 1.5) w.stopped_near_s += dt;
  }
  worker_stats_at_rest_ = at_rest;
}

bool Session::execute_cycle(bool holding)
{
  if (!stepper_ || fork_done_) return false;  // medium diagnosis Task 4: a one-cycle fork ends the run
  const double wall0 = now_s();
  stop_s_since_b5_ = 0.0;  // Task 3 review I1: a B5 cycle carries its own tick's stop check, not a hold's before it
  const long b5_before = stepper_->b5_cycles_stepped();
  if (worker_policy_) plan_for_workers(time(), *stepper_);  // phase 5C Tasks 4, 5: tracking and holding alike
  // the back-off amendment (B2): while a back-off runs, its step in place of the hold's or B5's
  const bool backing = backoff_.has_value();
  const mmd::WorkerConfig & backoff = case_.bench->config().workers;
  const bool stepped = backing ? stepper_->step_backing_off(backoff.backoff_speed_mps, backoff.backoff_swing_radps, backoff.backoff_swing_rad)
                               : holding ? stepper_->step_holding() : stepper_->step();
  const double executed = now_s() - wall0;
  wall_s_ += executed;
  execution_wall_s_ += executed;  // a goal's wall_s counts execution work only (Task 14 review M1)
  if (audit_) {  // Task 9: the movers against the tracks the planners have, every cycle
    const auto & truth = plant_->true_state();
    audit_->on_world(time(), plant_->mover_positions(), feed_->tracks(), Eigen::Vector2d(truth.base.x, truth.base.y));
  }
  if (audit_ && feed_->applied() != audit_applied_) {  // Task 5: what the planners got this cycle, judged
    audit_->on_applied(time(), feed_->boxes());
    audit_applied_ = feed_->applied();
  }
  if (config_.profile_timing && stepper_->b5_cycles_stepped() > b5_before) {  // E2 Task 9 (T7)
    const mmm::CycleTiming & tm = stepper_->last_b5_timing();
    const auto [solve, cycle] = b5_timing_sample(tm);
    b5_solve_s_.push_back(solve);
    b5_cycle_s_.push_back(cycle);
    b5_linearize_s_.push_back(tm.linearize_s);  // Phase 6 Task 3: the timing record's parts
    b5_collision_s_.push_back(tm.collision_s);
    b5_setup_s_.push_back(tm.setup_s);
    b5_with_stop_s_.push_back(cycle + stop_s_since_b5_);
    stop_s_since_b5_ = 0.0;
  }
  if (stepped) {  // the plant moved one cycle
    if (config_.profile_timing) step_wall_s_.push_back(plant_->last_step_wall_s());
    const mmp::PlantState & truth = plant_->true_state();
    Eigen::Matrix<double, 9, 1> pose;
    pose << truth.base.x, truth.base.y, truth.base.yaw, truth.q;
    const int contacts = plant_->contacts();
    json state_header = {{"t", truth.t}, {"goal", goal_index_}, {"status", mmm::to_string(stepper_->last_status())},
          {"fallback", stepper_->last_fallback()}, {"contacts", contacts}, {"movers", mover_xy()}, {"bodies", body_poses()},
          {"gate", {stepper_->last_gate().slack, stepper_->last_gate().violation, stepper_->last_gate().unsafe ? 1 : 0}},
          {"dwell", stepper_->last_gate().dwell ? 1 : 0},
          {"layout", "true x y yaw q; b5 state; executed"}};
    if (config_.generated_routes) {
      state_header["epoch"] = goal_manager_->epoch();
      const auto & goal = goal_manager_->current();
      state_header["goal_id"] = goal ? goal->search_token.goal : 0;
      state_header["request_id"] = goal ? goal->search_token.request : 0;
      state_header["route_id"] = !holding && !backing && goal ? goal->route_id : 0;
      state_header["execution"] = holding || backing ? "holding" : "tracking";
    }
    if (case_.b5_config.slack_gate.depth_guard_m >= 0.0)  // E1 CP3: the guard on: [held 0/1, deepest measured depth m]
      state_header["guard"] = {stepper_->last_gate().guard_tripped ? 1 : 0, stepper_->last_gate().guard_depth};
    if (config_.diagnostics) {  // E1 Task 9: [deepest pair's depth, its stage-1 prediction, linearization error or null]
      const auto & g = stepper_->last_gate();
      state_header["diag"] = {g.depth, g.depth_stage1, std::isfinite(g.lin_error) ? json(g.lin_error) : json()};
      // E2 Task 1: the deepest pair's name, its distance gradient and kink (forward minus backward slope) at B5's
      // state, and the command B5 sent (v, omega, qdot1..6: the requested control; the realistic arm follows the
      // trajectory built from the plan, whose velocity is the executed block's last six). Time: the frame at t
      // carries what was evaluated and sent at t - one cycle, so the transition from the previous frame's pose to
      // this frame's ran under this frame's diag_cmd, from the previous frame's B5 state.
      state_header["diag_pair"] = g.pair;
      state_header["diag_grad"] = std::vector<double>(g.gradient.data(), g.gradient.data() + g.gradient.size());
      state_header["diag_kink"] = std::vector<double>(g.kink.data(), g.kink.data() + g.kink.size());
      const mmm::Control & u = stepper_->last_command();
      state_header["diag_cmd"] = std::vector<double>(u.data(), u.data() + u.size());
      // E2 Task 4: what the plan asked for before the output stage (rate band, boxes, breakaway boost from rest)
      // E2 Task 4b, the store_room probe: [link, obstacle, distance, in stage 1, in any row, rows dropped]
      state_header["diag_nearest"] = {g.probe_link, g.probe_obstacle, g.probe_distance, g.probe_in_stage1 ? 1 : 0,
                                      g.probe_in_rows ? 1 : 0, g.probe_dropped};
      const mmm::Control & p = stepper_->last_planned();
      state_header["diag_plan_u0"] = std::vector<double>(p.data(), p.data() + p.size());
      // E2 Task 7: the tracking model this cycle planned with, [g_inf, g_0, sideslip k] (the online correction's)
      state_header["diag_track"] = {g.tracking(0), g.tracking(1), g.tracking(2)};
    }
    if (config_.row_trace && !stepper_->last_row_trace_x().empty()) {
      // E3 Task 1: the rows B5 traced at this frame's cycle (evaluated at t - one cycle, as diag), one
      // [pair, type, stage, margin, d_lin, d_plan, g0..g8] each; the plan's states at stages 1, 2, 5, 10 and its
      // controls at stages 0..9, flat
      json rows = json::array();
      for (const mmm::RowTrace & r : stepper_->last_row_trace()) {
        json row = {r.pair, r.type, r.stage, r.margin, r.d_lin, r.d_plan};
        for (int i = 0; i < r.gradient.size(); ++i) row.push_back(r.gradient(i));
        rows.push_back(std::move(row));
      }
      std::vector<double> xs, us;
      for (const mmm::State & x : stepper_->last_row_trace_x()) xs.insert(xs.end(), x.data(), x.data() + x.size());
      for (const mmm::Control & u : stepper_->last_row_trace_u()) us.insert(us.end(), u.data(), u.data() + u.size());
      state_header["rows"] = std::move(rows);
      state_header["rows_x"] = xs;
      state_header["rows_u"] = us;
    }
    if (perception_note_) {  // perception plan Task 4: the scan processed since the last State frame (counts only)
      state_header["perception"] = std::move(*perception_note_);
      perception_note_.reset();
    }
    emit(mmp::FrameType::State, state_header, {floats(pose), floats(plant_->state()), floats(plant_->executed())});
    // spec 4B-2: B5's solved plan (held or executed: `status` says which), (stages + 1) x 9 floats, every fifth B5
    // cycle; only for a cycle B5 solved (Task 1 review I1: an idle hold does not solve, and its plan is B5's initial
    // one or a frozen one)
    const bool b5_solved = stepper_->b5_cycles_stepped() > b5_before;
    if (config_.prediction && b5_solved && prediction_cycles_++ % 5 == 0) {
      std::vector<float> xs;
      for (const mmm::State & x : b5_->plan().x)
        for (int i = 0; i < x.size(); ++i) xs.push_back(static_cast<float>(x(i)));
      emit(mmp::FrameType::Prediction,
           {{"t", truth.t}, {"status", mmm::to_string(stepper_->last_status())}, {"stage_dt", case_.b5_config.dt},
            {"stages", static_cast<int>(b5_->plan().x.size()) - 1}, {"plan_id", stepper_->following_plan_id()},
            {"layout", "states x y yaw q0..q5 per stage"}},
           {xs});
    }
    if (contacts > 0 && last_contacts_ == 0) {
      const auto & c = plant_->truth().contacts.front();
      event("contact", {{"robot_geom", c.robot_geom}, {"other_geom", c.other_geom}, {"depth", c.depth}});
    }
    last_contacts_ = contacts;
    accumulate_worker_stats();
    worker_hold_cycles_ += stepper_->last_worker_hold();
    // Task 5: a hold for a worker that lasts wait_s is reported "blocked" too (a worker stopped in front of the robot
    // with a route still tracked: the search has nothing to say). One report per wait, the policy's or the hold's
    // (the whole-branch review's I2: BlockedReport)
    if (worker_policy_) {
      if (backoff_) {  // the back-off amendment (B2): it ends refused, clear of the blocks, or at its cap
        const mmd::WorkerConfig & w = case_.bench->config().workers;
        const double travelled = (plant_->state().head<2>() - backoff_->from).norm();
        if (!stepper_->backing_off()) end_backoff("refused");
        else if (worker_turn_room() >= kBackoffClearCells * routing_inputs_->grid->resolution()) end_backoff("clear");
        else if (travelled >= w.backoff_m - 1e-9) end_backoff("limit");
      }
      const bool held = stepper_->last_worker_hold();
      if (blocked_report_.update(time(), held, held || worker_policy_->blocked(), worker_policy_event_)) {
        // B1: a robot inside a worker's block backs off in place of the report; the report follows if no route is found
        if (start_backoff()) backoff_report_owed_ = true;
        else worker_blocked_pending_ = true;
      }
      worker_policy_event_ = false;
      // with recorded routes no goal manager takes the report (advance() does it otherwise): an event of the run
      if (worker_blocked_pending_ && !config_.generated_routes) {
        worker_blocked_pending_ = false;
        ++worker_blocked_events_;
        if (std::isnan(first_blocked_s_)) first_blocked_s_ = time();
        event("blocked", {{"reason", "a worker stands in the way"}});
      }
    }
    const std::string & fallback = stepper_->last_fallback();
    if (!fallback.empty() && fallback != last_fallback_) event("fallback", {{"reason", fallback}});
    last_fallback_ = fallback;
    // Spec 2 Task 10: the session is the one scan owner. Every completed scan goes to the observation consumers first
    // (no labels, every scan); the Scan frames' decimation below is for logs and viewers only.
    while (auto scan = plant_->scan()) {
      if (config_.profile_timing) scan_cast_s_.push_back(scan->cast_s);
      AdaptedScan adapted = adapt_scan(*scan, time());
      if (perception_) {
        // perception plan Task 4: the session's own consumer. Its wall time is execution work (the real-time factor)
        // and goes to the summary; the frames carry counts only, so a run repeats byte for byte.
        auto update = perception_->update(adapted.observation);
        wall_s_ += update.compute_s;
        execution_wall_s_ += update.compute_s;
        perception_ms_.push_back(1e3 * update.compute_s);
        perception_boxes_max_ = std::max<long>(perception_boxes_max_, static_cast<long>(update.boxes.size()));
        perception_unexplained_ += static_cast<long>(update.unexplained);
        for (const auto & track : update.tracks) perception_tracks_.insert(track.name);
        perception_releases_ += static_cast<long>(update.released);
        perception_note_ = json{{"scan_end", update.t_scan_end}, {"boxes", update.boxes.size()},
                                {"tracks", update.tracks.size()}, {"unexplained", update.unexplained},
                                {"self", update.self_removed}, {"known", update.known_removed}};
        feed_->push(std::move(update));
        audit_->on_scan(scan->t_end, adapted.labels);
        // perception plan Task 10: who stood in the panel's shadow (the true panel, the sensor where the scan ended)
        const Eigen::Vector3d panel_size = plant_->profile().payload_size;
        if (!adapted.observation.batches.empty() && panel_size.minCoeff() > 0.0) {
          const auto o = mobile_manipulator_routing::sensor_origin(adapted.observation.batches.back());
          std::vector<std::pair<std::string, Eigen::Vector2d>> movers;
          for (const auto & m : plant_->mover_status()) movers.emplace_back(m.name, m.position);
          audit_->on_occlusion(Eigen::Vector3d(o[0], o[1], o[2]), plant_->true_state().panel, panel_size, movers,
                               perception_->config().range_m);  // the pipeline's own range (Task 10 review M12)
        }
        observations_.push(std::move(adapted));
        observations_.take();  // counted, and consumed here
      } else {
        observations_.push(std::move(adapted));
      }
      if (scans_++ % config_.scan_decimation != 0) continue;
      std::vector<float> points, classes;
      for (size_t i = 0; i < scan->points.size(); ++i) {
        points.insert(points.end(), {scan->points[i].x(), scan->points[i].y(), scan->points[i].z()});
        classes.push_back(static_cast<float>(scan->cls[i]));
      }
      emit(mmp::FrameType::Scan,
           {{"scan", scan->scan}, {"t_start", scan->t_start}, {"t_end", scan->t_end}, {"rays", scan->rays},
            {"layout", "points xyz in the lidar frame at each ray's time; classes; time from t_start"}},
           {points, classes, scan->dt});  // spec 4B-2: block 2, each point's time offset
    }
    if (config_.stall_s > 0.0 && (!config_.generated_routes || !holding)) {  // progress: base or joints
      const mmm::State & x = plant_->state();
      const bool moved = (x.head<2>() - progress_ref_.head<2>()).norm() > kStallBaseM ||
                         std::abs(std::remainder(x(2) - progress_ref_(2), 2.0 * M_PI)) > kStallYawRad ||
                         (x.tail<6>() - progress_ref_.tail<6>()).cwiseAbs().maxCoeff() > kStallJointRad;
      // phase 5C Task 5: waiting for a worker is not a stall (G1: the goal lives on to its deadline)
      const bool waiting = worker_policy_ && (stepper_->last_worker_hold() || worker_policy_->blocked());
      if (moved || waiting) {
        progress_ref_ = x;
        progress_t_ = time();
      } else if (time() - progress_t_ >= config_.stall_s) {
        if (config_.generated_routes) {
          goal_manager_->note_failed(executing_goal_id_, "stalled");
          publish_goal_events();
          return true;
        }
        finish_goal(true);
        return active();
      }
    }
    return true;
  }
  if (config_.generated_routes) {
    // the executor ended the goal this tick (no physics step); the goal manager records the outcome
    if (!holding && stepper_->done() && goal_manager_->active()) {
      if (stepper_->result().reached && drive_leg_ && drive_leg_->goal_id == executing_goal_id_) {
        // the turn leg is done: the same goal drives on
        const auto leg = std::move(*drive_leg_);
        drive_leg_.reset();
        stepper_->continue_with(leg.route, leg.goal, leg.route_id);  // same goal: result and deadline continue
        progress_ref_ = plant_->state();
        progress_t_ = time();
        event("drive_leg_started", {{"goal_id", leg.goal_id}, {"route_id", leg.route_id}});
        return false;
      }
      if (stepper_->result().reached) goal_manager_->note_reached(executing_goal_id_);
      else goal_manager_->note_failed(executing_goal_id_, stepper_->timed_out() ? "timeout" : stepper_->result().end_status);
      publish_goal_events();
    }
    return false;
  }
  finish_goal();
  return active();
}

void Session::finish_goal(bool stalled)
{
  const auto & r = stepper_->result();
  const Goal & g = goals_[goal_index_];
  records_.push_back(record(r, g.goal, execution_wall_s_ - goal_wall_start_, stepper_->timed_out()));
  records_.back()["stalled"] = stalled;
  event(r.reached ? "goal_reached" : stalled ? "stalled" : stepper_->timed_out() ? "timeout" : "failed",
        {{"goal", goal_index_}, {"end_status", r.end_status}, {"time_s", r.time_s}});
  if (r.reached && !stalled && goal_index_ + 1 < goals_.size()) {
    ++goal_index_;
    start_next_goal();
  } else {
    stepper_.reset();  // the log stays open: a goal set now goes into it too (it closes at the next reset or the end)
  }
}

void Session::flush_log()
{
  if (log_) log_->flush();
}

std::optional<std::string> Session::take_previous_log_error()
{
  auto error = std::move(previous_log_error_);
  previous_log_error_.reset();
  return error;
}

void Session::close_log()
{
  if (!log_) return;
  const auto log = std::move(log_);  // once: after a refused close the run takes no frame into it
  log->close();
}

bool StopCheckRecord::note(double t, const mmm::StopCheckResult & r, bool refused)
{
  if (in_episode && t - last_flagged >= kGapS - 1e-9) in_episode = false;  // also after a gap without checks (M1)
  mover_comparisons += r.mover_compared;
  mover_passes += r.mover_passed;
  if (!refused && !r.incident) return false;
  last_flagged = t;
  holds += refused;
  incident_cycles += r.incident;
  if (!in_episode) {
    in_episode = true;
    ++episodes;
    episode_start = t;
    replan_done = false;
    incident_in_episode = r.incident;
    incident_episodes += r.incident;
    return true;
  }
  if (r.incident && !incident_in_episode) {  // the episode becomes an incident
    incident_in_episode = true;
    ++incident_episodes;
    return true;
  }
  return false;
}

bool StopCheckRecord::replan(double t, bool blocks)
{
  if (replan_done || !in_episode || t - episode_start < kReplanS - 1e-9 || !blocks) return false;
  replan_done = true;
  replan_pending = true;
  return true;
}

void Session::note_stop_check(double t, const mmm::StopCheckResult & r, bool refused, double wall0)
{
  const double wall = now_s() - wall0;
  stop_record_.ms.push_back(1e3 * wall);
  stop_s_since_b5_ += wall;  // Phase 6 Task 3: B5's cycle with the stop check (the timing record)
  ++stop_record_.checks;
  if (stop_record_.note(t, r, refused))
    event("stop_check", {{"reason", r.reason}, {"link", r.link}, {"obstacle", r.obstacle},
                         {"min_distance_m", finite_or_null(r.min_distance_m)}, {"incident", r.incident},
                         {"refused", refused}});
}

// Perception plan Task 7: one proposed command through the stop check. False holds (ClosedLoopStepper::command_guard).
bool Session::stop_check_guard(double t, const mmm::State & x, const mmm::CycleOutput & out)
{
  if (!stop_check_ || !stepper_ || !plant_) return false;  // review M2: a session configured with the check holds
  const double wall0 = now_s();
  mmm::StopCheckResult r;
  try {
    // checkpoint 2 (review I4): the command is swept through the map B5 planned it with (its online correction's); the
    // goal manager's holds after it through the same (an executed start round-trips through any map)
    stop_check_->set_tracking(out.tracking_model);
    r = stop_check_->check(x, out.command, plant_->executed(), stepper_->world(), t);
  } catch (const std::exception & e) {  // review M2: the stepper would hold it too; here it is counted and recorded
    ++stop_record_.errors;
    r.ok = false;
    r.reason = std::string("error: ") + e.what();
  }
  note_stop_check(t, r, !r.ok, wall0);
  if (!r.ok && audit_) audit_->on_hold(r.obstacle);  // Task 9: a refusal by a box a worker left behind
  // Amendment 1: requested after the cycle (advance), not inside the stepper's
  if (!r.ok && config_.generated_routes) stop_record_.replan(t, blocks_the_route_band(stepper_->world(), r.obstacle));
  return r.ok;
}

// Task 7 review I2: a cycle the goal manager holds proposes no command, so nothing reaches the guard; its hold is
// checked for the record (an intrusion, or no stopping room), with no effect on the run.
void Session::stop_check_hold(double t, const mmm::State & x)
{
  if (!stop_check_ || !stepper_ || !plant_) return;
  const double wall0 = now_s();
  mmm::StopCheckResult r;
  try {
    r = stop_check_->hold(x, plant_->executed(), stepper_->world(), t);
  } catch (const std::exception & e) {
    ++stop_record_.errors;
    return;
  }
  note_stop_check(t, r, false, wall0);
}

bool blocks_the_route_band(const mmm::World & w, const std::string & obstacle)
{
  for (std::size_t i = 0; i < w.statics().size(); ++i)
    if (w.statics()[i].name == obstacle)
      return w.static_bounds()[i].lo.z() < mobile_manipulator_perception::kRouteBandHiM &&
             w.static_bounds()[i].hi.z() > mobile_manipulator_perception::kRouteBandLoM;
  return false;
}

mmm::StopCheckConfig Session::stop_check_config() const
{
  if (!plant_ || !case_.bench) throw std::logic_error("Session: stop_check_config before reset");
  return mmm::stop_check_config(case_.b5_config, case_.bench->limits(), kCycleS, command_delay_s_);
}

bool Session::active() const
{
  if (fork_done_) return false;
  return config_.generated_routes ? goal_manager_ && goal_manager_->active() : stepper_ != nullptr;
}

const GoalManager & Session::goal_manager() const
{
  if (!config_.generated_routes || !goal_manager_)
    throw std::logic_error("Session: goal manager requires a reset generated session");
  return *goal_manager_;
}

routing::Pose2 Session::routing_pose() const
{
  const auto x = plant_->state();
  return {x(0), x(1), x(2)};
}

void Session::synchronize_goals()
{
  GoalAdvance boundary;
  do {
    boundary = goal_manager_->advance(time());
    publish_goal_events();
  } while (!boundary.complete);  // explicit journal backpressure is drained before physical execution
  const auto token = goal_manager_->pending_search();
  if (search_ && (!token || search_->result().revisions != *token)) {
    search_->cancel();
    search_.reset();
    adoption_check_.reset();
    adoption_poses_.clear();
  }
}

GoalAcknowledgement Session::submit_goal(GoalSubmission goal)
{
  goal_manager();
  synchronize_goals();  // an input arriving while paused is applied at the current plant boundary
  auto acknowledgement = goal_manager_->submit(std::move(goal));
  publish_goal_events();
  synchronize_goals();
  return acknowledgement;
}

GoalAcknowledgement Session::schedule_goal(GoalSubmission goal, double simulation_time)
{
  goal_manager();
  synchronize_goals();
  auto acknowledgement = goal_manager_->schedule(std::move(goal), simulation_time);
  publish_goal_events();
  synchronize_goals();
  return acknowledgement;
}

GoalAcknowledgement Session::request_replan()
{
  goal_manager();
  synchronize_goals();
  auto acknowledgement = goal_manager_->request_replan();
  publish_goal_events();
  synchronize_goals();
  return acknowledgement;
}

GoalAcknowledgement Session::cancel_goal()
{
  goal_manager();
  synchronize_goals();
  auto acknowledgement = goal_manager_->cancel("client");
  publish_goal_events();
  synchronize_goals();
  return acknowledgement;
}

void Session::archive_goal(const GoalRecord & goal, GoalEventKind kind, const std::string & reason)
{
  mmd::ClosedLoopResult result;
  if (executing_goal_id_ == goal.search_token.goal && goal.route_id && stepper_) result = stepper_->snapshot();
  result.final_state = plant_->state();
  result.time_s = time();
  result.reached = kind == GoalEventKind::Reached;
  const char * terminal = kind == GoalEventKind::Reached ? "goal_reached" :
    kind == GoalEventKind::TimedOut ? "timeout" : kind == GoalEventKind::Superseded ? "superseded" :
    kind == GoalEventKind::Canceled ? "canceled" : "failed";
  result.end_status = terminal;
  const auto & target = goal.submission.target;
  auto row = record(result, {target.x, target.y, target.yaw},
    goal.route_id && executing_goal_id_ == goal.search_token.goal ? execution_wall_s_ - goal_wall_start_ : 0.0,
    kind == GoalEventKind::TimedOut);
  row["epoch"] = goal.search_token.epoch;
  row["goal_id"] = goal.search_token.goal;
  row["request_id"] = goal.search_token.request;
  row["route_id"] = goal.route_id;
  row["accepted_at"] = goal.accepted_at;
  row["deadline"] = goal.deadline;
  row["duration_s"] = time() - goal.accepted_at;
  row["reason"] = reason;
  row["stalled"] = reason == "stalled";
  row["client"] = goal.submission.client;
  row["client_request"] = goal.submission.client_request;
  records_.push_back(std::move(row));
}

void Session::publish_goal_events()
{
  for (const auto & item : goal_manager_->take_events()) {
    const char * name = goal_event_name(item.kind);
    // phase 5C Task 5: a new goal: the wait starts anew. The whole-branch review's I1: also when a goal ends (reached,
    // failed, out of time, canceled, superseded): its blocks, its wait and its long way end with it (the next cycle's
    // policy update, with no route to judge, takes the blocks out of the route map)
    if (worker_policy_ && (item.kind == GoalEventKind::Accepted || item.kind == GoalEventKind::Reached ||
                           item.kind == GoalEventKind::Failed || item.kind == GoalEventKind::TimedOut ||
                           item.kind == GoalEventKind::Superseded || item.kind == GoalEventKind::Canceled)) {
      if (backoff_) end_backoff("goal");  // the review's M-3: a back-off the goal's end cuts off is on record too
      worker_policy_->new_goal();
      blocked_report_.reset();
      worker_blocked_pending_ = worker_policy_event_ = worker_replan_pending_ = false;
      backoff_.reset();  // the back-off amendment: a back-off belongs to its goal
      last_backoff_at_.reset();
      backoff_report_owed_ = backoff_replan_pending_ = false;
      blocked_remainder_m_ = std::numeric_limits<double>::infinity();
      worker_search_retry_at_ = -std::numeric_limits<double>::infinity();
    }
    json details = {{"sequence", item.sequence}, {"input_sequence", item.input_sequence},
      {"epoch", item.epoch}, {"requested_epoch", item.requested_epoch}, {"applied_at", item.applied_at},
      {"client", item.client}, {"client_request", item.client_request}, {"reason", item.reason}};
    if (item.scheduled_for) details["scheduled_for"] = *item.scheduled_for;
    if (item.goal) {
      const auto & g = *item.goal;
      details["goal_id"] = g.search_token.goal;
      details["request_id"] = g.search_token.request;
      details["route_id"] = g.route_id;
      details["target"] = {g.submission.target.x, g.submission.target.y, g.submission.target.yaw};
      details["accepted_at"] = g.accepted_at;
      details["deadline"] = g.deadline;
      details["map_revision"] = g.search_token.map;
      details["footprint_revision"] = g.search_token.footprint;
      details["configuration_revision"] = g.search_token.configuration;
      if (item.kind == GoalEventKind::Reached || item.kind == GoalEventKind::Failed ||
          item.kind == GoalEventKind::TimedOut || item.kind == GoalEventKind::Superseded ||
          item.kind == GoalEventKind::Canceled) archive_goal(g, item.kind, item.reason);
      if (item.kind == GoalEventKind::RouteAccepted && search_) {
        const auto & result = search_->result();
        details["path"] = json::array();
        for (const auto & p : adoption_poses_) details["path"].push_back({p.x, p.y, p.yaw});
        details["path_kind"] = result.kind == routing::PathKind::Stationary ? "stationary" : "translating";
        details["route_length_m"] = result.length_m;
        details["planner"] = routing::SearchResult::planner;
        details["smoothed"] = result.smoothed;
        details["resolved_goal"] = {result.resolved_goal.x, result.resolved_goal.y, result.resolved_goal.yaw};
        details["expansions"] = result.statistics.expansions;
        details["cell_tests"] = result.statistics.cell_tests;
        if (config_.routing_search.approach.enabled) details["approach"] = passage_records(result.passages);
      }
    }
    event(name, std::move(details));
    emit(mmp::FrameType::Goal, goal_record(item, time()), {});  // schema 3: the typed record of the same event
    if (item.kind == GoalEventKind::RouteAccepted && pending_route_) {
      const auto [header, blocks] = route_record(*pending_route_);
      emit(mmp::FrameType::Route, header, blocks);
      pending_route_.reset();
    }
  }
}

json Session::routing_fingerprint() const
{
  if (!routing_inputs_) return json::object();
  json out = routing_inputs_->metadata;
  // spec 2 Task 14: the per-tick budget sets the planning hold; the validation and the adoption connector decide
  // which routes are adopted
  out["search"] = {{"expansions_per_tick", config_.routing_budget.expansions},
                   {"cell_tests_per_tick", config_.routing_budget.cell_tests},
                   {"max_point_step_m", config_.routing_search.max_point_step_m},
                   {"connector_radius_cells", config_.routing_search.connector_radius_cells},
                   {"max_path_poses", config_.routing_search.max_path_poses}};
  if (config_.routing_search.approach.enabled) out["approach"] = approach_metadata(config_.routing_search.approach);
  return out;
}

void Session::advance_search()
{
  auto token = goal_manager_->pending_search();
  if (!token) return;
  // spec 2 Task 14: this tick's search work counts in wall_s (the real-time factor) and, with profile_timing, per tick
  const double wall0 = now_s();
  struct Timed
  {
    Session & s;
    double t0;
    ~Timed()
    {
      const double dt = now_s() - t0;
      s.wall_s_ += dt;  // the run's total; a goal's wall_s stays execution work (Task 14 review M1)
      s.search_wall_s_ += dt;
      if (s.config_.profile_timing) s.search_tick_s_.push_back(dt);
    }
  } timed{*this, wall0};
  // phase 5C Task 5: after a search that found nothing with a worker's block in the map: again when the map has
  // changed, or after the wait
  if (!search_ && worker_policy_ && time() < worker_search_retry_at_ - 1e-9 &&
      routing_inputs_->grid->revision() == worker_search_failed_revision_) return;
  if (!search_ && backoff_) return;  // the back-off amendment: the search starts where the back-off ends
  if (!search_) {
    if (!route_layer_.empty()) {  // a route layer has arrived (the perception's, or a worker's block)
      prepare_route_planner();
      token = goal_manager_->pending_search();  // the map's revision may have moved on
      if (!token) return;
    }
    search_counted_ = false;
    search_ = std::make_unique<routing::Search>(routing_planner_,
      routing::SearchRequest{routing_pose(), goal_manager_->current()->submission.target, *token});
  }
  const auto & result = search_->advance(config_.routing_budget, {}, token);
  if (result.status == routing::SearchStatus::Pending) return;
  if (!goal_manager_->matches(result.revisions)) {
    search_.reset();
    adoption_check_.reset();
    return;
  }
  // route-layer-5b review n1: a search's statistics are counted once, when its result is first read (its adoption
  // check, which can span ticks, reads it again)
  // (the Task 5 review: nor again each tick while a long route is held back for a worker)
  if (!search_counted_) {
    search_counted_ = true;
    route_refusal_retries_ += static_cast<long>(result.statistics.refusal_retries);
    route_start_marks_spared_ += static_cast<long>(result.statistics.start_marks_spared);
  }
  if (result.status != routing::SearchStatus::Found) {
    const std::string why = std::string(routing::to_string(result.status)) + ": " + result.reason;
    if (worker_keeps_goal(why)) return;
    goal_manager_->fail_search(*token, why);
    publish_goal_events();
    search_.reset();
    return;
  }
  // phase 5C Task 5 (G1 steps 1-3): while a standing worker blocks the way, a route that is not much longer than what
  // was left is taken at once (it passes beside); a long way round only after the wait. Until then the result is
  // kept and asked again each tick; a change of the blocks rebuilds the map and drops it.
  if (worker_policy_ && worker_policy_->blocked() &&
      !worker_policy_->may_adopt(result.length_m, blocked_remainder_m_, time())) return;

  // The held plant can still settle while a search spans ticks. Recheck a short connector from its current state
  // before adopting the immutable result; work can stop inside this check just as inside a lattice edge.
  const auto current = routing_pose();
  auto same_pose = [](const routing::Pose2 & a, const routing::Pose2 & b) {
    return std::hypot(a.x - b.x, a.y - b.y) <= 1e-9 && std::abs(routing::wrap_angle(a.yaw - b.yaw)) <= 1e-9;
  };
  if (!adoption_check_ || !same_pose(current, adoption_start_)) {
    adoption_check_.reset();
    adoption_poses_.clear();
    const auto & from = result.poses.front();
    const double separation = std::hypot(current.x - from.x, current.y - from.y);
    if (separation > config_.routing_search.connector_radius_cells * routing_inputs_->grid->resolution() + 1e-9) {
      goal_manager_->request_replan();
      publish_goal_events();
      search_.reset();
      return;
    }
    adoption_start_ = current;
    adoption_poses_.push_back(current);
    if (separation > 1e-12) {
      const double heading = std::atan2(from.y - current.y, from.x - current.x);
      adoption_poses_.push_back({current.x, current.y, heading});
      adoption_poses_.push_back({from.x, from.y, heading});
    }
    adoption_poses_.insert(adoption_poses_.end(), result.poses.begin(), result.poses.end());
    // The lattice path was already checked. Only the newly introduced prefix needs revalidation here.
    std::vector<routing::Pose2> prefix(adoption_poses_.begin(),
      adoption_poses_.begin() + (separation > 1e-12 ? 4 : 2));
    // Perception Task 4 review I1, route-layer review I-B: a held robot is within rounding of the search's start (the
    // plan's poses come from 32-bit map coordinates, about 1e-6 m off), and the connector's turn towards a point that
    // close has an arbitrary heading: its sweep is up to half a turn in place, which an obstacle within the base's
    // circumscribed radius blocks, and the re-plan that follows ends the same way. In every condition a connector
    // below the turn-first rule's 1 mm is therefore checked as it is driven: from the robot's pose straight to the
    // plan's first one (the turn onto the plan's first heading stays in the check). The adopted poses and the route
    // keep the connector as before.
    adoption_direct_ = separation > 1e-12 && separation <= kConnectorDirectM;
    if (adoption_direct_) prefix = {current, from};
    adoption_check_.emplace(routing_checker_->motion(std::move(prefix), config_.routing_search.max_point_step_m));
  }
  auto cell_budget = config_.routing_budget.cell_tests;
  const auto checked = adoption_check_->advance(cell_budget);
  if (checked == routing::CheckStatus::Pending) return;
  if (checked != routing::CheckStatus::Clear) {
    // Route-layer review I-B: a blocked connector is not re-planned without bound (BlockedConnectors: so many times
    // from one place, so long for the goal since its last route). Neither starts again with a new map revision: route
    // layers arrive at the lidar's rate, so a bound per revision would bound nothing in the perceived condition (and a
    // connector blocked there is blocked by a known cell: the observed ones under it are cleared).
    // (unreachable while the goal journal is drained every tick: an acknowledgement other than Applied)
    const auto applied = [](const GoalAcknowledgement & acknowledgement, const char * what) {
      if (acknowledgement.action != GoalAction::Applied)
        throw std::logic_error(std::string("Session: ") + what + " after a blocked connector was not applied: " +
                               acknowledgement.reason);
    };
    if (adoption_blocked_.replan(token->goal, adoption_start_, time())) {
      applied(goal_manager_->request_replan(), "the re-plan");
    } else if (worker_keeps_goal(adoption_blocked_.reason())) {
      adoption_blocked_.clear();
      return;
    } else {
      applied(goal_manager_->fail_search(*token, adoption_blocked_.reason()), "the failure");
      adoption_blocked_.clear();
    }
    publish_goal_events();
    search_.reset();
    adoption_check_.reset();
    return;
  }
  std::vector<Eigen::Vector2d> points;
  for (const auto & p : adoption_poses_)
    if (points.empty() || (points.back() - Eigen::Vector2d(p.x, p.y)).norm() > 1e-12) points.emplace_back(p.x, p.y);
  const auto target = goal_manager_->current()->submission.target;
  const auto route = points.size() == 1 ? mmm::Route::stationary(points.front(), target.yaw) : mmm::Route(points);
  const auto acknowledgement = goal_manager_->accept_route(*token);
  if (acknowledgement.action != GoalAction::Applied) return;
  adoption_blocked_.clear();
  if (worker_policy_) {  // phase 5C Task 5: what kind of route was taken while a worker blocked the way
    if (worker_policy_->blocked()) {
      const auto & w = case_.bench->config().workers;
      const bool detour = result.length_m > blocked_remainder_m_ * (1.0 + w.detour_ratio) + 1e-9 ||
                          result.length_m > blocked_remainder_m_ + w.detour_m + 1e-9;
      ++(detour ? worker_detours_ : worker_passes_beside_);
      if (detour && std::isnan(first_detour_s_)) first_detour_s_ = time();
      if (detour) worker_policy_->detour_taken();  // I3: when these blocks lift, the robot plans again (G2)
    }
    worker_policy_->route_found();
    backoff_report_owed_ = false;  // the back-off amendment (B4): a route was found, nothing to report
    worker_search_retry_at_ = -std::numeric_limits<double>::infinity();
  }
  tracked_route_ = adoption_poses_;  // perception plan Task 4: checked again when the route map changes
  // as it was checked here: without the connector's turn towards a point within rounding (see above)
  if (adoption_direct_) tracked_route_.erase(tracked_route_.begin() + 1, tracked_route_.begin() + 3);
  tracked_index_ = 0;
  // route-layer-3 review I-1: how far this route runs through the cells its search cleared (none in the given
  // condition, nor where the search found none of its band Occupied: nothing was cleared)
  tracked_start_part_ = route_start_part(*routing_inputs_->grid, *routing_checker_, tracked_route_, search_kept_,
                                         config_.routing_search.max_point_step_m);
  const auto & accepted = *goal_manager_->current();
  bool new_goal = executing_goal_id_ != token->goal;
  drive_leg_.reset();
  // the first direction of travel against the base's heading: a large difference turns in place first
  std::optional<double> heading;
  for (std::size_t i = 1; i < points.size() && !heading; ++i)
    if ((points[i] - points.front()).norm() > kConnectorDirectM)
      heading = std::atan2(points[i].y() - points.front().y(), points[i].x() - points.front().x());
  if (heading && std::abs(std::remainder(*heading - current.yaw, 2.0 * M_PI)) > kTurnFirstRad) {
    drive_leg_ = DriveLeg{token->goal, accepted.route_id, route, {target.x, target.y, target.yaw}, accepted.deadline};
    // the turn leg: a new goal rearms the executor; a same-goal replan updates the running goal's route, keeping its
    // statistics (review I2); the drive leg follows it on the same goal (execute_cycle, continue_with)
    if (!new_goal && stepper_->done()) new_goal = true;
    stepper_->adopt_route(mmm::Route::stationary(points.front(), *heading), {points.front().x(), points.front().y(), *heading},
                          accepted.route_id, new_goal, accepted.deadline);
  } else {
    stepper_->adopt_route(route, {target.x, target.y, target.yaw}, accepted.route_id, new_goal, accepted.deadline);
  }
  if (new_goal) {
    executing_goal_id_ = token->goal;
    goal_wall_start_ = execution_wall_s_;
  }
  // the stall window starts with each adopted route (the plant held while the route was planned)
  progress_ref_ = plant_->state();
  progress_t_ = time();
  {  // schema 3: the Route record, written with the RouteAccepted event below
    RouteRecord r;
    r.t = time();
    r.epoch = token->epoch;
    r.goal_id = token->goal;
    r.request_id = token->request;
    r.route_id = accepted.route_id;
    r.requested_goal = target;
    r.resolved_goal = result.resolved_goal;
    r.planner = routing::SearchResult::planner;
    r.path_kind = route.is_stationary() ? "stationary" : "translating";
    r.smoothed = result.smoothed;
    r.turn_first = drive_leg_.has_value();
    r.length_m = result.length_m;
    r.expansions = result.statistics.expansions;
    r.cell_tests = result.statistics.cell_tests;
    if (config_.routing_search.approach.enabled) r.approach = passage_records(result.passages);
    r.path = adoption_poses_;
    for (const auto & p : points) r.route.emplace_back(p.x(), p.y());
    pending_route_ = std::move(r);
  }
  publish_goal_events();
  pending_route_.reset();
  search_.reset();
  adoption_check_.reset();
  adoption_poses_.clear();
}

bool Session::advance()
{
  if (!config_.generated_routes) return step_cycle();
  if (!plant_) return false;
  synchronize_goals();
  advance_search();
  const bool tracking = goal_manager_->current() && goal_manager_->current()->state == GoalState::Tracking;
  // false only on the tick the executor ends the goal (execute_cycle records it; the plant did not step)
  const bool stepped = execute_cycle(!tracking);
  if (stop_record_.replan_pending) {  // perception plan Task 7: a long refusal by a static box in the route band
    stop_record_.replan_pending = false;
    if (goal_manager_->current() && goal_manager_->current()->state == GoalState::Tracking &&
        goal_manager_->request_replan().action == GoalAction::Applied)
      ++stop_record_.replans;
    publish_goal_events();
  }
  if (worker_replan_pending_) {  // I3 (design G2): the worker left while the robot was on the long way round
    worker_replan_pending_ = false;
    if (goal_manager_->current() && goal_manager_->current()->state == GoalState::Tracking &&
        goal_manager_->request_replan().action == GoalAction::Applied)
      ++worker_resumes_;
    publish_goal_events();
  }
  if (backoff_replan_pending_) {  // the back-off amendment (B4): a route still tracked is planned again from here
    backoff_replan_pending_ = false;
    if (goal_manager_->current() && goal_manager_->current()->state == GoalState::Tracking) goal_manager_->request_replan();
    publish_goal_events();
  }
  if (worker_blocked_pending_) {  // phase 5C Task 5: "blocked", a report: the goal stays as it is
    worker_blocked_pending_ = false;
    const auto & goal = goal_manager_->current();
    if (goal && (goal->state == GoalState::Planning || goal->state == GoalState::Tracking) &&
        goal_manager_->note_blocked(goal->search_token.goal, "a worker stands in the way and no route is taken").action ==
          GoalAction::Applied) {
      ++worker_blocked_events_;
      if (std::isnan(first_blocked_s_)) first_blocked_s_ = time();
    }
    publish_goal_events();
  }
  if (feed_ || worker_policy_) {
    // review M1: where the robot is on the tracked route, followed tick by tick so that the index moves on in small
    // steps and never jumps to another pass of the route
    const std::size_t before = tracked_index_;
    if (tracking && tracked_route_.size() > 1)
      tracked_index_ = route_index_ahead(tracked_route_, tracked_index_, routing_pose(), kRouteIndexWindowM);
    // route-layer-4 review I-1 (b): the tick the robot passes its route's start part, the search's cells count again
    // (a layer that arrives in that tick builds the map without them already)
    const bool part_ended = before < tracked_start_part_ && tracked_index_ >= tracked_start_part_;
    // phase 5C Task 5: the layer is the perception's with the worker blocks' cells; applied when either changed
    bool changed = false;
    if (feed_)
      if (auto cells = feed_->take_route()) {
        perception_layer_ = std::move(*cells);
        changed = true;
      }
    if (worker_layer_dirty_) {
      worker_layer_dirty_ = false;
      changed = applying_worker_layer_ = true;
    }
    if (changed) apply_route_layer(composed_route_layer());
    applying_worker_layer_ = false;
    // a layer in this tick may have invalidated the route (route-layer-5 review m2: no second map then). A route
    // adopted with kept cells has a start part (route_start_part > 0): the ring holds an Occupied band cell's inward
    // neighbour, which the hull's sweep of the route's first motion overlaps (route-layer-5 review m2)
    // (the whole-branch review's I5: not when a re-plan in this tick has made the goal plan again)
    const bool still_tracking = goal_manager_->current() && goal_manager_->current()->state == GoalState::Tracking;
    if (part_ended && tracked_start_part_ > 0 && still_tracking) end_route_start_part();
  }
  synchronize_goals();
  // the whole-branch review's I5: a goal that ends on its route's start part (canceled, failed, out of time, a short
  // route that never leaves the search's cells) gives those cells back; in a still scene no layer would
  if ((feed_ || worker_policy_) && tracked_start_part_ > 0 && tracked_index_ < tracked_start_part_) {  // still on it (else it ended above)
    const auto & goal = goal_manager_->current();
    if (!goal || (goal->state != GoalState::Tracking && goal->state != GoalState::Planning)) {
      end_route_start_part();
      tracked_start_part_ = 0;
    }
  }
  return stepped;
}

// Route-layer review I-A: the cells a search that starts at the robot's pose now tests there (the clearing footprint,
// see reset). Smac does not start at the robot's yaw. Its search starts from the lattice's nearest heading (up to
// 13.3 degrees away with diff_5cm.json's 16 headings), the plan's first pose has that heading, and the adoption
// connector turns the robot onto it; Smac tests it at its collision checker's heading (up to 3.4 degrees further), at
// the cell's centre (up to 3.5 cm off; route-layer-2 review I-1). So the cells are those the footprint sweeps in that
// turn in place (search_start_cells): up to about 16.7 cm beyond the hull at the robot's yaw, about 22 cm counting
// whole cells, against B5's 0.12 m base margin (route-layer-3 review m1).
std::vector<std::size_t> Session::search_start_band() const
{
  const auto pose = routing_pose();
  // the centre of the robot's cell as Smac's collision checker takes it (GridCollisionChecker::inCollision:
  // mapToWorld of the truncated map coordinates; the port's own conversion, on the planner's costmap)
  const routing::smac::Costmap & map = routing_planner_->costmap->costmap;
  routing::Point2 centre{pose.x, pose.y};
  float mx = 0.0f, my = 0.0f;
  if (map.worldToMapContinuous(pose.x, pose.y, mx, my))
    map.mapToWorld(static_cast<unsigned int>(mx), static_cast<unsigned int>(my), centre.x, centre.y);
  return search_start_cells(*routing_inputs_->grid, *clearing_footprint_, routing_planner_->smac->metadata(), pose,
                            centre, config_.routing_search.max_point_step_m);
}

// Review I1: those of `cells` (ascending) that the perception's layer has Occupied: what the route map leaves out.
std::vector<std::size_t> Session::observed(const std::vector<std::size_t> & cells) const
{
  std::vector<std::size_t> under;
  for (const std::size_t index : cells)
    if (route_layer_[index] == routing::Cell::Occupied) under.push_back(index);
  return under;
}

// The route map of the perception's layer without the cells in `cleared` (those under the robot). Nothing reads a
// grid's inflation costs on the route path (Smac inflates its own costmap from the occupancy, the checkers test the
// occupancy), so the rebuilt grid carries none: the distance transform was most of a grid's cost (review I4).
void Session::rebuild_route_map(std::vector<std::size_t> cleared)
{
  const routing::GridSnapshot & old = *routing_inputs_->grid;
  auto observed = route_layer_;
  for (const std::size_t index : cleared) observed[index] = routing::Cell::Free;
  route_cleared_ = std::move(cleared);
  auto grid = std::make_shared<const routing::GridSnapshot>(old.width(), old.height(), old.resolution(), old.origin(),
    old.known(), std::move(observed), routing::InflationParameters{0.0, 0.0}, old.revision() + 1);
  routing_inputs_->grid = grid;
  routing_checker_ = std::make_unique<routing::FootprintChecker>(grid, routing_inputs_->footprint);
  search_.reset();  // a search in flight starts again on the new map (its token goes stale with the environment)
  adoption_check_.reset();
  adoption_poses_.clear();
}

// Before a search starts on a route map with an observed layer (never in the given condition).
void Session::prepare_route_planner()
{
  // Review I1: the robot may have moved since the map was built (a layer arrives while it drives, or brakes for the
  // re-plan). The cells it has left count again and the ones it stands on now do not: a new revision, which the
  // planning goal's search token follows. Route-layer-2 review I-2: a layer clears the robot's own footprint; the
  // search's start also takes the turn onto the headings it starts from (search_start_band). Route-layer-3 review
  // I-1: the cells it clears are kept for the route this search gives (route_map_clearing); the route tracked until
  // now, if any, is being replaced. Route-layer-4 review I-1: the band's cells the layer has Occupied now and a ring
  // of the band around them (kept_search_cells), not the whole band: a cell confirmed later is in the map that the
  // route is checked on, also on the start part, unless it is the cleared obstacle grown by a voxel. The ring is the
  // perception's voxel in map cells (route-layer-5 review m1: one cell at 5 cm voxels on the 5 cm map).
  const auto band = search_start_band();
  auto under = observed(band);
  // (without a perception, phase 5C's worker layer alone: one map cell)
  const int ring = perception_ ? voxel_ring_cells(perception_->layer().voxel_m(), routing_inputs_->grid->resolution()) : 1;
  search_kept_ = kept_search_cells(band, under, routing_inputs_->grid->width(), ring);
  tracked_start_part_ = 0;
  if (under != route_cleared_) {
    const std::size_t cells = under.size();
    rebuild_route_map(std::move(under));
    const auto revision = routing_inputs_->grid->revision();
    goal_manager_->update_environment({revision, 1, 1}, false);
    event("route_footprint", {{"map_revision", revision}, {"footprint_cells", cells}});
    publish_goal_events();
  }
  // Review I4: the Smac planner (its costmap with the inflation, the validation grid) is built for a search only; the
  // layers that arrive while a route is tracked swap the grid and the checker and leave the planner behind
  if (routing_planner_->grid != routing_inputs_->grid) {
    const double wall0 = now_s();
    routing::smac::Footprint costmap_footprint;
    for (const auto & p : routing_inputs_->costmap_footprint) costmap_footprint.push_back({p.x, p.y});
    routing_planner_ = std::make_shared<routing::RoutePlanner>(routing_inputs_->grid, costmap_footprint,
                                                               routing_inputs_->footprint, *routing_configuration_);
    route_planner_ms_.push_back(1e3 * (now_s() - wall0));
  }
}

// Perception plan Task 4: the route planner's map takes the perception's observed layer. A route being tracked that
// the new map blocks is re-planned (the robot holds meanwhile, as for any re-plan); one that stays clear is kept.
void Session::apply_route_layer(std::vector<routing::Cell> cells)
{
  if (route_layer_.empty() ? cells == routing_inputs_->grid->observed() : cells == route_layer_) return;
  const double wall0 = now_s();
  const long occupied = std::count(cells.begin(), cells.end(), routing::Cell::Occupied);
  route_layer_ = std::move(cells);
  auto under = observed(route_map_clearing());
  const std::size_t footprint = under.size();
  rebuild_route_map(std::move(under));
  const auto revision = routing_inputs_->grid->revision();
  ++route_layers_;
  const bool blocked = tracked_route_blocked();
  goal_manager_->update_environment({revision, 1, 1}, blocked);
  event("route_layer", {{"map_revision", revision}, {"occupied_cells", occupied}, {"footprint_cells", footprint},
                        {"route_blocked", blocked}});
  if (blocked) invalidate_tracked_route(revision);
  publish_goal_events();
  const double dt = now_s() - wall0;
  wall_s_ += dt;
  search_wall_s_ += dt;
  route_layer_ms_.push_back(1e3 * dt);
}

// What a route map built now leaves out of the layer (the Occupied ones of these: observed()). Route-layer-2 review
// I-2: the turn onto a search's headings is cleared for the search's start, not for a robot on its way (between
// lattice headings on any curve, it never makes that turn; the turn's cells reach about 16.7 cm beyond the hull, past
// B5's margin): the robot's own footprint at its yaw. Route-layer-3 review I-1, two cases besides:
// - A tracked route still on its start part (route_start_part) keeps the cells its own search cleared, wherever the
//   robot is on that part. The route begins with the turn and runs through those cells, so a layer that counted them
//   again would block it, and the search that followed would clear them and plan the same kind of route: a re-plan
//   with every layer, for a robot B5 holds beside a body and for one that drives off along it. The part ends at the
//   first motion of the route that is clear of those cells; from there the cells count again (end_route_start_part),
//   also for a route that comes back through them later (the search never saw what stands there). Route-layer-4 review
//   I-1: the cells kept are those of the band that were Occupied then and a ring of the band around them
//   (kept_search_cells); a cell of the band confirmed since, beyond the ring, is in the map, so the route is checked
//   against it (a re-plan, whose search clears it in turn).
// - While the goal is planned, the layer clears what the search that starts on it will (prepare_route_planner, at the
//   next tick: this layer ends the search in flight), so that search finds its cells cleared and builds no second map
//   for a robot at rest.
std::vector<std::size_t> Session::route_map_clearing() const
{
  const auto & goal = goal_manager_->current();
  if (goal && goal->state == GoalState::Planning) return search_start_band();
  auto own = footprint_cells(*routing_inputs_->grid, *clearing_footprint_, routing_pose());
  if (goal && goal->state == GoalState::Tracking && tracked_index_ < tracked_start_part_) {
    std::vector<std::size_t> both;
    std::set_union(own.begin(), own.end(), search_kept_.begin(), search_kept_.end(), std::back_inserter(both));
    return both;
  }
  return own;
}

// Route-layer-4 review I-1 (b): the robot has passed its route's start part. Without a layer the map would keep the
// search's cells cleared until the perception's cells next change (in a static scene: for the rest of the goal).
void Session::end_route_start_part()
{
  const double wall0 = now_s();
  auto under = observed(route_map_clearing());
  // the same: a layer in this tick has built the map without them, or what is left of them is under the robot
  const bool rebuilt = under != route_cleared_;
  const std::size_t footprint = under.size();
  bool blocked = false;
  if (rebuilt) {
    rebuild_route_map(std::move(under));
    blocked = tracked_route_blocked();
    goal_manager_->update_environment({routing_inputs_->grid->revision(), 1, 1}, blocked);
  }
  const auto revision = routing_inputs_->grid->revision();
  event("route_start_part_end", {{"map_revision", revision}, {"rebuilt", rebuilt}, {"footprint_cells", footprint},
                                 {"route_blocked", blocked}});
  if (blocked) invalidate_tracked_route(revision);
  publish_goal_events();
  const double dt = now_s() - wall0;
  wall_s_ += dt;
  search_wall_s_ += dt;
}

// Is the route being tracked still clear, from where the robot is on it?
bool Session::tracked_route_blocked() const
{
  const auto & goal = goal_manager_->current();
  if (!goal || goal->state != GoalState::Tracking || tracked_route_.size() <= 1) return false;
  std::vector<routing::Pose2> remaining(tracked_route_.begin() + static_cast<std::ptrdiff_t>(tracked_index_), tracked_route_.end());
  if (remaining.size() <= 1) return false;
  auto check = routing_checker_->motion(std::move(remaining), config_.routing_search.max_point_step_m);
  routing::CheckStatus status = routing::CheckStatus::Pending;
  while (status == routing::CheckStatus::Pending) {
    std::size_t budget = std::numeric_limits<std::size_t>::max();
    status = check.advance(budget);
  }
  return status != routing::CheckStatus::Clear;
}

void Session::invalidate_tracked_route(std::uint64_t revision)
{
  ++routes_invalidated_;
  if (applying_worker_layer_) ++worker_replans_;  // phase 5C Task 5: a route a worker's block cut
  tracked_route_.clear();
  tracked_index_ = tracked_start_part_ = 0;
  event("route_invalidated", {{"map_revision", revision}});
}

json Session::mover_xy() const
{
  json out = json::array();
  for (const auto & [name, p] : plant_->mover_positions()) out.push_back({name, p.x(), p.y()});
  return out;
}

json Session::reserved_bodies()
{
  json out = json::array();
  for (int i = 0; i < mmp::kReservedBodies; ++i)
    out.push_back({{"name", "reserved/" + std::to_string(i)}, {"size", {mmp::kReservedSize.x(), mmp::kReservedSize.y(), mmp::kReservedSize.z()}}});
  return out;
}

json Session::body_poses() const
{
  json out = json::array();
  for (const auto & b : plant_->reserved_positions()) out.push_back({b.name, b.x, b.y, b.yaw});
  return out;
}

MujocoPlant & Session::plant()
{
  auto * mujoco = dynamic_cast<MujocoPlant *>(plant_.get());
  if (!mujoco) throw std::logic_error("Session::plant(): the session runs on another plant than MujocoPlant");
  return *mujoco;
}

double Session::time() const { return plant_ ? plant_->true_state().t : 0.0; }

void Session::move_body(const std::string & name, const Eigen::Vector3d & center, double yaw)
{
  if (!plant_) throw std::logic_error("Session: move_body before reset");
  plant_->move_body(name, center, yaw);
}

std::vector<std::string> Session::take_frames() { return std::exchange(frames_, {}); }

std::vector<json> Session::take_events() { return std::exchange(events_, {}); }

void Session::emit(mmp::FrameType type, const json & header, const std::vector<std::vector<float>> & blocks)
{
  if (!log_ && !config_.queue_frames) return;
  const std::string frame = mmp::encode(type, header, blocks);
  if (log_) log_->write(frame);
  if (config_.queue_frames) frames_.push_back(frame);
  // the latest session header and goal/route records, for a client that connects or reconnects (Task 9 review I3)
  if (type == mmp::FrameType::Hello) {
    last_hello_frame_ = frame;
    last_goal_frame_.clear();
    last_route_frame_.clear();
  } else if (type == mmp::FrameType::Goal) {
    last_goal_frame_ = frame;
  } else if (type == mmp::FrameType::Route) {
    last_route_frame_ = frame;
  }
}

std::vector<std::string> Session::resync_frames() const
{
  std::vector<std::string> out;
  for (const auto * f : {&last_hello_frame_, &last_goal_frame_, &last_route_frame_})
    if (!f->empty()) out.push_back(*f);
  return out;
}

void Session::event(const std::string & name, json details)
{
  details["event"] = name;
  details["t"] = time();
  events_.push_back(details);
  emit(mmp::FrameType::Event, details);
}

json Session::timing_record() const
{
  if (!config_.profile_timing) return json::object();
  const json s = summary();
  const auto seconds_of = [](const std::vector<double> & ms) {
    std::vector<double> out;
    out.reserve(ms.size());
    for (double x : ms) out.push_back(1e-3 * x);
    return out;
  };
  struct rusage use {};
  getrusage(RUSAGE_SELF, &use);
  const auto seconds = [](const timeval & t) { return static_cast<double>(t.tv_sec) + 1e-6 * static_cast<double>(t.tv_usec); };
  const bool medium = config_.medium && case_.bench;
  return {{"b5", {{"linearize_s", b5_linearize_s_}, {"collision_s", b5_collision_s_}, {"setup_s", b5_setup_s_},
                  {"solve_s", b5_solve_s_}, {"total_s", b5_cycle_s_}, {"cycle_s", b5_with_stop_s_}}},
          {"stop_check_s", seconds_of(stop_record_.ms)},
          {"f2_solve_s", s.value("medium_solve_s", json::array())},
          {"f2_round_wall_s", medium_round_wall_s_},
          {"perception_s", seconds_of(perception_ms_)},
          {"route_search_s", search_tick_s_},
          {"plant_step_s", step_wall_s_},
          {"scan_cast_s", scan_cast_s_},
          // ru_maxrss: kilobytes on Linux (the container the campaigns run in)
          {"process", {{"cpu_user_s", seconds(use.ru_utime)}, {"cpu_system_s", seconds(use.ru_stime)}, {"peak_rss_kb", use.ru_maxrss}}},
          {"sim_time_s", s.value("time_s", time())},
          {"medium_period_s", medium ? json(1.0 / case_.bench->config().rate_hz) : json()},
          {"medium_cap_s", medium ? json(case_.bench->config().solve_cap_s) : json()}};
}

json Session::record(const mmd::ClosedLoopResult & r, const mobile_manipulator_navigation::Pose2 & goal, double wall_s,
                     bool timed_out) const
{
  // medium_bench closed's record (medium_bench.cpp run_closed) without the trace
  json fallbacks = json::object();
  for (const auto & [reason, count] : r.fallbacks) fallbacks[reason] = count;
  return {{"kind", config_.medium ? "f2" : "b5"},
          {"reached", r.reached},
          {"end_status", r.end_status},
          {"timed_out", timed_out},
          {"stalled", false},
          {"medium_period_s", 1.0 / case_.bench->config().rate_hz},
          {"time_s", r.time_s},
          {"b5_cycles", r.b5_cycles},
          {"following_cycles", r.following_cycles},
          {"fallbacks", fallbacks},
          {"executed_slack_plans", r.executed_slack_plans},
          {"max_executed_slack_m", r.max_executed_slack_m},
          {"min_clearance_m", finite_or_null(r.min_clearance_m)},
          {"max_torque_ratio", r.max_torque_ratio},
          {"medium_cycles", r.medium_cycles},
          {"medium_capped", r.medium_capped},
          {"medium_infeasible", r.medium_infeasible},
          {"medium_solve_s", r.medium_solve_s},
          {"first_side", r.first_side},
          {"homotopy_switches_after_first", r.homotopy_switches_after_first},
          {"side_sequence", r.side_sequence},
          {"followed_infeasible_cycles", r.followed_infeasible_cycles},
          {"followed_infeasible_plans", r.followed_infeasible_plans},
          {"final", {r.final_state(0), r.final_state(1), r.final_state(2)}},
          {"goal", {goal[0], goal[1], goal[2]}},
          {"wall_s", wall_s},
          {"plant_min_clearance_m", finite_or_null(r.plant_min_clearance_m)},
          {"plant_contacts", r.plant_contacts}};
}

json Session::summary() const
{
  // the goals' records, the run's as a whole: one goal's record for a single goal; a mission's sums, extremes and the
  // last goal's status
  std::vector<json> goals = records_;
  if (config_.generated_routes && goal_manager_ && goal_manager_->active()) {
    const auto & current = *goal_manager_->current();
    mmd::ClosedLoopResult result;
    if (executing_goal_id_ == current.search_token.goal && current.route_id) result = stepper_->snapshot();
    result.final_state = plant_->state();
    result.time_s = time();
    const auto & target = current.submission.target;
    auto row = record(result, {target.x, target.y, target.yaw},
      executing_goal_id_ == current.search_token.goal ? execution_wall_s_ - goal_wall_start_ : 0.0, false);
    row["epoch"] = current.search_token.epoch;
    row["goal_id"] = current.search_token.goal;
    row["request_id"] = current.search_token.request;
    row["route_id"] = current.route_id;
    row["accepted_at"] = current.accepted_at;
    row["deadline"] = current.deadline;
    row["client"] = current.submission.client;
    row["client_request"] = current.submission.client_request;
    row["state"] = goal_state_name(current.state);  // a live goal: planning or tracking
    goals.push_back(std::move(row));
  } else if (!config_.generated_routes && stepper_)
    goals.push_back(record(stepper_->result(), goals_[goal_index_].goal, execution_wall_s_ - goal_wall_start_, stepper_->timed_out()));
  json s = goals.empty() ? json::object() : goals.front();
  if (!goals.empty()) {
    s["reached"] = std::all_of(goals.begin(), goals.end(), [](const json & g) { return g.at("reached").get<bool>(); }) &&
                   (config_.generated_routes ? !active() : goals.size() == goals_.size() && !stepper_);
    s["end_status"] = goals.back().at("end_status");
    s["timed_out"] = goals.back().at("timed_out");
    s["stalled"] = goals.back().at("stalled");
    s["goal"] = goals.back().at("goal");
    s["final"] = goals.back().at("final");
    for (const char * key : {"b5_cycles", "following_cycles", "executed_slack_plans", "medium_cycles", "medium_capped",
                             "medium_infeasible", "homotopy_switches_after_first", "followed_infeasible_cycles",
                             "followed_infeasible_plans", "plant_contacts"}) {
      int total = 0;
      for (const auto & g : goals) total += g.at(key).get<int>();
      s[key] = total;
    }
    double min_clearance = std::numeric_limits<double>::infinity(), plant_min = min_clearance, slack = 0.0, torque = 0.0;
    json fallbacks = json::object(), solve = json::array(), sides = json::array();
    for (const auto & g : goals) {
      if (!g.at("min_clearance_m").is_null()) min_clearance = std::min(min_clearance, g.at("min_clearance_m").get<double>());
      if (!g.at("plant_min_clearance_m").is_null()) plant_min = std::min(plant_min, g.at("plant_min_clearance_m").get<double>());
      slack = std::max(slack, g.at("max_executed_slack_m").get<double>());
      torque = std::max(torque, g.at("max_torque_ratio").get<double>());
      for (const auto & [reason, count] : g.at("fallbacks").items()) fallbacks[reason] = fallbacks.value(reason, 0) + count.get<int>();
      for (const auto & x : g.at("medium_solve_s")) solve.push_back(x);
      for (const auto & x : g.at("side_sequence")) sides.push_back(x);
    }
    s["min_clearance_m"] = finite_or_null(min_clearance);
    s["plant_min_clearance_m"] = finite_or_null(plant_min);
    s["max_executed_slack_m"] = slack;
    s["max_torque_ratio"] = torque;
    s["fallbacks"] = fallbacks;
    s["medium_solve_s"] = solve;
    if (!medium_round_wall_s_.empty()) s["medium_round_wall_s"] = medium_round_wall_s_;  // review plan item 2
    s["side_sequence"] = sides;
  }
  if (config_.generated_routes && stepper_) {
    // Task 7 review I3: a generated run's safety evidence covers every physics tick (planning, idle and completion
    // holds included); the goal records above keep their tracking-only values
    const auto & safety = stepper_->run_safety();
    s["plant_contacts"] = safety.plant_contact_ticks;
    s["plant_min_clearance_m"] = finite_or_null(safety.plant_min_clearance_m);
    s["min_clearance_m"] = finite_or_null(safety.min_clearance_m);
    s["safety_ticks"] = safety.ticks;
    s["safety_scope"] = "every_tick";
  }
  if (plant_) {
    // perception plan Task 6b (the plant review's F4): the physics substeps with a robot contact (a contact between two
    // 50 Hz samples counts here) and the robot's smallest clearance to itself over the run's samples
    s["plant_substep_contacts"] = plant_->substep_contacts();
    s["plant_min_self_clearance_m"] = finite_or_null(plant_->run_min_self_clearance_m());
  }
  s["time_s"] = goals.empty() ? time() : goals.back().at("time_s").get<double>();  // as the goal's record (medium_bench)
  s["wall_s"] = wall_s_;  // the run's wall time: execution plus search work
  if (config_.generated_routes) {
    s["execution_wall_s"] = execution_wall_s_;
    s["search_wall_s"] = search_wall_s_;
  }
  if (config_.lidar) {  // Spec 2 Task 10: the observation path's counts since reset
    const auto & c = observations_.counts();
    s["observations"] = {{"scans", c.scans}, {"points", c.points}, {"missing_state_batches", c.missing_state_batches},
                         {"missing_state_points", c.missing_state_points}, {"out_of_order", c.out_of_order},
                         {"overflow", c.overflow}};
  }
  s["cell"] = config_.cell.empty() ? scenario_ : config_.cell;
  s["bag"] = bag_;
  s["seed"] = seed_;
  s["plant_profile"] = config_.mode == mmp::PlantMode::Realistic ? "mujoco-realistic" : "mujoco-ideal";
  s["profile"] = profile_path_;
  s["lidar"] = config_.lidar;
  s["perception"] = config_.perception == PerceptionCondition::Perceived ? "perceived" : "given";
  if (perception_) {  // perception plan Task 4: counts, and the pipeline's wall time per scan (the timing gate)
    std::vector<double> ms = perception_ms_;
    std::sort(ms.begin(), ms.end());
    const auto quantile = [&](double q) { return ms.empty() ? 0.0 : ms[std::min(ms.size() - 1, static_cast<size_t>(q * ms.size()))]; };
    s["perception_stats"] = {{"scans", ms.size()}, {"ms_p50", quantile(0.50)}, {"ms_p99", quantile(0.99)},
                             {"ms_max", ms.empty() ? 0.0 : ms.back()}, {"boxes_max", perception_boxes_max_},
                             {"unexplained_points", perception_unexplained_}, {"applied", feed_->applied()},
                             {"route_layers", route_layers_}, {"routes_invalidated", routes_invalidated_},
                             {"tracks", perception_tracks_.size()},  // plan Task 8: the tracks confirmed
                             {"spot_releases", perception_releases_}};  // checkpoint 3: the walk-off releases
    // review I4: the route layers' own wall time (not in ms_*, which is Perception::update's): per layer the map and
    // the tracked route's check; per search that follows a layer the Smac planner's rebuild
    ms = route_layer_ms_;
    std::sort(ms.begin(), ms.end());
    s["perception_stats"]["route_layer_ms_p50"] = quantile(0.50);
    s["perception_stats"]["route_layer_ms_max"] = ms.empty() ? 0.0 : ms.back();
    s["perception_stats"]["route_planner_rebuilds"] = route_planner_ms_.size();
    s["perception_stats"]["route_refusal_retries"] = route_refusal_retries_;  // route-layer-5 review m4
    s["perception_stats"]["route_start_marks_spared"] = route_start_marks_spared_;  // route-layer-5b review n2
    s["perception_stats"]["route_planner_ms_max"] =
      route_planner_ms_.empty() ? 0.0 : *std::max_element(route_planner_ms_.begin(), route_planner_ms_.end());
    s["perception_audit"] = audit_->summary();
  }
  if (worker_policy_)  // phase 5C Task 4: the policy was on; the cycles it ran, saw someone standing, and held
    s["worker_policy"] = {{"on", true}, {"cycles", worker_plan_cycles_}, {"still_cycles", worker_still_cycles_},
                          {"hold_cycles", worker_hold_cycles_},
                          // Task 5: blocks made, routes they invalidated, routes taken beside a worker and the long
                          // way round, searches without a route, "blocked" reports, and when each first happened
                          {"blocks", worker_block_count_}, {"replans", worker_replans_},
                          {"passes_beside", worker_passes_beside_}, {"detours", worker_detours_},
                          {"no_route", worker_no_route_}, {"blocked_events", worker_blocked_events_},
                          {"resumes", worker_resumes_},  // re-plans because a long way's blocks lifted
                          // the back-off amendment: back-offs from a worker inside the clearance, and their length
                          {"backoffs", worker_backoffs_}, {"backoff_m", worker_backoff_m_}, {"backoff_swing_rad", worker_backoff_swing_rad_},
                          {"first_block_s", finite_or_null(first_block_s_)},
                          {"first_blocked_s", finite_or_null(first_blocked_s_)},
                          {"first_detour_s", finite_or_null(first_detour_s_)}};
  if (!worker_stats_.empty()) {  // phase 5C Task 1
    json stats = json::array();
    for (const WorkerStat & w : worker_stats_) {
      std::vector<double> near = w.near_robot_m;
      double median = std::numeric_limits<double>::quiet_NaN();
      if (!near.empty()) {
        std::nth_element(near.begin(), near.begin() + near.size() / 2, near.end());
        median = near[near.size() / 2];
      }
      stats.push_back({{"name", w.name}, {"min_robot_m", finite_or_null(w.min_robot_m)},
                       {"min_panel_m", finite_or_null(w.min_panel_m)}, {"median_robot_m", finite_or_null(median)},
                       {"contact_ticks_moving", w.contact_ticks_moving}, {"contact_ticks_stopped", w.contact_ticks_stopped},
                       {"stopped_near_s", w.stopped_near_s}});
    }
    s["worker_stats"] = stats;
  }
  if (plant_) {  // the Task 9 review's I1: per mover, how long the stand-off held it (never, movers that do not yield)
    nlohmann::json movers = nlohmann::json::array();
    for (const auto & m : plant_->mover_status())
      movers.push_back(nlohmann::json{{"name", m.name}, {"blocked_s", m.blocked_s}, {"walked_m", m.walked}, {"finished", m.finished}});
    if (!movers.empty()) s["mover_status"] = movers;
  }
  if (config_.stop_check) {  // perception plan Task 7 (wall times in the summary only)
    auto ms = stop_record_.ms;
    std::sort(ms.begin(), ms.end());
    const auto at = [&](double q) { return ms.empty() ? 0.0 : ms[std::min(ms.size() - 1, static_cast<std::size_t>(q * ms.size()))]; };
    s["stop_check"] = {{"checks", stop_record_.checks}, {"holds", stop_record_.holds}, {"episodes", stop_record_.episodes},
                       {"incident_episodes", stop_record_.incident_episodes},
                       {"incident_cycles", stop_record_.incident_cycles}, {"replans", stop_record_.replans},
                       {"mover_comparisons", stop_record_.mover_comparisons}, {"mover_passes", stop_record_.mover_passes},
                       {"errors", stop_record_.errors}, {"ms_p50", at(0.50)},
                       {"ms_p99", at(0.99)}, {"ms_max", ms.empty() ? 0.0 : ms.back()}};
  }
  if (!config_.map_error.empty()) s["map_error"] = map_error_json(config_.map_error);
  s["host"] = hostname();
  s["site_checksum"] = plant_ ? plant_->site_checksum() : "";
  s["start_perturbation"] = {perturbation_(0), perturbation_(1), perturbation_(2)};
  s["start_nudge_rad"] = config_.start_nudge_rad;
  s["stall_s"] = config_.stall_s;  // 0: no stall detector (as every run before 5bd4300, the baseline replicas)
  s["b5_config"] = config_.b5_config;
  s["b5_config_sha256"] = b5_config_sha256_;
  if (!config_.medium_config.empty()) s["medium_config_sha256"] = medium_config_sha256_;
  s["tracking_model"] = case_.b5_config.tracking_model;
  s["tracking_model_sha256"] = tracking_model_sha256_;
  s["tracking_adaptation"] = case_.b5_config.tracking_adaptation;
  s["tracking_adapt_sideslip"] = case_.b5_config.tracking_adapt_sideslip;
  s["gate_rule"] = mmm::to_string(case_.b5_config.slack_gate.inside_rule);
  s["real_time_factor"] = wall_s_ > 0.0 ? time() / wall_s_ : 0.0;
  s["goals"] = goals;
  if (config_.generated_routes) {
    s["generated_routes"] = true;
    s["epoch"] = goal_manager_ ? goal_manager_->epoch() : 0;
    s["routing"] = routing_fingerprint();
    s["time_s"] = time();
    if (goals.empty()) {
      s["reached"] = false;
      s["end_status"] = "idle";
      s["timed_out"] = false;
      s["stalled"] = false;
    }
    // Superseded history stays in the report; the current destination alone determines navigation completion.
    if (goal_manager_ && goal_manager_->current()) {
      const auto & current = *goal_manager_->current();
      s["goal_id"] = current.search_token.goal;
      s["request_id"] = current.search_token.request;
      s["route_id"] = current.route_id;
      s["reached"] = current.state == GoalState::Reached;
      if (current.state == GoalState::Planning) s["end_status"] = "planning";
    }
  }
  if (config_.profile_timing) {  // gate P (spec Section 8): wall times on this host
    auto ms = [](std::vector<double> v) {
      json out = {{"n", v.size()}};
      if (v.empty()) return out;
      std::sort(v.begin(), v.end());
      auto at = [&](double q) { return 1000.0 * v[std::min(v.size() - 1, static_cast<size_t>(q * (v.size() - 1) + 0.5))]; };
      out["p50"] = at(0.5);
      out["p99"] = at(0.99);
      out["max"] = 1000.0 * v.back();
      return out;
    };
    double mean = 0.0;
    for (double x : step_wall_s_) mean += x;
    mean = step_wall_s_.empty() ? 0.0 : mean / static_cast<double>(step_wall_s_.size());
    s["timing"] = {{"plant_step_ms", ms(step_wall_s_)}, {"plant_step_fraction_of_real_time", mean / kCycleS},
                   {"scan_cast_ms", ms(scan_cast_s_)},
                   // E2 Task 9 (T7): B5's QP solve, and its cycle without the diagnostics (wall clock, this host)
                   {"b5_solve_ms", ms(b5_solve_s_)}, {"b5_cycle_ms", ms(b5_cycle_s_)}};
    if (config_.generated_routes) {  // spec 2 Task 14: the route planner's setup and each tick's search work
      s["timing"]["routing_setup_ms"] = 1000.0 * routing_setup_s_;
      s["timing"]["route_search_ms"] = ms(search_tick_s_);
    }
  }
  if (config_.fork.active()) {  // medium diagnosis Task 4: wall times here, not in the frames (deterministic logs)
    s["fork"] = {{"at", config_.fork.at}, {"applied_t", fork_applied_t_ ? json(*fork_applied_t_) : json()},
                 {"set", config_.fork.set}, {"cycles", config_.fork.cycles}, {"cycle_wall_s", fork_wall_s_},
                 {"deadline_cut_cycles", fork_deadline_cuts_}};
    if (fork_done_) s["end_status"] = "forked";
  }
  return s;
}
}  // namespace mobile_manipulator_campaign
