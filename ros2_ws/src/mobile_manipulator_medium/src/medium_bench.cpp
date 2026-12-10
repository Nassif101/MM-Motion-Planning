// medium_bench (Phase 5A plan Task 9, spec Section 6.1): the medium planner open-loop on recorded states.
//
//   medium_bench open --bag DIR --scenario NAME --out FILE.json [options]
//   medium_bench synthetic --scenario NAME --out FILE.json [options]
//   medium_bench qpgap --bag DIR --scenario NAME --out FILE.json [options]
//   medium_bench closed [--bag DIR] --scenario NAME --out FILE.json [--b5-only] [--timeout-s T] [--trace]
//                       [--iteration-budget N] [--fixed-latency-s S] [--medium-stale-s S] [options]
//
// open: a B5 recording (its bag directory); every --spacing-s of the recorded cycles one snapshot (the recorded state,
// its odometry and streamed arm velocity, the FollowPath route then active). Each snapshot is planned twice: cold (a
// fresh planner, full multi-start) and warm (one planner carried along the snapshots, as the node would, with its
// periodic full multi-starts). synthetic: the scenario's start-to-goal straight line, snapshots every --spacing-m on
// it at the start pose's arm (the cells without a recording). Options: --backend hpipm|osqp|daqp, --tolerance X,
// --segments N, --horizon-s T, --collision-dt D, --torque-dt D, --joints 4|6 (6 sets the six-joint mask;
// 4 only names the config's and is refused when it plans another), --config FILE (medium.yaml), --cap-s S
// (default 10: the bench measures uncapped work), --oracle (open: also an "oracle" record per snapshot, the SCP seeded
// with the motion B5 then executed, fitted to the recorded states over the horizon: Task 9 CP, whether the infeasible
// plans are the seeds' or the formulation's), --warm-only (only the warm planner: with --spacing-s 0.2 the node's 5 Hz
// cycle). qpgap: per snapshot the cold plan's linearization (trust 0.5) solved by every backend at tolerance 1e-6 and
// 1e-8: the objective's gap to DAQP at 1e-8 (relative, against max(1, |f|)), the largest bound or row violation and
// the solve time (plan Task 9 Step 4: one tolerance is not one accuracy across the three methods). One JSON object:
// the options and one record per planned cycle. closed (plan Task 12): B5 at 50 Hz on the kinematic plant following the
// medium planner at its rate (closed_loop.hpp) from the recording's first goal (its route, the state then) or, without
// a bag, the scenario's start and goal on a straight route; --b5-only the frozen B5 alone; one record (the outcome,
// executed slack plans, fallbacks, swing-side switches, clearance, torque and the medium cycle times), the node's cap.
//   medium_bench geometry --scenario NAME --out FILE.json (Phase 5B Task 3): per qualified pose the room the scenario's
// passage leaves it (mmd::passage_room, the planner's collision model, no margin): the base on the scenario's route (its
// own `route`, else start to goal) through the span of its obstacles' projections +- 0.6 m (the panel's reach), sideways
// +- 0.25 m and heading +- 0.3 rad searched (sideways refined to 1 mm); whether the room keeps 0.05 m (B5's margin)
// and 0.05 + --extra (default 0.02, slice 2's start); the binding pair and offsets at the narrowest point.
//   medium_bench postures --scenario NAME --around OBSTACLE --out FILE.json [--joints 6 | --config FILE] [--samples N]
//                       [--start a,b,c,d,e,f] (campaign revision Task 5): the arm postures with the most room through the passage at one obstacle (its place on
// the scenario's route +- 1.6 m, the arm's reach with the panel), searched over the arm mask's joints (the others at the scenario's arm pose), the
// base along the route at one sideways offset within 0.25 m (mmd::best_postures; --start a,b,c,d,e,f: the first posture
// in place of the scenario's arm pose). A posture counts when the planner's own problem takes it standing still in
// an empty world (its torque rows and its base and floor rows) and the panel keeps B5's margin from B5's self links.
// Per posture: the joints, the room and its binding pair; for the best three the room with the sideways and heading
// search of `geometry` as well.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "mobile_manipulator_geometry/footprint_projection.hpp"
#include "mobile_manipulator_medium/bench_setup.hpp"
#include "mobile_manipulator_medium/closed_loop.hpp"
#include "mobile_manipulator_medium/passage_room.hpp"
#include "mobile_manipulator_medium/planner.hpp"
#include "mobile_manipulator_mpc/references.hpp"
#include "mobile_manipulator_mpc/replay.hpp"
#include "mobile_manipulator_mpc/replay_bag.hpp"
#include "mobile_manipulator_mpc/scene.hpp"
#include "mobile_manipulator_navigation/yaml_json.hpp"

namespace
{
namespace mmd = mobile_manipulator_medium;
namespace mmm = mobile_manipulator_mpc;
namespace mmn = mobile_manipulator_navigation;
using Json = mmn::Json;

std::string read_file(const std::string & path)
{
  std::ifstream stream(path);
  if (!stream) throw std::runtime_error("cannot read " + path);
  std::stringstream buffer;
  buffer << stream.rdbuf();
  return buffer.str();
}

std::string share(const std::string & package) { return ament_index_cpp::get_package_share_directory(package); }

struct Options
{
  std::string mode, bag, scenario, out, config, backend;
  double tolerance = -1, horizon_s = -1, collision_dt = -1, torque_dt = -1, cap_s = -1, spacing_s = 1.0, spacing_m = 0.5;
  double timeout_s = 120.0;
  double extra = 0.02;  // geometry: the planning margin's extra over B5's 0.05 (Task 3 review M7)
  double fixed_latency_s = -1, medium_stale_s = -1;
  int segments = -1, joints = -1, iteration_budget = 0;
  bool oracle = false;
  std::string around;  // postures: the obstacle whose passage is searched
  std::string start;   // postures: the first posture, six angles a,b,c,d,e,f (default: the scenario's arm pose)
  int samples = 20000;
  bool warm_only = false;
  bool b5_only = false;
  bool trace = false;
};

Options parse(int argc, char ** argv)
{
  if (argc < 2) throw std::invalid_argument("usage: medium_bench open|synthetic --scenario NAME --out FILE [options]");
  Options o;
  o.mode = argv[1];
  for (int i = 2; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() {
      if (i + 1 >= argc) throw std::invalid_argument(a + " needs a value");
      return std::string(argv[++i]);
    };
    if (a == "--bag") o.bag = next();
    else if (a == "--scenario") o.scenario = next();
    else if (a == "--out") o.out = next();
    else if (a == "--config") o.config = next();
    else if (a == "--backend") o.backend = next();
    else if (a == "--tolerance") o.tolerance = std::stod(next());
    else if (a == "--segments") o.segments = std::stoi(next());
    else if (a == "--horizon-s") o.horizon_s = std::stod(next());
    else if (a == "--collision-dt") o.collision_dt = std::stod(next());
    else if (a == "--torque-dt") o.torque_dt = std::stod(next());
    else if (a == "--joints") o.joints = std::stoi(next());
    else if (a == "--cap-s") o.cap_s = std::stod(next());
    else if (a == "--oracle") o.oracle = true;
    else if (a == "--warm-only") o.warm_only = true;
    else if (a == "--b5-only") o.b5_only = true;
    else if (a == "--trace") o.trace = true;
    else if (a == "--iteration-budget") o.iteration_budget = std::stoi(next());
    else if (a == "--fixed-latency-s") o.fixed_latency_s = std::stod(next());
    else if (a == "--medium-stale-s") o.medium_stale_s = std::stod(next());
    else if (a == "--timeout-s") o.timeout_s = std::stod(next());
    else if (a == "--spacing-s") o.spacing_s = std::stod(next());
    else if (a == "--spacing-m") o.spacing_m = std::stod(next());
    else if (a == "--extra") o.extra = std::stod(next());
    else if (a == "--around") o.around = next();
    else if (a == "--start") o.start = next();
    else if (a == "--samples") o.samples = std::stoi(next());
    else throw std::invalid_argument("unknown option " + a);
  }
  if ((o.mode != "open" && o.mode != "synthetic" && o.mode != "qpgap" && o.mode != "closed" && o.mode != "geometry" &&
       o.mode != "postures") || (o.mode == "postures" && o.around.empty()) ||
      o.scenario.empty() ||
      o.out.empty() || ((o.mode == "open" || o.mode == "qpgap") && o.bag.empty()))
    throw std::invalid_argument("medium_bench open and qpgap need --bag, every mode --scenario and --out");
  return o;
}

mmd::MediumConfig config_of(const Options & o)
{
  mmd::MediumConfig c = o.config.empty() ? mmd::load_medium_config(share("mobile_manipulator_medium") + "/config/medium.yaml")
                                         : mmd::load_medium_config(o.config);
  if (!o.backend.empty()) c.qp_backend = o.backend;
  if (o.tolerance > 0) c.qp_tolerance = o.tolerance;
  if (o.segments > 0) c.bezier.segments = o.segments;
  if (o.horizon_s > 0) c.bezier.horizon_s = o.horizon_s;
  if (o.collision_dt > 0) c.collision_dt = o.collision_dt;
  if (o.torque_dt > 0) c.torque_dt = o.torque_dt;
  if (o.joints == 6)
    c.arm_joints = {"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};
  else if (o.joints != -1 && o.joints != 4)
    throw std::invalid_argument("--joints must be 4 or 6");
  // (campaign revision, Task 5 review) --joints 4 names the config's mask, it does not set one: medium.yaml plans six
  // joints since 2026-10-30, and a run asked for four that planned six would be read as a four-joint result
  if (o.joints == 4 && c.arm_joints.size() != 4)
    throw std::invalid_argument("--joints 4: the config plans " + std::to_string(c.arm_joints.size()) +
                                " arm joints (the four-joint mask is --config .../medium_4joint.yaml)");
  // the open modes measure uncapped work (10 s) unless given; closed runs the node's cap (medium.yaml) unless given
  if (o.cap_s > 0.0) c.solve_cap_s = o.cap_s;
  else if (o.mode != "closed") c.solve_cap_s = 10.0;
  return c;
}

using Bench = mmd::BenchSetup;

Json record(const std::string & kind, double t, const mmd::PlanOutput & out, const mmd::MediumPlanner & p,
            const mmm::World & world)
{
  Json r;
  r["kind"] = kind;
  r["t"] = t;
  r["total_s"] = out.solve_s;
  r["linearize_s"] = out.linearize_s;
  r["qp_s"] = out.qp_s;
  r["merit_s"] = out.merit_s;
  r["collision_s"] = out.linearize_parts.collision_s;
  r["torque_s"] = out.linearize_parts.torque_s;
  r["cost_s"] = out.linearize_parts.cost_s;
  r["assemble_s"] = out.linearize_parts.assemble_s;
  int iterations = 0, converged = 0, feasible = 0;
  for (const auto & s : out.seeds) {
    iterations += s.iterations;
    converged += s.converged;
    feasible += s.feasible;
  }
  r["iterations"] = iterations;
  r["seeds"] = static_cast<int>(out.seeds.size());
  r["converged_seeds"] = converged;
  r["feasible_seeds"] = feasible;
  r["full_multistart"] = out.full_multistart;
  r["capped"] = out.capped;
  r["status"] = out.status;
  r["seed"] = out.seed;
  r["homotopy"] = out.homotopy;
  r["homotopy_switched"] = out.homotopy_switched;
  r["plan_length_m"] = out.samples.empty() ? 0.0 : out.samples.back().s;  // the plan's path length over the horizon
  if (const mmd::Trajectory * t_last = p.last_trajectory()) {  // the published plan's violations by kind
    const mmd::Violations v = p.problem().violations(*t_last, world, t);
    r["plan"] = {{"collision_m", v.collision_m}, {"torque", v.torque}, {"speed_mps", v.speed_mps}, {"hull", v.hull}};
    const double clear = p.problem().clearance(*t_last, world, t);
    r["clearance_m"] = std::isfinite(clear) ? Json(clear) : Json(nullptr);  // beyond the margins; null: nothing near
  }
  return r;
}

// The violations of standing at `x` (the start line at rest): what no plan from this state can avoid at its first samples.
Json start_violations(const mmd::MediumPlanner & p, const mmm::State & x, const mmm::World & world)
{
  const auto & problem = p.problem();
  const mmd::Trajectory still = problem.from_parameters(x, Eigen::Matrix<double, 9, 1>::Zero(),
                                                        Eigen::MatrixXd::Zero(problem.coordinates(), problem.basis().free_parameters()));
  const mmd::Violations v = problem.violations(still, world, 0.0);
  return {{"collision_m", v.collision_m}, {"torque", v.torque}};
}

// The measured forward speed's violation of 0 <= v <= v_max (the plan's first sample carries it).
double start_speed_violation(const mmd::MediumPlanner & p, const mmm::State & x, const Eigen::Matrix<double, 9, 1> & rate)
{
  const double v = rate(0) * std::cos(x(2)) + rate(1) * std::sin(x(2));
  return std::max({0.0, -v, v - p.problem().limits().v_max});
}

Json violations_json(const mmd::Violations & v)
{
  return {{"collision_m", v.collision_m}, {"torque", v.torque}, {"speed_mps", v.speed_mps}, {"hull", v.hull}};
}

Eigen::Matrix<double, 9, 1> rate_of(const mmm::RecordedCycle & c);

// The SCP from the recorded motion of cycles[i..] over the horizon (none when the recording ends before it): the fit's
// largest error (base position m, planned joint rad), and per variant of the seed the seed's violations and merit and
// the SCP's result. Variants keep one property of the recorded motion and take the rest from a pose seed's
// construction (the route at the reference speed, the arm held): full, base (recorded base, arm held), arm (route
// base, recorded arm), speed (the route at the recorded progress along it, arm held), path (the recorded path at the
// reference speed, arm held).
Json oracle(const mmm::Recording & rec, size_t i, const mmd::MediumPlanner & cold, const mmm::Route & route,
            const mmn::Pose2 & goal, const Bench & bench)
{
  const auto & problem = cold.problem();
  const mmm::RecordedCycle & c = rec.cycles[i];
  const double horizon = problem.basis().horizon_s();
  size_t last = i;
  while (last + 1 < rec.cycles.size() && rec.cycles[last + 1].stamp - c.stamp <= horizon + 1e-9) ++last;
  if (rec.cycles[last].stamp - c.stamp < horizon - 0.1) return nullptr;
  auto recorded = [&](double t) {  // the recorded state nearest now + t
    size_t j = i;
    while (j < last && rec.cycles[j + 1].stamp - c.stamp <= t) ++j;
    if (j < last && (rec.cycles[j + 1].stamp - c.stamp - t) < (t - (rec.cycles[j].stamp - c.stamp))) ++j;
    return rec.cycles[j].x;
  };
  const int K = problem.samples();
  std::vector<double> times(K);
  for (int k = 0; k < K; ++k) times[k] = problem.sample_time(k);
  const Eigen::Matrix<double, 9, 1> rate = rate_of(c);
  mmd::RouteTask task;
  task.route = &route;
  task.goal_s = route.length();
  task.goal_yaw = goal[2];
  task.s0 = route.project_range(c.x.head<2>(), 0.0, route.length()).s;
  const double v = problem.config().speed_fraction * problem.limits().v_max;
  auto smoothstep = [](double u) { u = std::clamp(u, 0.0, 1.0); return u * u * (3.0 - 2.0 * u); };
  // the pose seed's base at route arc length s and time t
  auto route_base = [&](mmm::State & x, double s, double t) {
    const Eigen::Vector2d p = route.at(s);
    const double blend = smoothstep(t / 1.0);  // the planner's kSeedYawBlendS
    x(0) = (1.0 - blend) * c.x(0) + blend * p.x();
    x(1) = (1.0 - blend) * c.x(1) + blend * p.y();
    x(2) = c.x(2) + blend * std::remainder(route.heading_at(s) - c.x(2), 2.0 * M_PI);
  };
  // the recorded path's arc length, for the path variant
  std::vector<double> arc{0.0};
  for (size_t j = i + 1; j <= last; ++j) arc.push_back(arc.back() + (rec.cycles[j].x.head<2>() - rec.cycles[j - 1].x.head<2>()).norm());
  const std::vector<std::string> variants = {"full", "base", "arm", "speed", "path"};
  Json out = {{"t", c.stamp}, {"recorded_arc_m", arc.back()}, {"reference_arc_m", v * horizon}};
  double s_progress = task.s0;
  std::map<std::string, std::vector<mmm::State>> states;
  for (int k = 0; k < K; ++k) {
    const double t = times[k];
    const mmm::State r = recorded(t);
    mmm::State held = r;
    held.tail<6>() = c.x.tail<6>();
    states["full"].push_back(r);
    states["base"].push_back(held);
    mmm::State arm = r;
    route_base(arm, std::min(task.goal_s, task.s0 + v * t), t);
    states["arm"].push_back(arm);
    s_progress = std::max(s_progress, route.project_range(r.head<2>(), s_progress, std::min(route.length(), s_progress + 1.0)).s);
    mmm::State speed = held;
    route_base(speed, s_progress, t);
    states["speed"].push_back(speed);
    const double want = v * t;
    size_t a = 0;
    while (a + 1 < arc.size() && arc[a + 1] <= want) ++a;
    mmm::State path = rec.cycles[i + a].x;
    path.tail<6>() = c.x.tail<6>();
    states["path"].push_back(path);
  }
  for (const auto & name : variants) {
    const mmd::Trajectory seed = problem.fit(c.x, rate, times, states[name]);
    if (name == "full") {
      double base_err = 0.0, joint_err = 0.0;
      for (int k = 0; k < K; ++k) {
        const mmm::State x = problem.state_at(seed, k);
        base_err = std::max(base_err, (x.head<2>() - states[name][k].head<2>()).norm());
        joint_err = std::max(joint_err, (x.tail<6>() - states[name][k].tail<6>()).cwiseAbs().maxCoeff());
      }
      out["fit_base_m"] = base_err;
      out["fit_joint_rad"] = joint_err;
    }
    mmd::Violations at_seed;
    const double seed_merit = problem.merit(seed, task, bench.world(), c.stamp, &at_seed);
    const auto solver = mmd::make_dense_solver(problem.config().qp_backend, mmd::DenseQpOptions{problem.config().qp_tolerance});
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                                               std::chrono::duration<double>(problem.config().solve_cap_s));
    const mmd::ScpResult r = mmd::solve_scp(problem, *solver, seed, task, bench.world(), c.stamp, deadline);
    out[name] = {{"seed_merit", seed_merit}, {"seed", violations_json(at_seed)},
                 {"seed_feasible", mmd::feasible(at_seed, problem.config())}, {"merit", r.merit},
                 {"plan", violations_json(r.violations)}, {"feasible", r.feasible}, {"converged", r.converged},
                 {"iterations", r.iterations}, {"solve_s", r.solve_s}};
  }
  return out;
}

Eigen::Matrix<double, 9, 1> rate_of(const mmm::RecordedCycle & c)
{
  Eigen::Matrix<double, 9, 1> r = Eigen::Matrix<double, 9, 1>::Zero();
  r(0) = c.odom_v * std::cos(c.x(2));
  r(1) = c.odom_v * std::sin(c.x(2));
  r(2) = c.odom_omega;
  r.tail<6>() = c.arm_v;
  return r;
}

Json run_open(const Options & o, Bench & bench)
{
  std::array<std::string, 6> joints;
  for (int i = 0; i < 6; ++i) joints[i] = mmm::kArmJoints[i];
  const mmm::Recording rec = mmm::read_recording(o.bag, joints);
  Json records = Json::array();
  mmd::MediumPlanner warm = bench.planner();
  size_t goal = 0;
  int route_id = 0;
  double next = -1e300;
  for (size_t i = 0; i < rec.cycles.size(); ++i) {
    const auto & c = rec.cycles[i];
    if (c.stamp < next) continue;
    next = c.stamp + o.spacing_s;
    // the FollowPath goal active at this cycle
    while (goal + 1 < rec.goals.size() && rec.goals[goal + 1].bag_time <= c.bag_time) ++goal;
    if (rec.goals.empty() || rec.goals[goal].bag_time > c.bag_time || rec.goals[goal].points.size() < 2) continue;
    const mmm::Route route(rec.goals[goal].points);
    if (static_cast<int>(goal) + 1 != route_id) {
      route_id = static_cast<int>(goal) + 1;
      warm.set_route(route, rec.goals[goal].goal, static_cast<uint64_t>(route_id));
    }
    if (o.warm_only) {
      records.push_back(record("warm", c.stamp, warm.plan(c.stamp, c.x, rate_of(c), bench.world()), warm, bench.world()));
      continue;
    }
    mmd::MediumPlanner cold = bench.planner();
    cold.set_route(route, rec.goals[goal].goal, 1);
    records.push_back(record("cold", c.stamp, cold.plan(c.stamp, c.x, rate_of(c), bench.world()), cold, bench.world()));
    records.back()["start"] = start_violations(cold, c.x, bench.world());
    records.back()["start"]["speed_mps"] = start_speed_violation(cold, c.x, rate_of(c));
    records.back()["remaining_m"] = route.length() - route.project_range(c.x.head<2>(), 0.0, route.length()).s;
    if (o.oracle) {
      // the same route over the whole horizon only
      size_t last = i;
      while (last + 1 < rec.cycles.size() && rec.cycles[last + 1].stamp - c.stamp <= cold.problem().basis().horizon_s()) ++last;
      const bool same_route = goal + 1 >= rec.goals.size() || rec.goals[goal + 1].bag_time > rec.cycles[last].bag_time;
      if (same_route) records.back()["oracle"] = oracle(rec, i, cold, route, rec.goals[goal].goal, bench);
    }
    records.push_back(record("warm", c.stamp, warm.plan(c.stamp, c.x, rate_of(c), bench.world()), warm, bench.world()));
  }
  return records;
}

// 0.5 x' H x + g' x, and the largest violation of the QP's bounds and rows at x.
std::pair<double, double> objective_and_violation(const mmd::DenseQp & qp, const Eigen::VectorXd & x)
{
  const Eigen::VectorXd ax = qp.A * x;
  double worst = 0.0;
  for (int i = 0; i < ax.size(); ++i) worst = std::max({worst, qp.lA(i) - ax(i), ax(i) - qp.uA(i)});
  for (int i = 0; i < x.size(); ++i) worst = std::max({worst, qp.lb(i) - x(i), x(i) - qp.ub(i)});
  return {0.5 * x.dot(qp.H * x) + qp.g.dot(x), worst};
}

Json run_qpgap(const Options & o, Bench & bench)
{
  std::array<std::string, 6> joints;
  for (int i = 0; i < 6; ++i) joints[i] = mmm::kArmJoints[i];
  const mmm::Recording rec = mmm::read_recording(o.bag, joints);
  Json records = Json::array();
  size_t goal = 0;
  double next = -1e300;
  for (const auto & c : rec.cycles) {
    if (c.stamp < next) continue;
    next = c.stamp + o.spacing_s;
    while (goal + 1 < rec.goals.size() && rec.goals[goal + 1].bag_time <= c.bag_time) ++goal;
    if (rec.goals.empty() || rec.goals[goal].bag_time > c.bag_time || rec.goals[goal].points.size() < 2) continue;
    const mmm::Route route(rec.goals[goal].points);
    mmd::MediumPlanner cold = bench.planner();
    cold.set_route(route, rec.goals[goal].goal, 1);
    cold.plan(c.stamp, c.x, rate_of(c), bench.world());
    const mmd::Trajectory * plan = cold.last_trajectory();
    if (plan == nullptr) continue;
    mmd::RouteTask task;
    task.route = &route;
    task.goal_s = route.length();
    task.goal_yaw = rec.goals[goal].goal[2];
    task.s0 = route.project_range(c.x.head<2>(), 0.0, route.length()).s;
    const mmd::MediumQp lin = cold.problem().linearize(*plan, task, bench.world(), c.stamp, 0.5);
    Json r = {{"t", c.stamp}, {"variables", lin.qp.H.rows()}, {"rows", lin.qp.A.rows()}};
    const auto reference = mmd::make_dense_solver("daqp", mmd::DenseQpOptions{1e-8})->solve(lin.qp, nullptr);
    if (!reference.ok) continue;
    const double f_ref = objective_and_violation(lin.qp, reference.x).first;
    for (const char * backend : {"hpipm", "osqp", "daqp"})
      for (const double tol : {1e-6, 1e-8}) {
        const auto res = mmd::make_dense_solver(backend, mmd::DenseQpOptions{tol})->solve(lin.qp, nullptr);
        const auto [f, violation] = objective_and_violation(lin.qp, res.x.size() == lin.qp.H.rows() ? res.x : reference.x);
        std::ostringstream name;
        name << backend << "_" << tol;
        r[name.str()] = {{"ok", res.ok}, {"gap", (f - f_ref) / std::max(1.0, std::abs(f_ref))}, {"violation", violation},
                         {"solve_s", res.solve_s}, {"iterations", res.iterations}};
      }
    records.push_back(r);
  }
  return records;
}

Json run_closed(const Options & o, Bench & bench)
{
  mmm::Route route({Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(1.0, 0.0)});
  mmn::Pose2 goal{};
  mmm::State start = mmm::State::Zero();
  if (!o.bag.empty()) {
    std::array<std::string, 6> joints;
    for (int i = 0; i < 6; ++i) joints[i] = mmm::kArmJoints[i];
    const mmm::Recording rec = mmm::read_recording(o.bag, joints);
    const auto first = std::find_if(rec.goals.begin(), rec.goals.end(), [](const auto & g) { return g.points.size() >= 2; });
    if (first == rec.goals.end() || rec.cycles.empty()) throw std::runtime_error("closed: no goal in " + o.bag);
    route = mmm::Route(first->points);
    goal = first->goal;
    const auto at = std::find_if(rec.cycles.begin(), rec.cycles.end(), [&](const auto & c) { return c.bag_time >= first->bag_time; });
    start = (at != rec.cycles.end() ? *at : rec.cycles.front()).x;
  } else {
    const auto & spec = *bench.scene().scenario;
    const auto s = spec.at("start"), g = spec.at("goal");
    goal = {g.at(0).get<double>(), g.at(1).get<double>(), g.at(2).get<double>()};
    route = mmm::Route({Eigen::Vector2d(s.at(0).get<double>(), s.at(1).get<double>()), Eigen::Vector2d(goal[0], goal[1])});
    start << s.at(0).get<double>(), s.at(1).get<double>(), s.at(2).get<double>(),
      bench.poses().at(spec.value("arm_pose", std::string("carry")));
  }
  const mmd::MediumConfig & profile = bench.config();
  mmm::MpcConfig b5_config = mmm::load_mpc_config(share("mobile_manipulator_mpc") + "/config/wholebody_mpc.yaml");
  // B5's limit on a medium plan's age, as navigation.launch.py derives it from the profile: the period, the cap and
  // eight B5 cycles (0.5 s at 5 Hz, 0.84 s at 2.5 Hz)
  b5_config.medium_stale_s = o.medium_stale_s > 0.0 ? o.medium_stale_s : 1.0 / profile.rate_hz + profile.solve_cap_s + 0.16;
  const auto b5 = mmm::build_controller(b5_config, bench.limits(), bench.urdf(), bench.payload(), 50.0, false);
  const mmm::PostureTargets posture =
    mmm::posture_targets(bench.payload(), b5_config.comfort_pose, b5_config.posture_mode, b5_config.tight_poses);
  mmd::MediumPlanner medium = bench.planner();
  medium.set_iteration_budget(o.iteration_budget);
  if (o.iteration_budget > 0 && o.cap_s <= 0.0) medium.set_solve_cap_s(10.0);  // a budget alone cuts the cycles
  mmd::ClosedLoopOptions co;
  co.timeout_s = o.timeout_s;
  co.medium = !o.b5_only;
  // with a budget the run is the same on any host: the plans' latency fixed too (the profile's cap), unless given
  if (o.fixed_latency_s > 0.0) co.fixed_latency_s = o.fixed_latency_s;
  else if (o.iteration_budget > 0) co.fixed_latency_s = profile.solve_cap_s;
  Json trace = Json::array();
  if (o.trace)
    co.on_plan = [&](double t, const mmm::State & x, const mmd::PlanOutput & out) {
      Json seeds = Json::array();
      for (const auto & st : out.seeds)
        seeds.push_back({{"name", st.name}, {"homotopy", st.homotopy}, {"feasible", st.feasible}, {"merit", st.merit},
                         {"slack", st.slack}, {"iterations", st.iterations}, {"converged", st.converged},
                         {"merged", st.merged}, {"solve_s", st.solve_s}, {"progress_m", st.progress_m}, {"resumed", st.resumed}});
      trace.push_back({{"t", t}, {"x", {x(0), x(1), x(2)}}, {"status", out.status}, {"seed", out.seed},
                       {"homotopy", out.homotopy}, {"cost", out.cost}, {"capped", out.capped},
                       {"full_multistart", out.full_multistart}, {"solve_s", out.solve_s},
                       {"plan_length_m", out.samples.empty() ? 0.0 : out.samples.back().s}, {"seeds", seeds}});
    };
  const auto t0 = std::chrono::steady_clock::now();
  const mmd::ClosedLoopResult r =
    mmd::run_closed_loop(*b5, medium, b5_config, posture, route, goal, start, bench.world(), bench.primitives(), co);
  Json fallbacks = Json::object();
  for (const auto & [reason, count] : r.fallbacks) fallbacks[reason] = count;
  return Json::array({{{"kind", o.b5_only ? "b5" : "f2"}, {"reached", r.reached}, {"end_status", r.end_status},
                       {"medium_period_s", 1.0 / bench.config().rate_hz},
                       {"time_s", r.time_s}, {"b5_cycles", r.b5_cycles}, {"following_cycles", r.following_cycles},
                       {"fallbacks", fallbacks}, {"executed_slack_plans", r.executed_slack_plans},
                       {"max_executed_slack_m", r.max_executed_slack_m},
                       {"min_clearance_m", std::isfinite(r.min_clearance_m) ? Json(r.min_clearance_m) : Json(nullptr)},
                       {"max_torque_ratio", r.max_torque_ratio}, {"medium_cycles", r.medium_cycles},
                       {"medium_capped", r.medium_capped}, {"medium_infeasible", r.medium_infeasible},
                       {"medium_solve_s", r.medium_solve_s}, {"first_side", r.first_side},
                       {"homotopy_switches_after_first", r.homotopy_switches_after_first},
                       {"side_sequence", r.side_sequence},
                       {"followed_infeasible_cycles", r.followed_infeasible_cycles},
                       {"followed_infeasible_plans", r.followed_infeasible_plans},
                       {"final", {r.final_state(0), r.final_state(1), r.final_state(2)}},
                       {"goal", {goal[0], goal[1], goal[2]}},
                       {"wall_s", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count()},
                       {"trace", trace}}});
}

Json run_synthetic(const Options & o, Bench & bench)
{
  const auto & spec = *bench.scene().scenario;
  const auto start = spec.at("start"), goal = spec.at("goal");
  const Eigen::Vector2d a(start.at(0).get<double>(), start.at(1).get<double>()), b(goal.at(0).get<double>(), goal.at(1).get<double>());
  const mmm::Route route({a, b});
  const std::string arm = spec.value("arm_pose", std::string("carry"));
  const mmd::Joints q = bench.poses().at(arm);
  const double yaw = std::atan2(b.y() - a.y(), b.x() - a.x());
  Json records = Json::array();
  mmd::MediumPlanner warm = bench.planner();
  warm.set_route(route, {b.x(), b.y(), goal.at(2).get<double>()}, 1);
  double t = 0.0;
  for (double s = 0.0; s < route.length() - 0.5; s += o.spacing_m, t += o.spacing_m / 0.24) {
    const Eigen::Vector2d p = route.at(s);
    mmm::State x;
    x << p.x(), p.y(), yaw, q;
    const Eigen::Matrix<double, 9, 1> rate = Eigen::Matrix<double, 9, 1>::Zero();
    mmd::MediumPlanner cold = bench.planner();
    cold.set_route(route, {b.x(), b.y(), goal.at(2).get<double>()}, 1);
    records.push_back(record("cold", t, cold.plan(t, x, rate, bench.world()), cold, bench.world()));
    records.back()["start"] = start_violations(cold, x, bench.world());
    records.push_back(record("warm", t, warm.plan(t, x, rate, bench.world()), warm, bench.world()));
  }
  return records;
}
Json run_postures(const Options & o, const Bench & bench)
{
  const Json & spec = *bench.scene().scenario;
  std::vector<Eigen::Vector2d> points;
  if (spec.contains("route"))
    for (const auto & q : spec.at("route")) points.emplace_back(q.at(0).get<double>(), q.at(1).get<double>());
  else
    points = {Eigen::Vector2d(spec.at("start").at(0).get<double>(), spec.at("start").at(1).get<double>()),
              Eigen::Vector2d(spec.at("goal").at(0).get<double>(), spec.at("goal").at(1).get<double>())};
  const mmm::Route route(points);
  double at = std::numeric_limits<double>::quiet_NaN();
  for (const auto & obstacle : spec.value("obstacles", Json::array())) {
    if (obstacle.at("name").get<std::string>() != o.around) continue;
    at = route.project_range(Eigen::Vector2d(obstacle.at("x").get<double>(), obstacle.at("y").get<double>()), 0.0,
                             route.length()).s;
  }
  if (!std::isfinite(at)) throw std::runtime_error("postures: the scenario has no obstacle " + o.around);
  // a free posture may hold the panel as far before or behind the base as the arm reaches (1.6 m with the panel's
  // half diagonal), so the base drives that far up to the obstacle and beyond it
  const double s0 = std::max(0.0, at - 1.6), s1 = std::min(route.length(), at + 1.6);
  // B5's collision settings: its panel-against-arm-link rows are what keeps a planned posture executable (F2's own
  // problem has the panel against the base and the floor only)
  const mmm::CollisionModel model(
    bench.primitives(), mmm::load_mpc_config(share("mobile_manipulator_mpc") + "/config/wholebody_mpc.yaml").collision);
  const auto obstacles = bench.world().at(0.0, 0.0);
  const mmd::MediumPlanner planner = bench.planner();
  const auto & problem = planner.problem();
  const mmm::World empty;
  mmd::PostureSearch search;
  search.free = mmd::joint_indices(bench.config().arm_joints);
  search.lower = bench.limits().q_min;
  search.upper = bench.limits().q_max;
  search.samples = o.samples;
  search.lateral_max_m = 0.25;  // as geometry's sideways search
  search.finalists = 16;
  search.refine_steps = 800;
  search.admissible = [&](const mmm::State & x) {
    const mmd::Trajectory still = problem.from_parameters(
      x, Eigen::Matrix<double, 9, 1>::Zero(), Eigen::MatrixXd::Zero(problem.coordinates(), problem.basis().free_parameters()));
    const mmd::Violations v = problem.violations(still, empty, 0.0);
    return v.collision_m <= 1e-6 && v.torque <= 1e-6;
  };
  mmd::Joints q0 = bench.poses().at(spec.value("arm_pose", std::string("carry")));
  if (!o.start.empty()) {  // --start a,b,c,d,e,f: the search's first posture (and the joints not searched)
    std::stringstream in(o.start);
    std::string item;
    std::vector<double> values;
    while (std::getline(in, item, ',')) values.push_back(std::stod(item));
    if (values.size() != 6) throw std::invalid_argument("--start takes six joint angles a,b,c,d,e,f");
    for (int j = 0; j < 6; ++j) q0(j) = values[j];
  }
  Json records = Json::array();
  for (const auto & p : mmd::best_postures(model, obstacles, route, s0, s1, q0, search)) {
    // the search's settings in every record (the options name the bench's): what the result depends on
    Json r = {{"q", std::vector<double>(p.q.data(), p.q.data() + 6)}, {"room_m", p.room_m}, {"at_s", p.at_s},
              {"link", p.link}, {"obstacle", p.obstacle}, {"lateral_m", p.lateral_m}, {"span", {s0, s1}},
              {"free", search.free}, {"around", o.around}, {"start", std::vector<double>(q0.data(), q0.data() + 6)},
              {"samples", search.samples}, {"finalists", search.finalists}, {"refine_steps", search.refine_steps},
              {"lateral_max_m", search.lateral_max_m}, {"seed", search.seed}};
    if (records.size() < 3) {
      const mmd::PassageRoom full = mmd::passage_room(model, obstacles, route, s0, s1, p.q);
      r["passage_room_m"] = full.room_m;
      r["passage_pair"] = {full.link, full.obstacle};
      r["keeps_b5_margin"] = full.room_m >= 0.05;
    }
    records.push_back(r);
  }
  return records;
}

Json run_geometry(const Bench & bench, double extra)
{
  const Json & spec = *bench.scene().scenario;
  std::vector<Eigen::Vector2d> points;
  if (spec.contains("route"))
    for (const auto & q : spec.at("route")) points.emplace_back(q.at(0).get<double>(), q.at(1).get<double>());
  else
    points = {Eigen::Vector2d(spec.at("start").at(0).get<double>(), spec.at("start").at(1).get<double>()),
              Eigen::Vector2d(spec.at("goal").at(0).get<double>(), spec.at("goal").at(1).get<double>())};
  const mmm::Route route(points);
  double s0 = route.length(), s1 = 0.0;
  for (const auto & obstacle : spec.value("obstacles", Json::array())) {
    // Task 3 review I1: the whole route's nearest point (a NaN hint projected onto the segments' infinite lines)
    const double s =
      route.project_range(Eigen::Vector2d(obstacle.at("x").get<double>(), obstacle.at("y").get<double>()), 0.0,
                          route.length()).s;
    s0 = std::min(s0, s - 0.6);
    s1 = std::max(s1, s + 0.6);
  }
  if (s1 < s0) throw std::runtime_error("geometry: the scenario has no obstacles");
  const mmm::CollisionModel model(bench.primitives(), mmm::CollisionConfig{});
  const auto obstacles = bench.world().at(0.0, 0.0);
  Json records = Json::array();
  for (const auto & [name, q] : bench.poses()) {
    const mmd::PassageRoom r = mmd::passage_room(model, obstacles, route, s0, s1, q);
    records.push_back({{"pose", name}, {"room_m", r.room_m}, {"at_s", r.at_s}, {"lateral_m", r.lateral_m},
                       {"yaw_rad", r.yaw_rad}, {"link", r.link}, {"obstacle", r.obstacle},
                       {"keeps_b5_margin", r.room_m >= 0.05}, {"keeps_plan_margin", r.room_m >= 0.05 + extra},
                       {"plan_margin_m", 0.05 + extra}, {"span", {s0, s1}}});
  }
  return records;
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    const Options o = parse(argc, argv);
    Bench bench(config_of(o), o.scenario);
    Json out;
    const auto & c = bench.config();
    out["options"] = {{"mode", o.mode}, {"bag", o.bag}, {"scenario", o.scenario}, {"backend", c.qp_backend},
                      {"tolerance", c.qp_tolerance}, {"segments", c.bezier.segments}, {"horizon_s", c.bezier.horizon_s},
                      {"collision_dt", c.collision_dt}, {"torque_dt", c.torque_dt},
                      {"joints", static_cast<int>(c.arm_joints.size())}, {"cap_s", c.solve_cap_s},
                      {"config", o.config}};
    out["records"] = o.mode == "open"     ? run_open(o, bench)
                     : o.mode == "qpgap"  ? run_qpgap(o, bench)
                     : o.mode == "closed" ? run_closed(o, bench)
                     : o.mode == "geometry" ? run_geometry(bench, o.extra)
                     : o.mode == "postures" ? run_postures(o, bench)
                                          : run_synthetic(o, bench);
    std::ofstream(o.out) << out.dump(1) << "\n";
    std::cout << out["records"].size() << " records -> " << o.out << "\n";
    return 0;
  } catch (const std::exception & e) {
    std::cerr << "medium_bench: " << e.what() << "\n";
    return 1;
  }
}
