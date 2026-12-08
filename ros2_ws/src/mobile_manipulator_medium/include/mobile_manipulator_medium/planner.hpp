#pragma once
// The medium-horizon planner (Phase 5A spec Section 3.5): multi-start SCP from seeds, the merge of seeds that end in the
// same solution, the choice of the cheapest feasible one, the homotopy hysteresis, the solve cap, and the plan as
// samples by arc length for B5 (MediumPlan). ROS-free; medium_horizon_node and the benches drive it.
#include <functional>
#include <array>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "mobile_manipulator_medium/dense_qp.hpp"
#include "mobile_manipulator_medium/problem.hpp"
#include "mobile_manipulator_medium/scp.hpp"
#include "mobile_manipulator_medium/seed_pool.hpp"
#include "mobile_manipulator_navigation/scenario_spec.hpp"

namespace mobile_manipulator_medium
{
struct PlanSample
{
  double s, x, y, yaw, speed;  // arc length along the planned path from its first sample; map pose; speed (m/s)
  Joints q;                    // the planned joints; the others at the comfort pose
  double t = 0.0;              // phase 5B: the trajectory time the sample was taken at (s from the plan's start)
};

struct SeedStats
{
  std::string name, homotopy;
  double merit = 0.0, slack = 0.0, solve_s = 0.0;
  double progress_m = 0.0;  // how far along the route the solution ends (MediumPlanner::progress)
  int iterations = 0;
  bool converged = false, feasible = false;
  bool merged = false;  // ended within kMergeTolerance of an earlier seed's solution
  bool resumed = false;  // went on from its last turn's iterate (the cap cut that turn short)
  Violations violations;  // the solution's, per kind, with the deepest collision row (medium diagnosis Task 1)
  bool interrupted = false;  // the cap cut this turn short (the seed is dropped this cycle)
  std::map<std::string, double> cost_terms;  // the solution's cost terms (set_record_cost_terms; Task 4b)
  // Phase 5B slice 3: with a passage ahead (passage_commitment) and the solution ending committed to it, whether its
  // last posture passes the rest of it (MediumPlanner::passes); unset otherwise
  std::optional<bool> passable;
  // Phase 5B Task 13: with passage.inside_side_rule at a passage after a turn, whether the solution pans to the
  // outside of that turn (outside_pan); unset otherwise
  std::optional<bool> outside;
  bool held = false;  // Phase 5B slice 3b: a pose seed built holding the base first
};

// Phase 5B slice 3b revised (Task 7 review I1): two homotopy labels name the same homotopy without their passage class
// (`+pass` / `+blocked`); the hysteresis compares labels with it, the class decides eligibility only.
bool same_homotopy(const std::string & a, const std::string & b);

// Phase 5B slice 3b: a solved seed for the commitment rule (passable: MediumPlanner::passes, unset when not judged).
struct CommitmentCandidate
{
  bool feasible = false;
  std::optional<bool> passable;
};
// The eligible ones: feasible and not blocked (passable false) if any such; else every feasible one.
std::vector<bool> commitment_eligible(const std::vector<CommitmentCandidate> & candidates);
// Phase 5B Task 13 (passage.inside_side_rule): a plan whose shoulder pan (its least and largest over the plan) leaves
// kPanSideRad to the outside of the route's turn at the passage (inside_side +1: left, -1: right; 0: no turn, never).
bool outside_pan(double pan_min, double pan_max, int inside_side);
struct SideCandidate
{
  bool feasible = false;
  bool outside = false;
};
// The eligible ones: feasible and not outside if any such; else every feasible one.
std::vector<bool> side_eligible(const std::vector<SideCandidate> & candidates);
// Phase 5B slice 3b (Task 7b review I2): whether the published plan counts as waiting: `waits` (MediumPlanner::waits),
// or a plan that does not move (`moves` false) and that the class never judged (`judged` false: a judged passable plan
// slowed by the speed schedule in a passage is the plan to follow, Task 7c review I1; a judged blocked one gets the
// reconfigure help as a blocked incumbent) which the commitment rule chose
// over a cheaper feasible blocked plan (`rule_chose_costlier`): the reconfigure help (the waiting share, every pose
// seed, holding first) then starts.
bool waits_under_commitment(bool waits, bool rule_chose_costlier, bool judged, bool moves);

struct PlanOutput
{
  uint64_t route_id = 0, plan_id = 0;
  std::string status;  // ok, infeasible, stale_reused
  double planned_at = 0.0;  // the cycle time the samples were planned at (a stale_reused plan keeps its own)
  std::string seed, homotopy;
  double cost = 0.0, solve_s = 0.0, linearize_s = 0.0, qp_s = 0.0, merit_s = 0.0, splice_s = 0.0;
  LinearizeTiming linearize_parts;  // summed over the seeds
  bool full_multistart = false, capped = false;
  bool homotopy_switched = false;  // the swing side flipped (left <-> right) against the last published plan
  bool waiting = false;  // the planner's waiting state after this cycle: its plan does not get anywhere (widens the next)
  // the wall-clock cap (not the iteration budget) cut this cycle (medium diagnosis Task 4). With parallel_seeds above 1,
  // `capped` and `deadline_cut` mean a seed not started or interrupted (review plan item 2), not the serial loop's shared
  // budget or deadline reached after a seed: not comparable between the two.
  bool deadline_cut = false;
  // Phase 5B slice 2: the published solution is feasible at B5's margins (feasible_for_b5; with plan_extra_arm_m 0 the
  // same as status ok); false for a cycle the cap cut before any solve, a stale_reused plan keeps the last's.
  bool feasible_b5 = false;
  std::optional<Passage> passage;  // Phase 5B slice 3: the cycle's passage (RouteTask::passage)
  double s0 = 0.0;                 // the cycle's start arc length (RouteTask::s0)
  std::optional<double> passage_target;  // Phase 5B Task 12 (A): the cycle's passage clearance target (term on only)
  std::vector<PlanSample> samples;
  std::vector<SeedStats> seeds;
  // Spec 4B-2: the plan every kDisplayStepS from 0 to the horizon, [t, x, y, yaw, q0..q5], for display only (B5 reads
  // samples); filled after the solve, empty for a reused plan
  std::vector<std::array<double, 10>> display;
  // Review plan item 2, with parallel_seeds above 1 only (empty with 1): per round, the SCP iterations each lane (worker)
  // spent (deterministic: the Plans trace), and per round its wall time (the summary only: no wall clock in run logs).
  std::vector<std::vector<int>> round_lanes;
  std::vector<double> round_wall_s;
};

// The homotopy of a plan: "left" / "right" when shoulder_pan leaves +-kPanSideRad, "lowered" when the panel top drops
// more than kLoweredM below the comfort pose's, joined with "+"; otherwise "comfort".
// (0.8 rad: the comfort plan's pan drifts to 0.5-0.63 rad on an approach, the swings through a gate reach 0.98-1.39 rad;
// campaign A, 2026-11-01)
constexpr double kPanSideRad = 0.8, kLoweredM = 0.03;
// Seeds whose solutions' control points differ by less than this (max-norm, m or rad) are one solution.
constexpr double kMergeTolerance = 0.02;

// A heading error beyond this stops the base to turn in place (the seeds' pacing).
constexpr double kTurnInPlaceRad = 0.5;

// Phase 5B Task 11: the route's turn at a passage: its signed heading change (rad; left, counter-clockwise, positive;
// summed along the route, so a turn-around is +-pi) from kPassageApproachM before the passage's start to its narrowest
// point. (R4's door: the passage starts 0.7 m of arc before the door plane, inside the route's last turn.)
constexpr double kPassageApproachM = 1.5;
double passage_turn(const mmm::Route & route, const Passage & passage);
// The inside of a turn: +1 left, -1 right; 0 for a turn below kPassageTurnRad (a straight approach: no side).
constexpr double kPassageTurnRad = 0.3;
int inside_side(double turn);

// Phase 5B Task 11 step 3: an arm pose mirrored across the base's x-z plane (the pan and the two wrist rolls,
// wrist_1 and wrist_3, negated): vertical_carry_right is vertical_carry's.
Joints mirrored_pose(const Joints & q);
// The seed poses of passage.edge_pose (MediumPlanner::seed_pose): the pose and its mirror.
inline const char * const kEdgeSeed = "edge_on";
inline const char * const kEdgeSeedRight = "edge_on_right";

// The iterations an incumbent that waits gets before the pose seeds (the rest of the budget goes to them).
constexpr int kWaitingIncumbentIterations = 5;

// The base along `route` as the skid-steer drives it (the seeds' base, Task 9 CP: a constant speed along the route's
// polyline asks for instant turns at its corners, and the SCP rarely recovers from that): from `start` (position, yaw)
// at forward speed `v_start` and yaw rate `w_start` (the measured ones, which the fit pins), the yaw follows the route's heading within omega_max and yaw_accel; the speed, at most
// `v_ref(s)` (at arc length s) and changed within accel and decel, falls with the heading error to a stop beyond kTurnInPlaceRad, brakes
// ahead of the next such corner and stops at `goal_s`. The position is the route's at the arc length reached (from
// `s0`), blended from the start position over the first second. One pose (x, y, yaw; the yaw continuous) per entry of
// `times` (s from the start, increasing). Until `hold_s` the speed reference is 0 (the base stops and may turn: a seed
// that reconfigures in place first).
std::vector<Eigen::Vector3d> paced_route(const mmm::Route & route, double s0, double goal_s, const mmm::State & start,
                                         double v_start, double w_start, const std::function<double(double)> & v_ref,
                                         const mmm::Limits & limits, const std::vector<double> & times,
                                         double hold_s = 0.0);

// Phase 5C Task 4 (design D3: "when the robot already stands inside a reservation, F2 must not become infeasible
// because of it"): the reserved boxes as a plan from `x` can use them, and whether the robot must stop (`stop`: the
// stepper refuses the commands and brakes, G3).
// - A walking worker's strip ("…/ahead", "…/back") the start is inside (F2's margins): left out, and stop.
// - A stop box ("…/stop") the start is inside by up to 5 cm (tracking error while passing a standing worker): shrunk
//   about its centre until the start is clear of it by 5 mm.
// - A stop box the start is deeper inside (a worker stopped close to the robot): back to the worker's own box (shrunk
//   by `grown_m`) for F2, and listed in `deep` as given: the stepper refuses the commands that would bring the robot
//   closer to it (G8: it does not creep up to a worker who stopped in front of it) and lets the others through (a
//   turn away, driving on past a worker beside or behind it).
constexpr double kDeepToleranceM = 0.05;  // this far inside a stop box is tracking error; deeper is "deep"
struct FittedReservations
{
  std::vector<mmm::ObstacleBox> boxes;
  bool stop = false;
  std::vector<mmm::ObstacleBox> deep;  // the stop boxes, as given, that the start is more than 5 cm inside
};
FittedReservations fit_reservations(const MediumProblem & problem, const mmm::State & x, std::vector<mmm::ObstacleBox> reserved,
                                    double grown_m, double now);

class MediumPlanner
{
public:
  // `seed_poses` by name (the qualified poses; every name of the config's seeds but "previous" must be one, or one with
  // planned joints offset, seed_pose, else std::invalid_argument); `panel_half_size` the payload box's half extents (the "panel" frame's axes).
  MediumPlanner(MediumProblem problem, std::unique_ptr<DenseQpSolver> solver, std::map<std::string, Joints> seed_poses,
                Eigen::Vector3d panel_half_size);

  // A route (copied) and goal; the next plan is a full multi-start. The same goal as before is a replan of the same
  // task (B5 announces every one): the published plan stays the incumbent and carries on at once (true): last_plan()
  // is it under the new route_id and a new plan_id, spliced on the new route, to publish before the next solve (B5
  // falls back to the frozen B5 on another route_id). A new goal starts over (false), as does a first route.
  // force_new_goal resets the incumbent even when the accepted destination has identical coordinates.
  bool set_route(const mmm::Route & route, const mobile_manipulator_navigation::Pose2 & goal, uint64_t route_id,
                 bool force_new_goal = false);
  // The plan last published or carried on (empty before the first plan and after a new goal).
  const PlanOutput & last_plan() const { return out_; }
  bool has_route() const { return route_.has_value(); }
  void request_full_multistart() { full_requested_ = true; }
  void set_solve_cap_s(double seconds) { cap_s_ = seconds; }
  // SCP iterations per cycle over all its seeds (0: none), cutting the cycle as the cap does: a cap the same on any
  // host (the benches' reproducible stand-in for the cap under load).
  void set_iteration_budget(int iterations) { iteration_budget_ = iterations; }
  // Medium diagnosis Task 4 (the fork): from the next cycle on, the arm and panel margin (MediumProblem::set_arm_margin),
  // the per-seed SCP cap (scp.max_iter), or the pose seeds tried in turn (each a config seed other than "previous";
  // the rotation restarts). std::invalid_argument for a value the planner cannot run with.
  void set_arm_margin(double margin_m);
  void set_max_iter(int iterations);
  // Phase 5B Task 2 (the fork): F2's skid weight from the next cycle on (MediumProblem::set_skid_weight).
  void set_skid_weight(double weight);
  // Review-fixes mouth investigation (the fork): every collision row planned at B5's margins plus `extra_m` from the
  // next cycle on (MediumProblem::set_plan_extra).
  void set_plan_extra(double extra_m);
  void set_pose_seeds(const std::vector<std::string> & names);
  // The iterations an incumbent that waits gets before the pose seeds (default kWaitingIncumbentIterations, 5).
  void set_waiting_iterations(int iterations);
  // Medium diagnosis Task 4b: each seed's SeedStats::cost_terms (an extra evaluation per seed; the plans unchanged).
  void set_record_cost_terms(bool on) { record_cost_terms_ = on; }
  // Phase 5B slice 3b: the commitment rule (default: passage.commitment). With it, a feasible plan that ends committed
  // with a blocked posture (SeedStats::passable false) is not eligible while another feasible plan is, and a blocked
  // incumbent makes the cycle try every pose seed, holding the base first. Off, the classes are still recorded.
  void set_commitment_rule(bool on) { commitment_rule_ = on; }
  // Whether this cycle's pose seeds are built holding the base first (the published plan waits, or it is blocked).
  bool holding_first() const { return waiting_ || blocked_; }
  // Phase 5B slice 3c: the passable posture kept for the passage ahead (the first published plan that passes it),
  // the lead term's target; none without a passage or before such a plan.
  const std::optional<Joints> & kept_passage_pose() const { return kept_pose_; }
  // Phase 5B Task 11 (passage.inside_side_seed): the inside of the route's turn at the passage ahead (+1 left, -1
  // right; 0: no passage, a straight approach or the switch off). The side pose seeds on the other side (the pan beyond
  // kPanSideRad the other way) are not offered while it is set. Kept for the passage once found (a route update that
  // starts at the robot drops the turn behind it).
  int passage_inside_side() const { return inside_side_; }
  // Phase 5B Task 12 (passage.retry_passable_seed): the pose seed the published plan descends from ("previous" carries
  // its plan's origin on), and the one retried while the passage it last won passable for is ahead ("" for none)
  const std::string & plan_origin() const { return origin_; }
  const std::string & retried_seed() const { return retry_seed_; }
  const MediumProblem & problem() const { return problem_; }
  // Phase 5C Task 4: for the plans from now on, where the seeds' speed share is capped (the slow pass by a standing
  // worker). Empty: as before.
  void set_slow_zones(std::vector<SlowZone> slow) { slow_ = std::move(slow); }
  // The solution the last plan published (none before the first plan or after a new route).
  const Trajectory * last_trajectory() const { return last_ ? &*last_ : nullptr; }

  // One cycle at `now` (seconds) from the measured state and its rate (d/dt of x, y, yaw and the six joints).
  // Throws std::logic_error without a route.
  const PlanOutput & plan(double now, const mmm::State & measured, const Eigen::Matrix<double, 9, 1> & rate,
                          const mmm::World & world);

  // A seed's arm pose: a qualified pose by name, or "pose+joint:offset[+joint:offset...]" (rad) with each joint one the
  // plan moves (the 6-joint mask's wrist seeds: the panel rolled or pitched; seeds only, nothing qualified).
  // Throws std::invalid_argument for an unknown pose or joint, a joint not planned or a malformed offset.
  Joints seed_pose(const std::string & name) const;

  std::string homotopy_label(const Trajectory & t) const;
  double panel_top(const mmm::State & x) const;

private:
  std::vector<SlowZone> slow_;  // phase 5C Task 4 (set_slow_zones)

  // The least-squares trajectory through the start state closest to `targets` (samples x coordinates) at the samples.
  Trajectory fit(const mmm::State & start, const Eigen::Matrix<double, 9, 1> & rate, const Eigen::MatrixXd & targets) const;
  // `hold_first`: the base holds while the joints reach the pose at half their speed limits, then drives (a seed from a
  // standstill in front of a tight place); otherwise the joints reach it over the first half of the horizon while the
  // base drives.
  Trajectory pose_seed(const Joints & pose, const mmm::State & start, const Eigen::Matrix<double, 9, 1> & rate,
                       const RouteTask & task, bool hold_first = false) const;
  // `t` (planned at `planned_at`) at now, held at its end beyond the horizon, through the measured start.
  Trajectory shifted(const Trajectory & t, double planned_at, double now, const mmm::State & start,
                     const Eigen::Matrix<double, 9, 1> & rate) const;
  std::vector<PlanSample> samples_of(const Trajectory & t) const;
  std::vector<std::array<double, 10>> display_of(const Trajectory & t) const;
  // A plan moves when its path covers at least `share` of min(the reach at the reference speed over the horizon, the
  // route left), or the goal is within 0.1 m (0.5: tools/medium_bench.py progressing).
  bool moving(const std::vector<PlanSample> & samples, const RouteTask & task, double share = 0.5) const;
  // A plan waits when it does not move and is not short for a turn in place (the route's heading more than
  // kTurnInPlaceRad from its yaw within the distance moving asks for, where paced_route stops to turn).
  bool waits(const std::vector<PlanSample> & samples, const RouteTask & task, double share = 0.5) const;
  // How far along the route (from task.s0) the trajectory ends.
  double progress(const Trajectory & t, const RouteTask & task) const;
  // Phase 5B slice 3: for a plan that ends committed to task.passage (within commit_m before it or inside it), whether
  // its last posture passes the rest of the passage from the plan's end (MediumProblem::passable, cached per posture to
  // kPassableCacheRad, the check's start and the passage); none for a plan that crosses it or ends further back
  std::optional<bool> passes(const Trajectory & t, const RouteTask & task, const mmm::World & world, double now);

  MediumProblem problem_;
  std::unique_ptr<DenseQpSolver> solver_;  // the serial loop's (parallel_seeds 1); null once the pool owns it
  // Review plan item 2: the workers solving a cycle's seeds side by side (parallel_seeds above 1), worker 0 with the
  // injected solver; null with 1. By pointer, so the planner stays movable.
  std::unique_ptr<SeedPool> pool_;
  std::map<std::string, Joints> seed_poses_;
  Eigen::Vector3d panel_half_;
  double comfort_top_;
  Eigen::MatrixXd fit_;  // free_parameters x samples: the least-squares map of the sample values
  double cap_s_;
  int iteration_budget_ = 0;

  std::optional<mmm::Route> route_;
  mobile_manipulator_navigation::Pose2 goal_{};
  uint64_t route_id_ = 0, plan_id_ = 0;
  bool new_route_ = false, full_requested_ = false;
  double s0_hint_ = 0.0, last_full_ = -1e300;
  size_t rotation_ = 0;  // the next pose seed in turn (seeds_per_cycle)
  std::optional<std::vector<std::string>> pose_seeds_;  // set_pose_seeds; none: the config's
  bool record_cost_terms_ = false;
  int waiting_iterations_ = kWaitingIncumbentIterations;  // set_waiting_iterations
  std::optional<Trajectory> last_;  // the published solution and when it was planned
  double last_now_ = 0.0;
  std::string incumbent_;
  bool waiting_ = false;  // the last published ok plan waits (waits, or waits_under_commitment with the rule)
  bool commitment_rule_ = false;  // set_commitment_rule (the constructor: passage.commitment)
  bool blocked_ = false;  // the last published plan ends committed with a blocked posture (with the rule)
  std::string last_side_;  // the side of the last published plan that had one ("left", "right")
  // The pose seeds the cap cut short, their last iterate and when: the next turn goes on from it (within kResumeMaxAgeS).
  std::map<std::string, std::pair<Trajectory, double>> resume_;
  std::map<std::vector<long>, bool> passable_cache_;  // passes(): per quantized posture, for passable_key_
  std::vector<long> passable_key_;                    // the passage (and route) the cache is for
  std::optional<Joints> kept_pose_;                   // kept_passage_pose
  std::optional<Eigen::Vector2d> kept_at_;            // where its passage's narrowest point was (the world, not arc)
  int inside_side_ = 0;                               // passage_inside_side
  std::string origin_;                                // plan_origin
  std::string retry_seed_;                            // retried_seed
  std::optional<Eigen::Vector2d> retry_at_;           // where its passage's narrowest point was (the world)
  std::optional<Eigen::Vector2d> inside_at_;          // where that passage's narrowest point was (the world)
  std::optional<Eigen::Vector2d> edge_judged_at_;     // passage.lead_edge: the passage the edge pose was judged for ...
  int edge_judged_side_ = 0;                          // ... and the inside side then
  PlanOutput out_;
};
}  // namespace mobile_manipulator_medium
