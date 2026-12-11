#pragma once
#include <cmath>
#include <map>
#include <limits>
// A plant session (MuJoCo plant spec Section 6.1, plan Task 8): one scenario at a time on the MuJoCo plant with B5 and
// (optionally) the medium planner, stepped one B5 cycle at a time. It runs a recording's goals in order (a mission,
// the plant's state carried over) or a goal it is given (a straight route from the robot), emits frames (state,
// plans, scans, events) for the run log and the demo stream, and summarizes the run as medium_bench closed records do,
// plus the plant's fields. Seeds perturb the start pose (+-1 mm, +-1 mrad; CP1) and drive the plant's noise.
#include <nlohmann/json.hpp>

#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "mobile_manipulator_campaign/closed_loop_case.hpp"
#include "mobile_manipulator_campaign/goal_manager.hpp"
#include "mobile_manipulator_campaign/goal_records.hpp"
#include "mobile_manipulator_campaign/observation_adapter.hpp"
#include "mobile_manipulator_campaign/perception_feed.hpp"
#include "mobile_manipulator_campaign/worker_policy.hpp"
#include "mobile_manipulator_campaign/perception_metrics.hpp"
#include "mobile_manipulator_campaign/mujoco_plant.hpp"
#include "mobile_manipulator_campaign/session_plant.hpp"
#include "mobile_manipulator_medium/closed_loop.hpp"
#include "mobile_manipulator_mpc/replay.hpp"
#include "mobile_manipulator_mpc/stop_check.hpp"
#include "mobile_manipulator_perception/perception.hpp"
#include "mobile_manipulator_plant/frames.hpp"
#include "mobile_manipulator_plant/run_log.hpp"
#include "mobile_manipulator_routing/search.hpp"
#include "mobile_manipulator_routing/smac/node_lattice.hpp"

namespace mobile_manipulator_campaign
{
// Spec 4C: `path` if no such file exists, else the stem with -2, -3... before the extension, the first that does not
// exist (a run log is never overwritten)
std::string free_log_path(const std::string & path);

struct RoutingInputs;
// A recording's goals as a mission: Nav2 publishes a /plan per replan, so consecutive plans to the same goal (within
// 1e-6 in x, y and yaw) are one goal with the run's first route; plans of fewer than two points are skipped.
std::vector<mobile_manipulator_mpc::RecordedGoal> mission_goals(const std::vector<mobile_manipulator_mpc::RecordedGoal> & plans);

// The working directory's git commit and whether the tree is dirty ({} outside a repository): what the executables put
// into SessionConfig::provenance.
nlohmann::json git_provenance();

// Medium diagnosis Task 4 (spec B2): from the first medium cycle at or after `at` (s), the settings in `set` differ
// from the run's; `cycles` > 0 ends the run after that many forked plans (end status "forked"). Keys:
// iteration_budget (int > 0), max_iter (int > 0, the per-seed SCP cap), waiting_iterations (int > 0, a waiting
// incumbent's share), medium_arm_margin (0 < m <= the planner's
// base margin), b5_max_infeasible_s (-1: off, or >= 0), b5_medium_speed_index (arc or time, Phase 5B Task 2),
// skid (F2's skid weight, finite >= 0, Phase 5B Task 2),
// full_every_cycle (1: a full multi-start before
// every cycle), seeds (comma-separated pose seeds). b5_arm_margin is refused (Task 4 review I1). An unknown key or a bad value: std::invalid_argument (the Session's
// constructor; seed names at reset). NaN `at`: no fork.
struct ForkConfig
{
  double at = std::numeric_limits<double>::quiet_NaN();
  std::map<std::string, std::string> set;
  int cycles = 0;
  bool active() const { return std::isfinite(at); }
};

// Perception plan Task 1 (docs/superpowers/specs/2026-11-28-perception-design.md): what the planners know beyond the
// known world. Given: every scenario obstacle and mover as ground truth (the behaviour before perception). Perceived:
// scenario obstacles flagged `known: false` and every mover are withheld from B5, F2 and the route planner; they reach
// them through the lidar only (the plant always has them all).
enum class PerceptionCondition { Given, Perceived };
// The map-error condition: the plant's copy of a known scenario box is moved by (dx, dy); the planners keep the
// scenario's position.
struct MapErrorOffset
{
  std::string box;
  double dx = 0.0, dy = 0.0;
};

struct SessionConfig
{
  std::string profile;  // the robot profile; empty: the plant's profile.yaml
  mobile_manipulator_plant::PlantMode mode = mobile_manipulator_plant::PlantMode::Ideal;
  bool medium = true;          // false: B5 alone
  std::string medium_config;   // empty: medium.yaml
  std::string b5_config;       // empty: the installed wholebody_mpc.yaml (E1: a variant, plant_campaign --b5-config)
  double start_nudge_rad = 0.0;  // added to the start yaw after the seed's perturbation (E1's twin runs; --start-nudge)
  // E2 Task 7: B5's tracking model, overriding the B5 config's: empty keeps the config's (and, since Task 11, a config
  // naming none gets the installed MuJoCo model with the turn-gain correction), "none" the identity, else a model file
  // (plant_campaign --tracking-model); its online correction: -1 the config's, 0 off, 1 on, 2 on for
  // the turn gain alone, the sideslip frozen (Task 10c) (plant_campaign --tracking-adaptation on|off|gain)
  std::string tracking_model;
  int tracking_adaptation = -1;
  bool diagnostics = false;  // E1 Task 9: B5's diagnostics on, State frames carry diag (plant_campaign --diagnostics)
  // E3 Task 1: B5's row trace once per 0.1 s, State frames carry rows, rows_x, rows_u (--row-trace); turns the
  // diagnostics on too (the trace's analysis reads diag_cmd and diag_track)
  bool row_trace = false;
  // Review-fixes mouth investigation: that trace at every stage of B5's horizon with all its controls, not only at
  // stages 1, 2, 5, 10 with the controls 0..9 (plant_campaign --row-trace-all); turns row_trace on
  bool row_trace_all_stages = false;
  bool lidar = false;
  PerceptionCondition perception = PerceptionCondition::Given;  // plant_campaign --perception given|perceived
  std::vector<MapErrorOffset> map_error;  // plant_campaign --map-error BOX:DX,DY (scenario boxes only)
  bool stop_check = false;  // perception plan Task 7: the whole-body stop check on every command (--stop-check)
  // Phase 5C: the worker policy. Unset: as the medium config's workers.policy says; true or false: that, whatever
  // the config says (plant_campaign --worker-policy, --no-worker-policy). Off: no worker is treated specially, every
  // frame as before.
  std::optional<bool> worker_policy;
  bool movers_yield = true;  // perception plan Task 9: false, movers walk on whatever the robot does (--movers-no-yield)
  // the stop check's clearance margin; below 0 the check's own (StopCheckConfig::margin_m, 0.01 m). For tests and
  // margin studies (perception plan Task 7)
  double stop_check_margin_m = -1.0;
  ForkConfig fork;  // medium diagnosis Task 4: plant_campaign --fork-at, --fork-set, --fork-cycles
  bool seed_detail = false;  // medium diagnosis Task 1: the richer Plans seed rows (plant_campaign --seed-detail)
  bool prediction = false;  // spec 4B-2: Prediction frames, B5's solved plan every fifth cycle (plant_campaign --prediction)
  int scan_decimation = 1;     // every n-th scan into the frames
  double timeout_s = 0.0;      // per goal; 0: the scenario's timeout_s (as Unity's runner), 120 s without one
  int iteration_budget = 30;   // run_case's: reproducible plans, latency fixed at the profile's cap
  bool perturb_start = true;
  std::string cell;  // the summary's cell (a corpus cell's name); empty: the scenario
  double stall_s = 0.0;  // end a goal as stalled after this long without progress (0: off; plant_campaign: 45)
  bool profile_timing = false;  // the summary's timing: the plant step's and the scans' wall times (gate P)
  bool queue_frames = false;   // keep the frames for take_frames (the demo stream); the run log gets them regardless
  std::string log_path;        // empty: no run log
  bool number_logs = false;    // spec 4C: each session takes the first free name (log_path, then stem-2...); demo server
  nlohmann::json provenance = nlohmann::json::object();  // into the Hello as given (the executables: git_commit, git_dirty)
  // Explicit opt-in: the lattice planner supplies routes and a persistent executor keeps the plant clock running.
  bool generated_routes = false;
  bool auto_goal = true;  // submit the scenario's destination at reset
  std::string routing_map, routing_primitives;
  // Spec 3 Task 5 (design 5.4): the plant each reset runs on; empty: the MuJoCo plant in process (MujocoPlant). The
  // framework's ROS node gives a plant driven through the bridge's topics.
  std::function<std::unique_ptr<SessionPlant>(const mobile_manipulator_plant::RobotProfile &, const std::string & site_mjcf,
                                              mobile_manipulator_plant::PlantMode)>
    plant_factory;
  mobile_manipulator_routing::SearchConfiguration routing_search;
  mobile_manipulator_routing::WorkBudget routing_budget;
};

// Phase 5C Task 1 (review I1): whether a robot-worker contact tick came "while the robot moved" or "into a stopped
// robot". A worker that does not yield shoves a braked robot along, so the measured speed at the tick cannot say. A
// tick is Stopped when its contact began with the robot measured at rest (the cycle before the first touch) and the
// command in effect at the tick is a stop; a contact that began while the robot moved is Moving to its end.
struct ContactSplit
{
  enum class Tick { None, Moving, Stopped };
  // contact: this worker touches the robot this cycle; at_rest_before: the robot was measured at rest at the previous
  // cycle; commanded_stop: the command in effect is a stop
  Tick step(bool contact, bool at_rest_before, bool commanded_stop)
  {
    if (!contact) {
      touching_ = false;
      return Tick::None;
    }
    if (!touching_) began_at_rest_ = at_rest_before;
    touching_ = true;
    return began_at_rest_ && commanded_stop ? Tick::Stopped : Tick::Moving;
  }

private:
  bool touching_ = false, began_at_rest_ = false;
};

// Perception Task 4 review M1: the index of the tracked route's pose nearest to `here` (xy), searched forward from
// `from` over `window_m` of route length (the next pose is always looked at). The index never moves back, and a later
// pass of a route that comes near itself (out and back through a door, a U-turn) is beyond the window, so the part of
// the route between the robot and that pass stays in the check.
std::size_t route_index_ahead(const std::vector<mobile_manipulator_routing::Pose2> & route, std::size_t from,
                              const mobile_manipulator_routing::Pose2 & here, double window_m);
// Perception Task 4 review I1: the cells of `grid` that `footprint`'s polygon touches at `pose` (closed contact, as the
// swept validation tests a pose), row-major indices in ascending order; none for a pose outside the map. `footprint`
// is a checker on a grid of the same geometry.
std::vector<std::size_t> footprint_cells(const mobile_manipulator_routing::GridSnapshot & grid,
                                         const mobile_manipulator_routing::FootprintChecker & footprint,
                                         const mobile_manipulator_routing::Pose2 & pose);
// Route-layer review I-A: the same for the polygon turning in place from `pose` to each heading of `turn` in order,
// each the short way: every end and the sweeps between, sampled and dilated as the swept validation samples a motion
// (a sample every `max_point_step_m` of the outermost point's travel at most). A turn of nothing gives the pose's own
// cells.
std::vector<std::size_t> footprint_cells(const mobile_manipulator_routing::GridSnapshot & grid,
                                         const mobile_manipulator_routing::FootprintChecker & footprint,
                                         const mobile_manipulator_routing::Pose2 & pose,
                                         const std::vector<double> & turn, double max_point_step_m);
// Route-layer review I-A: the heading the Smac port starts a search from for a robot at `yaw`, as the plan's first pose
// then carries it (in (-pi, pi]): the lattice's nearest heading by the port's own rule (SmacPlannerLattice::begin and
// LatticeMotionTable::getClosestAngularBin), not the robot's. The lattice's headings are not evenly spaced.
double lattice_start_heading(const mobile_manipulator_routing::smac::LatticeMetadata & lattice, double yaw);
// Route-layer-2 review I-1: the heading at which the Smac port tests a pose of that start heading for collision, in
// [0, 2 pi): the port's collision checker keeps the footprint at 72 headings of 5 degrees and takes the one whose
// index is the lattice heading's, truncated (NodeLattice::isNodeValid, GridCollisionChecker::inCollision). With
// diff_5cm.json that is 25 degrees for 26.57 and 60 for 63.43 (and their images in the other quarters); the other
// eight headings are tested as they are.
double lattice_test_heading(const mobile_manipulator_routing::smac::LatticeMetadata & lattice, double yaw);
// Route-layer review I-A, route-layer-2 review I-1: the cells a search that starts at `pose` tests there, which the
// robot itself stands on: those of `footprint`'s polygon turning in place from the robot's yaw over the lattice heading
// the search starts from (the validation's first pose, the adoption connector) to the heading Smac tests that at, once
// at the robot's place and once at `cell_centre`, the centre of the robot's cell, where Smac's collision checker puts
// the footprint (the caller takes it from the port's costmap). Row-major indices in ascending order.
std::vector<std::size_t> search_start_cells(const mobile_manipulator_routing::GridSnapshot & grid,
                                            const mobile_manipulator_routing::FootprintChecker & footprint,
                                            const mobile_manipulator_routing::smac::LatticeMetadata & lattice,
                                            const mobile_manipulator_routing::Pose2 & pose,
                                            const mobile_manipulator_routing::Point2 & cell_centre,
                                            double max_point_step_m);

// Route-layer-3 review I-1: how many of `route`'s leading poses are its start part for `cells` (ascending: the cells a
// search's start cleared): the poses before the first motion from one pose to the next whose sweep, as the swept
// validation samples it with `footprint`, touches none of the cells. Every pose of a route that never leaves the
// cells; none without cells.
std::size_t route_start_part(const mobile_manipulator_routing::GridSnapshot & grid,
                             const mobile_manipulator_routing::FootprintChecker & footprint,
                             const std::vector<mobile_manipulator_routing::Pose2> & route,
                             const std::vector<std::size_t> & cells, double max_point_step_m);

// Route-layer-4 review I-1: the cells a search's route keeps cleared on its start part: the cells of the search's band
// (`band`, ascending, row-major on a grid `width` cells wide) that the layer had Occupied when it started (`occupied`,
// ascending, of the band), and the band's cells within `ring` cells of them (8-connected). A cell of the band confirmed
// later is not kept (the route is checked against it), except within the ring: an obstacle whose voxels grow by one
// (`ring` = the voxel over the map's resolution, rounded up) is the obstacle the search cleared, and beside the body
// the route would be re-planned onto the same cells and fail (route-layer-5 review m1: a growth of more than one voxel
// between the search and a layer costs that re-plan). Ascending.
std::vector<std::size_t> kept_search_cells(const std::vector<std::size_t> & band, const std::vector<std::size_t> & occupied,
                                           int width, int ring);
// The ring kept_search_cells keeps: the cells one voxel of `voxel_m` can cover on a map of `resolution`, rounded up
// (route-layer-5 review m1; 1 for the 5 cm voxels on the 5 cm route map)
int voxel_ring_cells(double voxel_m, double resolution);

// Perception plan Task 7 (Amendment 1): whether `obstacle` is a static box of `world` (a known or a perceived one) whose
// height reaches into the route band (0.02 to 0.60 m, where the route planner's map has it): a re-plan can route
// around it. A mover, a track, an overhead box, the floor and the robot itself are not.
bool blocks_the_route_band(const mobile_manipulator_mpc::World & world, const std::string & obstacle);

// Perception plan Task 7: the stop check's record over a run. A cycle is flagged when its command is refused or the
// check finds an incident on it (an intrusion at the present state, or no stopping room; also on a command it allows
// and on a cycle the goal manager holds: the Task 7 review's I1, I2). An episode is a run of flagged cycles, ended by
// kGapS without one, whether or not a check ran in between (review M1).
struct StopCheckRecord
{
  static constexpr double kGapS = 0.5;     // B5 retries: refused and allowed cycles alternate at a door
  static constexpr double kReplanS = 1.0;  // Amendment 1: a refused cycle this long into its episode may re-plan
  long checks = 0, holds = 0, episodes = 0, replans = 0, errors = 0;  // holds: the refused commands
  long incident_cycles = 0;    // the checked cycles with an incident (refused, allowed or held)
  long incident_episodes = 0;  // the episodes with at least one incident
  // perception Task 8 (D4): the checks that compared a command with the hold against movers, and those it let pass
  long mover_comparisons = 0, mover_passes = 0;
  bool in_episode = false, incident_in_episode = false, replan_done = false, replan_pending = false;
  double episode_start = 0.0, last_flagged = 0.0;
  std::vector<double> ms;  // wall time per check (the summary only)
  // One check's verdict at `t`; `refused`: its command was held for it. True when the cycle starts an episode or makes
  // one an incident: the caller records an event.
  bool note(double t, const mobile_manipulator_mpc::StopCheckResult & r, bool refused);
  // Amendment 1, for a refused cycle at `t` with generated routes: true (and replan_pending) once an episode, when it has
  // lasted kReplanS and its obstacle is a static box reaching into the route band (`blocks`).
  bool replan(double t, bool blocks);
};

// Route-layer review I-B, route-layer-2 review m1 and m2, route-layer-3 review m2: how often and how long a goal whose
// adoption connector is blocked is planned again. A search from the same pose on the same map gives the same plan and
// the same blocked connector, so a robot at rest is not re-planned without bound (a re-plan every tick until the
// deadline), and one that keeps moving a little is not either.
class BlockedConnectors
{
public:
  // From one place (the poses within kPlaceM and kPlaceRad of the first blocked one there): one re-plan would do for a
  // robot at rest on an unchanged map; three leave room for the held plant settling within the place's bounds (below
  // them a start pose gives the same cells but for rounding).
  static constexpr int kPerPlace = 3;
  static constexpr double kPlaceM = 1e-3, kPlaceRad = 1e-3;
  // Of one goal, wherever the robot was: the simulated time since its first blocked check after its last adopted
  // route. A robot that brakes while it is re-planned moves on between its blocked checks (the connector's turn back
  // towards the search's start is blocked wherever something stands within the base's circumscribed radius: in a
  // doorway), and a blocked check can come every tick (a search and its adoption check can end in the tick they
  // start in), so a count of checks bounds no brake. The bound is the longest brake and the re-plans from rest after
  // it that the count per place allows: 0.46 m/s, the fastest the base was measured (perception Task 6b: the arm's
  // swing pushes the wheeled base past its command), over the envelope's worst_case_linear_decel_mps2 of 0.25
  // (nav_operating_envelope.yaml) is 1.84 s; then kPerPlace searches of up to 2.2 s each (route-layer-4 review m1: the
  // longest planning hold in simulated time of checkpoint 1's 240 perceived searches, a door goal's first search,
  // without the passage approach; p99 2.2 s); about 1.5 s for the plant to settle: 9.94 s, and 2 s spare. A robot at
  // rest sooner ends on the count per place. It applies in every condition (none of checkpoint 1's 220 given lattice
  // runs had a blocked connector). With the passage approach (a variant, off by default) a door search takes more
  // legs, and three from rest can take longer: such a goal then fails on this bound instead of on the count, the same
  // failure with the other reason (route-layer-5 review m7).
  static constexpr double kBrakeS = 0.46 / 0.25, kLongestSearchS = 2.2;
  static constexpr double kPerGoalS = 12.0;
  static_assert(kPerGoalS >= kBrakeS + kPerPlace * kLongestSearchS + 1.5, "the bound must cover a brake and the re-plans");
  // The adoption check of `goal` from `pose` at the simulated `time` found the connector blocked. True: the goal is
  // planned again (counted); false: a bound is reached and the goal fails with reason().
  bool replan(std::uint64_t goal, const mobile_manipulator_routing::Pose2 & pose, double time);
  std::string reason() const;  // after replan() returned false
  void clear();                // a route was adopted; a new run
private:
  bool counting_ = false;
  std::uint64_t goal_ = 0;
  mobile_manipulator_routing::Pose2 place_;  // the robot's at the first blocked check of the place
  int here_ = 0;                             // re-plans from the place
  double since_ = 0.0;                       // the time of the goal's first blocked check
};

// E2 Task 9 (T7): one B5 cycle's timing sample for the summary: (QP solve, cycle) seconds. The cycle is
// CycleTiming::total_s, which already leaves the diagnostics out (Task 9 review I3).
std::pair<double, double> b5_timing_sample(const mobile_manipulator_mpc::CycleTiming & tm);

class Session
{
public:
  explicit Session(SessionConfig config);
  ~Session();
  // The V2 site's scenarios (scenarios_site_v2.yaml).
  static std::vector<std::string> list_scenarios();
  // A new run: the scenario's boxes and movers; with a bag, its recorded goals in order from the recording's first goal
  // state; without, the scenario's start and goal on a straight route. `start` overrides the base pose. A new run log.
  void reset(const std::string & scenario, const std::string & bag, std::optional<mobile_manipulator_plant::Pose2> start,
             uint64_t seed);
  // Replaces the goals: a straight route from the robot (click goals), or the given route.
  void set_goal(const mobile_manipulator_navigation::Pose2 & goal);
  void set_route(const mobile_manipulator_mpc::Route & route, const mobile_manipulator_navigation::Pose2 & goal);
  // Replaces the goals with a mission: each route and goal in order, the plant's state carried over.
  void set_mission(const std::vector<std::pair<mobile_manipulator_mpc::Route, mobile_manipulator_navigation::Pose2>> & goals);
  // One B5 cycle; false when no goal is active (all reached, failed, timed out, or none set).
  bool step_cycle();
  bool active() const;
  // Perception plan Task 6b (the run-evidence review's I-1): the stop check's bounds as this run's B5 has them: its
  // configuration after the plant's tracking-model substitution (the map an executed velocity is taken back through),
  // the bench's limits, B5's 0.02 s period and the plant profile's larger command delay (mmm::stop_check_config).
  // Task 7 builds the session's check from these. An ideal-plant session gets the profile's delay too, though the
  // ideal plant has no delay queues (conservative; the stop-check-2 review's M-8). std::logic_error before reset().
  mobile_manipulator_mpc::StopCheckConfig stop_check_config() const;
  // Spec 4C: writes the run log's frames so far to disk (the demo server, at a pause, a stop, a disconnect and every
  // few seconds); nothing without a log
  void flush_log();
  // Perception plan Task 6b (the plant review's F5): closes the run log and throws when the disk refused it (a run's
  // last frames reach the file only here); the log takes no frame after it. Without a log, nothing.
  void close_log();
  // Perception plan Task 6b (the run-evidence review's M-6): reset() closes the previous run's log; when the disk refused
  // it (that run's file is short), the error, else nothing. Taking it clears it. reset() itself does not throw for it:
  // a throwing reset() changes nothing, and this one has started the next run.
  std::optional<std::string> take_previous_log_error();
  // Generated mode: one simulation tick, including while idle, planning, or after a terminal goal.
  bool advance();
  GoalAcknowledgement submit_goal(GoalSubmission goal);
  GoalAcknowledgement schedule_goal(GoalSubmission goal, double simulation_time);
  GoalAcknowledgement request_replan();
  GoalAcknowledgement cancel_goal();  // spec 4A: a client cancel (reason "client"); the robot then holds
  const GoalManager & goal_manager() const;
  const SessionConfig & config() const { return config_; }
  // The latest session Hello, Goal and Route frames (each empty until written; a reset clears the records), for a
  // stream client that connects mid-run: its session header, the latest goal transition and the adopted route.
  std::vector<std::string> resync_frames() const;
  // Spec 2 Task 10: the lidar observations drained since the last call (every scan, no labels, before any frame
  // decimation) and their counts since reset; the consumer is the perception phase's filter and observed layer.
  std::vector<mobile_manipulator_routing::LidarObservation> take_observations() { return observations_.take(); }
  const ObservationCounts & observation_counts() const { return observations_.counts(); }
  double time() const;  // the plant's clock
  void move_body(const std::string & name, const Eigen::Vector3d & center, double yaw);
  std::vector<std::string> take_frames();
  std::vector<nlohmann::json> take_events();
  nlohmann::json summary() const;
  // Phase 6 Task 3 (design 5.7): with profile_timing the raw wall-time samples of this run, in seconds, for the file
  // beside the summary (timing.json; never the run log): B5 per cycle (linearize_s, collision_s, setup_s, solve_s,
  // total_s as the controller reports them; cycle_s: total_s and the stop check of the same tick), the stop
  // check per call, F2's solves, F2's rounds, perception per scan, the route search per tick, the plant's step, the
  // simulated scan, the process's CPU time and peak memory (getrusage), the simulated time, F2's period and assumed
  // delay (null without the medium layer). Empty without profile_timing.
  nlohmann::json timing_record() const;
  const mobile_manipulator_mpc::State & start_state() const { return start_; }
  // The session's MuJoCo plant (std::logic_error when it runs on another plant, as the ROS node's does).
  MujocoPlant & plant();
  // Perception plan Task 1: the world B5 and F2 plan against now (null before the first goal's executor exists) and
  // the route planner's grid (null without generated routes).
  const mobile_manipulator_mpc::World * world() const;
  std::shared_ptr<const mobile_manipulator_routing::GridSnapshot> routing_grid() const;
  // Perception plan Task 4: the perceived condition's pipeline and its feed to the planners' world (null when given).
  const mobile_manipulator_perception::Perception * perception() const { return perception_.get(); }
  const PerceptionFeed * perception_feed() const { return feed_.get(); }
  // Perception checkpoint 2: the stop check (null without it); its map is B5's of the last checked cycle
  const mobile_manipulator_mpc::StopCheck * stop_check() const { return stop_check_.get(); }

  // Phase 5C Task 5: the standing workers that block the route now (each: the worker's box grown by the clearance).
  const std::vector<RouteBlock> & worker_blocks() const { return worker_blocks_; }
private:
  // The parsed fork settings (ForkConfig::set) and the fork's record
  struct ForkSettings
  {
    std::optional<int> iteration_budget, max_iter, waiting_iterations;
    std::optional<double> medium_arm_margin, b5_max_infeasible_s, skid;
    std::optional<mobile_manipulator_mpc::MediumSpeedIndex> b5_medium_speed_index;  // Phase 5B Task 2
    // review-fixes mouth investigation: F2's planning extra on every collision row, B5's plan judgement and heading weight
    std::optional<double> medium_plan_extra, b5_heading_weight;
    std::optional<mobile_manipulator_mpc::MediumFeasibility> b5_medium_feasibility;
    bool full_every_cycle = false;
    std::optional<std::vector<std::string>> seeds;
  };
  static ForkSettings parse_fork(const ForkConfig & fork);
  ForkSettings fork_;
  std::optional<double> fork_applied_t_;
  int fork_plans_ = 0, fork_deadline_cuts_ = 0;
  std::vector<double> fork_wall_s_;
  bool fork_done_ = false;
  void before_medium_plan(double t, mobile_manipulator_medium::ClosedLoopStepper & stepper);
  void after_medium_plan(double t, const mobile_manipulator_medium::PlanOutput & out);
  struct Goal
  {
    mobile_manipulator_mpc::Route route;
    mobile_manipulator_navigation::Pose2 goal;
  };
  void start_next_goal();
  void finish_goal(bool stalled = false);
  mobile_manipulator_medium::ClosedLoopOptions loop_options();
  bool execute_cycle(bool holding);
  void synchronize_goals();
  void publish_goal_events();
  void advance_search();
  mobile_manipulator_routing::Pose2 routing_pose() const;
  // the routing inputs' fingerprint plus the search settings that change a run (budget, validation, connector)
  nlohmann::json routing_fingerprint() const;
  void archive_goal(const GoalRecord & goal, GoalEventKind kind, const std::string & reason);
  void emit(mobile_manipulator_plant::FrameType type, const nlohmann::json & header,
            const std::vector<std::vector<float>> & blocks = {});
  void event(const std::string & name, nlohmann::json details = {});
  nlohmann::json mover_xy() const;
  static nlohmann::json reserved_bodies();  // the Hello's: name and size of each reserved body
  nlohmann::json body_poses() const;       // the State's: [name, x, y, yaw] of each placed reserved body
  nlohmann::json record(const mobile_manipulator_medium::ClosedLoopResult & r, const mobile_manipulator_navigation::Pose2 & goal,
                        double wall_s, bool timed_out) const;

  SessionConfig config_;
  // Perception plan Task 1: the planners' world of the run's condition (given: every scenario box; perceived: the
  // known ones), from which each goal's executor starts
  mobile_manipulator_mpc::World planner_world_;
  // Perception plan Task 4 (perceived condition only): each drained scan goes through `perception_`; its update is
  // pushed to `feed_`, which the plant adapter applies to the planners' world every cycle
  std::unique_ptr<mobile_manipulator_perception::Perception> perception_;
  std::unique_ptr<PerceptionFeed> feed_;
  std::optional<nlohmann::json> perception_note_;  // the last scan's counts, into the next State frame
  // Task 5: the validation side (ground truth and labels; it judges the perception and feeds nothing back)
  std::unique_ptr<PerceptionAudit> audit_;
  std::uint64_t audit_applied_ = 0;
  std::vector<double> perception_ms_;             // update() wall time per scan: the summary only, never a frame
  // review I4: wall time of each route layer (the map, the tracked route's check) and of each rebuild of the Smac
  // planner (at a search's start): the summary only, never a frame
  std::vector<double> route_layer_ms_, route_planner_ms_;
  long perception_boxes_max_ = 0, perception_unexplained_ = 0, route_layers_ = 0, routes_invalidated_ = 0;
  std::set<std::string> perception_tracks_;  // perception plan Task 8: the tracks the tracker confirmed this run
  long perception_releases_ = 0;             // checkpoint 3: the spots workers that walked off handed back
  // route-layer-5 review m4, route-layer-5b reviews n1 and n2: over the run's searches that ended and were read (a
  // search that went stale, was canceled or was restarted by a layer before its result was read is left out), their
  // re-plans around refused segments and the marks of their refusals left out so that the start keeps a valid first
  // motion
  long route_refusal_retries_ = 0, route_start_marks_spared_ = 0;
  // the route map follows the perception's route layer; the tracked route is re-planned when the new map blocks it
  void apply_route_layer(std::vector<mobile_manipulator_routing::Cell> cells);
  // Review I1 (Nav2's footprint_clearing_enabled): the route map is the perception's layer without the cells the robot
  // itself stands on, so a search never starts inside an obstacle confirmed late. `route_layer_` is the layer as it
  // arrived (empty: none yet, the given condition always), `route_cleared_` its Occupied cells the current map leaves
  // Free, `clearing_footprint_` the polygon the planner tests at the start (see reset). Route-layer review I-A and
  // route-layer-2 reviews I-1, I-2: for a search's start the robot also stands on the cells its footprint sweeps in
  // the turn to the headings the search starts from and is tested at (search_start_band); a layer clears the robot's
  // own footprint only. Route-layer-3 review I-1: except that the cells the last search keeps (`search_kept_`: those of
  // its band the layer had Occupied when it started and a ring of the band around them, kept_search_cells; empty
  // before the first layer) stay cleared for the route that search gave while the robot is on the route's start
  // part: `tracked_route_`'s poses before `tracked_start_part_` (route_start_part; 0: none). That is keyed on the
  // route, never on where the robot is: a new search (a new goal, a re-plan), an invalidated route and a new run end
  // it, and a goal that is not tracking (failed, reached, planned) has no such part. When the robot passes the part's
  // end the map is built again without them (end_route_start_part), also when no layer comes.
  std::vector<mobile_manipulator_routing::Cell> route_layer_;
  std::vector<std::size_t> route_cleared_;
  std::unique_ptr<mobile_manipulator_routing::FootprintChecker> clearing_footprint_;
  std::vector<std::size_t> search_start_band() const;
  std::vector<std::size_t> observed(const std::vector<std::size_t> & cells) const;
  std::vector<std::size_t> route_map_clearing() const;  // the cells a route map built now leaves out (before observed)
  std::vector<std::size_t> search_kept_;
  std::size_t tracked_start_part_ = 0;
  void end_route_start_part();
  bool tracked_route_blocked() const;  // the tracked route, from the robot's place on it, against the current map
  void invalidate_tracked_route(std::uint64_t revision);
  void rebuild_route_map(std::vector<std::size_t> cleared);  // a new grid revision and its checker
  // before a search starts: the map cleared for where the robot is now, and (review I4) the Smac planner on that map
  void prepare_route_planner();
  std::optional<mobile_manipulator_routing::SearchConfiguration> routing_configuration_;  // the run's, to rebuild the planner
  std::vector<mobile_manipulator_routing::Pose2> tracked_route_;  // the adopted route's poses
  std::size_t tracked_index_ = 0;  // review M1: the pose of it the robot has reached (route_index_ahead, each tick)
  std::string profile_path_, site_mjcf_, scenario_, bag_;
  uint64_t seed_ = 0;
  double timeout_s_ = 120.0;  // resolved at reset
  ClosedLoopCase case_;
  double command_delay_s_ = 0.0;  // the plant profile's larger command delay (stop_check_config)
  // Perception plan Task 7: with SessionConfig::stop_check, every command B5 proposes goes through the stop check
  // (ClosedLoopOptions::command_guard; a refusal holds), and every cycle the goal manager holds is checked for the record
  // (ClosedLoopOptions::hold_observer; review I2). With generated routes, a refused cycle in an episode that has lasted
  // StopCheckRecord::kReplanS, held by a static box reaching into the route band (not a mover or a track, not overhead:
  // a re-plan cannot route around those), requests one re-plan, after the cycle.
  std::unique_ptr<mobile_manipulator_mpc::StopCheck> stop_check_;
  StopCheckRecord stop_record_;
  bool stop_check_guard(double t, const mobile_manipulator_mpc::State & x, const mobile_manipulator_mpc::CycleOutput & out);
  void stop_check_hold(double t, const mobile_manipulator_mpc::State & x);
  // a verdict into stop_record_ and its event; `wall0`: when the check began
  void note_stop_check(double t, const mobile_manipulator_mpc::StopCheckResult & r, bool refused, double wall0);
  std::unique_ptr<SessionPlant> plant_;  // spec 3 Task 5: MujocoPlant unless config_.plant_factory gives another
  std::unique_ptr<mobile_manipulator_mpc::Controller> b5_;
  std::unique_ptr<mobile_manipulator_medium::MediumPlanner> medium_;
  std::unique_ptr<mobile_manipulator_medium::ClosedLoopStepper> stepper_;
  mobile_manipulator_mpc::PostureTargets posture_;
  std::vector<Goal> goals_;
  size_t goal_index_ = 0;
  mobile_manipulator_mpc::State start_ = mobile_manipulator_mpc::State::Zero();
  Eigen::Vector3d perturbation_ = Eigen::Vector3d::Zero();
  std::string tracking_model_sha256_;  // of the tracking model file B5 predicted with ("": the identity)
  std::string b5_config_sha256_;  // of the B5 config file the run loaded
  std::string medium_config_sha256_;  // of an explicit medium config at reset ("" for the installed one)
  std::unique_ptr<mobile_manipulator_plant::RunLogWriter> log_;
  std::optional<std::string> previous_log_error_;  // take_previous_log_error()
  std::vector<std::string> frames_;
  std::vector<nlohmann::json> events_;
  std::vector<nlohmann::json> records_;
  double goal_wall_start_ = 0.0, wall_s_ = 0.0;
  double execution_wall_s_ = 0.0, search_wall_s_ = 0.0;  // wall_s_ = their sum; goals use execution_wall_s_
  long scans_ = 0;
  long prediction_cycles_ = 0;  // spec 4B-2: a Prediction frame every fifth B5 cycle
  ObservationQueue observations_;  // Spec 2 Task 10: every drained scan, for the observation consumers
  mobile_manipulator_mpc::State progress_ref_ = mobile_manipulator_mpc::State::Zero();  // stall detector
  double progress_t_ = 0.0;
  std::vector<double> step_wall_s_, scan_cast_s_;  // profile_timing: per cycle, per scan
  // review plan item 2, profile_timing with parallel_seeds above 1: per F2 cycle, each round's wall time (s)
  std::vector<std::vector<double>> medium_round_wall_s_;
  std::vector<double> b5_solve_s_, b5_cycle_s_;  // E2 Task 9 (T7): B5 per cycle, with profile_timing
  // Phase 6 Task 3: the controller's other parts per cycle, and the cycle with its tick's stop check (a hold's or a
  // back-off's tick has a stop check and no B5 cycle: those are in the stop check's samples only)
  std::vector<double> b5_linearize_s_, b5_collision_s_, b5_setup_s_, b5_with_stop_s_;
  double stop_s_since_b5_ = 0.0;  // the stop checks' wall time in the tick that runs now
  std::vector<double> search_tick_s_;  // spec 2 Task 14: wall time of each tick with a pending search
  double routing_setup_s_ = 0.0;      // spec 2 Task 14: routing inputs and the planner (costmap) at reset
  int last_contacts_ = 0;
  // Phase 5C Task 1: per scenario mover, over every 50 Hz cycle, for the summary's worker_stats (summary only)
  struct WorkerStat
  {
    std::string name;
    double min_robot_m = std::numeric_limits<double>::infinity(), min_panel_m = std::numeric_limits<double>::infinity();
    std::vector<double> near_robot_m;  // the robot's distance on the ticks with the mover within 3 m
    long contact_ticks_moving = 0, contact_ticks_stopped = 0;
    double stopped_near_s = 0.0;  // the robot stopped with the mover within 1.5 m
    ContactSplit split;
  };
  // Phase 5C Task 4: the worker policy (null: off) and what the summary says of it
  std::unique_ptr<WorkerPolicy> worker_policy_;
  long worker_hold_cycles_ = 0;       // cycles held inside a walking worker's strip
  long worker_plan_cycles_ = 0;       // cycles the policy ran
  long worker_still_cycles_ = 0;      // ... of them, with a worker standing
  // Phase 5C Task 5 (design D2): the standing workers in the way, as blocks of the route map (the worker layer). The
  // route map's observed layer is the perception's (or, without one, the map's own) with the blocks' cells Occupied
  // (composed_route_layer), applied through apply_route_layer: a tracked route it blocks is re-planned, a search
  // starts on the new map, the robot's own cells are cleared, as for a perceived obstacle.
  std::vector<RouteBlock> worker_blocks_;
  std::vector<mobile_manipulator_routing::Cell> base_observed_, perception_layer_;  // the map's own; the feed's latest
  bool worker_layer_dirty_ = false;     // the blocks changed: the layer is composed and applied again this tick
  bool worker_blocked_pending_ = false; // "blocked" is to be reported after this cycle (blocked_report_ said so)
  bool worker_policy_event_ = false;    // the policy's own "blocked" this cycle
  bool worker_replan_pending_ = false;  // the blocks a long way round was taken for have lifted: plan again (G2)
  BlockedReport blocked_report_{10.0, 2.0};  // one report per wait (the config's wait_s and still_s at reset)
  double blocked_remainder_m_ = std::numeric_limits<double>::infinity();  // left of the route a block invalidated
  // a search that found nothing with a block in the map: not started again before this time on the same map revision
  double worker_search_retry_at_ = -std::numeric_limits<double>::infinity();
  std::uint64_t worker_search_failed_revision_ = 0;
  bool search_counted_ = false;         // this search's statistics are in the counters (once per search)
  bool applying_worker_layer_ = false;  // apply_route_layer runs because the blocks changed
  long worker_block_count_ = 0, worker_replans_ = 0, worker_passes_beside_ = 0, worker_detours_ = 0,
       worker_blocked_events_ = 0, worker_no_route_ = 0, worker_resumes_ = 0;
  long worker_backoffs_ = 0;       // the back-off amendment: back-offs that moved the robot
  double worker_backoff_m_ = 0.0;  // and how far in all
  double worker_backoff_swing_rad_ = 0.0;  // B10: and how far the arm's first joint was turned for them in all
  // The back-off amendment (docs/superpowers/specs/2026-12-09-phase5c-back-off-amendment.md): after the wait a robot
  // without the room to turn beside a worker's block backs straight off until it has it (the route search can start).
  struct Backoff
  {
    Eigen::Vector2d from;  // where it began
  };
  std::optional<Backoff> backoff_;                  // in progress: the stepper backs off in place of its hold or step
  std::optional<Eigen::Vector2d> last_backoff_at_;  // where the last one ended: again only once the robot is 1 m on
  bool backoff_report_owed_ = false;    // a back-off took a "blocked" report's place: sent if the next search finds no route
  bool backoff_replan_pending_ = false; // a tracked route is planned again from where the back-off ended
  // The room the robot has to turn on the spot beside the nearest worker block (turn_room; +infinity: no block).
  double worker_turn_room() const;
  bool start_backoff();  // B1: true when a back-off began (in place of the "blocked" report that was due)
  void end_backoff(const std::string & why);
  double first_block_s_ = std::numeric_limits<double>::quiet_NaN(), first_blocked_s_ = first_block_s_,
         first_detour_s_ = first_block_s_;
  std::vector<mobile_manipulator_routing::Cell> composed_route_layer() const;
  // A search ended without a route while a worker's block is in the map: the goal is not failed (true); else false.
  bool worker_keeps_goal(const std::string & why);
  void plan_for_workers(double t, mobile_manipulator_medium::ClosedLoopStepper & stepper);
  std::vector<WorkerStat> worker_stats_;
  double worker_stats_t_ = std::numeric_limits<double>::quiet_NaN();  // the last tick accumulated
  bool worker_stats_at_rest_ = true;  // the robot measured at rest at the last tick accumulated
  void accumulate_worker_stats();
  std::string last_fallback_;
  std::unique_ptr<RoutingInputs> routing_inputs_;
  std::unique_ptr<mobile_manipulator_routing::FootprintChecker> routing_checker_;
  std::unique_ptr<GoalManager> goal_manager_;
  // the run's Smac Lattice port, serving its searches in order (spec 2 Amendment 1, A1.2 item 4)
  std::shared_ptr<mobile_manipulator_routing::RoutePlanner> routing_planner_;
  std::unique_ptr<mobile_manipulator_routing::Search> search_;
  std::optional<mobile_manipulator_routing::MotionCheck> adoption_check_;
  mobile_manipulator_routing::Pose2 adoption_start_;
  std::vector<mobile_manipulator_routing::Pose2> adoption_poses_;
  bool adoption_direct_ = false;  // the connector checked as one segment (advance_search)
  BlockedConnectors adoption_blocked_;  // the cap on the re-plans of a blocked adoption connector (advance_search)
  // A route whose first direction of travel is more than kTurnFirstRad from the base's heading runs as two legs: a
  // stationary turn onto that direction, then this drive leg (the Nav2 baselines' rotate-to-heading, 0.785 rad).
  struct DriveLeg
  {
    uint64_t goal_id = 0, route_id = 0;
    mobile_manipulator_mpc::Route route;
    mobile_manipulator_navigation::Pose2 goal;
    double deadline = 0.0;
  };
  std::optional<DriveLeg> drive_leg_;
  std::optional<RouteRecord> pending_route_;  // schema 3: written with the next RouteAccepted event
  std::string last_hello_frame_, last_goal_frame_, last_route_frame_;  // resync_frames()
  std::uint64_t executing_goal_id_ = 0, legacy_client_request_ = 0;
};
}  // namespace mobile_manipulator_campaign
