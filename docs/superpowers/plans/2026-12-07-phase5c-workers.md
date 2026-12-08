# Phase 5C: Workers in the Robot's Way, Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or
> superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The robot handles a worker in its way by the design's rules (pass at 0.4 m, wait, another route, "blocked";
people first at crossings; stop and turn-back outcomes; the panel kept away from workers), in both conditions, measured
against perception's kept runs.

**Architecture:** A worker view built from `World` (scenario movers and tracks, plus perception's standing worker-sized
detections) feeds a session-level `WorkerPolicy` (stillness, the ladder's timers, route blocks, "blocked"). The policy's
route blocks enter the route map as a worker layer; its still/walking split feeds F2 through the stepper as reserved
boxes (zero-velocity movers in a planning copy of `World`), slow zones and, last, a panel-distance cost. B5, the stop
check and every cell without workers stay as on main; everything sits behind `workers.policy` (off = today).

**Tech Stack:** C++17, Eigen, FCL (through `mobile_manipulator_mpc::CollisionModel`), gtest (colcon, ctest) in the dev
container; Python 3 + pytest for tools; the MuJoCo plant's `plant_campaign`; logs read with `tools/plant/plant_stream`.

**Spec:** [docs/superpowers/specs/2026-12-07-phase5c-workers-design.md](../specs/2026-12-07-phase5c-workers-design.md)
(approved by the user 2026-12-07; G1-G8, D1-D6 below refer to it).

## Global Constraints

- Branch `phase5c` (main checkout, off main ee65ed95); never commit on main; one commit per task or fix; push and merge
  only on the user's word.
- **The switch.** `workers.policy` in `mobile_manipulator_medium/config/medium.yaml` (default `false`) and
  `plant_campaign --worker-policy`. Off: every frame after the Hello byte-identical to main:
  `tools/plant/check_reference_logs.py --reference docs/experiments/phase5b/reference_logs.json --repeat 3` EQUAL x3
  at every task that touches mpc, medium, perception, plant or campaign.
- **Cells without workers** with the switch on: frame-equal to the switch off (anti-goal 2). The one allowed change:
  a perceived cell whose unknown obstacle the tracker finds worker-sized and standing (G7), named in the results.
- Values the spec fixes (my calls in the spec marked there), in `workers:` of `medium.yaml`:
  `clearance_m: 0.4` (person clearance); `still_s: 2.0`; `wait_s: 10.0` (another route, and "blocked" without one);
  `detour_ratio: 0.25`, `detour_m: 5.0` (a route longer than the blocked remainder by more than either is "another
  way"); `reserve_ahead_s: 3.0`; `reserve_back_s: 1.0`. (`panel_range_m: 1.0` went with Task 6, cut.)
- Values this plan fixes (the spec leaves them to the builder; tune only with ensembles, record any change):
  still = speed below `still_speed_mps: 0.15` for `still_s`; walking again = above `walk_speed_mps: 0.3` for
  `walk_s: 0.5` or `walk_m: 0.3` from the still spot; "in the way" = the worker's box grown by `clearance_m` meets the
  route ahead's band of half-width `band_half_m: 0.385` (vertical carry) within `reach_m: 6.0` along it; slow pass =
  the speed share at most `slow_pass_scale: 0.5` where the route band comes within `slow_pass_m: 1.0` of a still
  worker's box; a contact counts as "into a stopped robot" below 0.02 m/s base speed and 0.05 rad/s yaw rate; a
  worker held over 20 s is a deadlock in the tables.
- F2's reserved boxes are grown horizontally by `clearance_m` minus F2's arm margin (0.35 m), so the arm and panel plan
  at 0.4 m from a worker and the base at 0.47 m. B5's 0.05 / 0.12 m margins, `kMoverPredictS` and the stop check are
  unchanged.
- The base stays forward-only. No viewer UI work; Unity parity for `dwell_s` is not required (documented).
- Ensembles: realistic plant, seeds 1-20, both conditions (`given`, `perceived`), `--stop-check`, 5B's shipped
  defaults, the 2.5 Hz profile; Fisher's exact one-sided (p < 0.05 flags a regression), as perception. Never single
  runs; rerun only the cells a change can affect.
- C++ for package code, Python for tools; no host-absolute paths, credentials or `build/ install/ log/` committed.
- Builds in `mm-motion-planning-ma-robot-sim-1` from `ros2_ws`: `MAKEFLAGS=-j3 colcon build --executor sequential
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo`; check the exit status (a failed build leaves stale binaries); touch
  host-edited files inside the container first (mtime trap); delete the campaign executables after an mpc/medium-only
  change. Helpers in the session scratchpad: `cbuild PKG...`, `ctest_pkg PKG REGEX`, `cpytest FILE`.
- Suites by the diff per task; all suites at each checkpoint and at the end (counts recorded at Task 1).
- Host: ensembles under `caffeinate -i`, one at a time, never with Unity Play; a new output directory per changed
  setting under `experiment_runs/phase5c/`.
- After each task: commit; one Opus review (prompt, review and response kept outside the repository's tracked files);
  ledger `.superpowers/sdd/2026-12-07-phase5c-workers/progress.md`. Stop for the user at checkpoints and for
  rulings. The whole-branch review (Task 7) goes before the closing ensembles (Task 8).
- **Reviews before long runs** (user, 2026-12-08, after checkpoint 1 ran three times): within a task the order is
  code and tests, smokes of a few seeds, commit, the task's review and its fixes, and only then the task's ensembles,
  once. The steps of Tasks 5 and 6 below are read in that order (their "Commit; review" step comes before their
  ensembles step).
- Records: `docs/experiments/phase5c/results.md` (a problem/cause/resolution table per task), a roadmap decision-log
  entry per checkpoint and comparability rows, ADR 0023 at the end.

## Review Focus

1. **A demo user's dragged box** (`World::update_box`, the plant viewer) is not a worker: no 0.4 m, no ladder.
   Test: Task 2 `Workers.DemoBoxesAreNotWorkers`.
2. **Two workers at once** (two standing side by side, or one standing while one crosses): one block each, the ladder
   per goal, the way clear only when every block has lifted. Test: Task 3 `WorkerPolicy.TwoWorkersBlockUntilBothLeave`.
3. **A worker standing on or next to the goal**: the robot holds short and reports "blocked"; the goal is not failed
   and no other goal pose is invented. Test: Task 5 `Session.WorkerOnTheGoalHoldsAndReportsBlocked`.
4. **A new goal, a cancel or a reset while blocked**: blocks, timers and the worker layer clear (reset) or restart (new
   goal); no block outlives the goal it was made for. Test: Task 5 `Session.WorkerBlocksClearOnResetAndNewGoal`.
5. **A track whose speed flickers around the threshold** (perceived jitter, coasting): no block that lifts and returns
   every scan (a re-plan storm). Test: Task 3 `WorkerPolicy.JitterDoesNotFlickerTheBlock`.

## File structure

| File | Responsibility |
|---|---|
| `mobile_manipulator_plant/{include,src}/{types,movers,plant}.*` | `MoverSpec::dwell_s`; per-mover clearances for the summary |
| `mobile_manipulator_navigation/src/scenario_spec.cpp` | accepts `dwell_s` |
| `mobile_manipulator_navigation/config/scenarios_site_v2.yaml` | the walk-in and the two hallway cells |
| `mobile_manipulator_mpc/{include,src}/world.*` | `MoverState` (kind, velocity), standing workers, `with_extra_movers` |
| `mobile_manipulator_perception/{include,src}/{types,tracker,perception}.*` | `PerceptionUpdate::standing` |
| `mobile_manipulator_campaign/{include,src}/perception_feed.*` | applies `standing` to `World` |
| `mobile_manipulator_medium/{include,src}/workers.*` (new) | `WorkerConfig`, `Worker`, `workers_of`, `reservations`, `slow_zones` |
| `mobile_manipulator_medium/src/{medium_config,problem,planner,closed_loop}.cpp` | config; slow zones; planning world; D4 cost |
| `mobile_manipulator_campaign/{include,src}/worker_policy.*` (new) | D1: stillness, in the way, blocks, timers, "blocked" |
| `mobile_manipulator_campaign/{include,src}/{session,goal_manager}.*`, `src/plant_campaign.cpp` | wiring, worker route layer, `Blocked`, summary, `--worker-policy` |
| `tools/plant/plant_campaign.py`, `tools/plant/phase5c_stats.py` (new, + tests) | the flag; the tables |
| `docs/experiments/phase5c/{ensembles.sh,corpus_phase5c.json,results.md}` | runner, corpus, records |

---

### Task 1: The cells, the pausing worker, the measurements and the policy-off baselines

**Files:**
- Modify: `mobile_manipulator_plant/include/mobile_manipulator_plant/{types,movers,plant}.hpp`, `src/{movers,plant}.cpp`,
  `test/test_movers.cpp`, `test/test_plant_ideal.cpp`
- Modify: `mobile_manipulator_navigation/src/scenario_spec.cpp`, `test/test_scenario_spec.cpp`,
  `config/scenarios_site_v2.yaml`; `mobile_manipulator_campaign/src/{scenario_setup,session}.cpp`, `test/test_session.cpp`
- Create: `tools/plant/phase5c_stats.py`, `tools/plant/test_phase5c_stats.py`, `docs/experiments/phase5c/*`, the ledger

**Interfaces:**
- Produces: `MoverSpec::dwell_s` (double, default 0): after each crossing but the last the mover stands `dwell_s` at the
  end it reached, then walks the next crossing. Dwell time is neither walking nor `blocked_s`. Scenario key `dwell_s`,
  optional, in [0, 600].
- Produces: `MujocoPlant::mover_clearances() -> std::vector<MoverClearance>`, `struct MoverClearance { std::string
  name; double robot_m, panel_m; }` (true smallest distances of the robot's geoms and of the panel to that mover's geom).
- Produces: summary `worker_stats` per mover: `min_robot_m`, `min_panel_m`, `median_robot_m` (over ticks with the mover
  within 3 m), `contact_ticks_moving`, `contact_ticks_stopped`, `stopped_near_s` (robot stopped with the mover within
  1.5 m). Summary only: no frame changes.
- Produces: `phase5c_stats.py table --base DIR --new DIR [--gate] [--sets ...]` per cell: reached, contact runs (moving
  / stopped), deadlock runs (a worker held over 20 s), held time median / max, smallest and median robot and panel
  distance, median time, and (from Task 5) blocked events, detours, passes beside; Fisher one-sided per cell.
- Produces: `docs/experiments/phase5c/ensembles.sh given|perceived NAME [plant_campaign options]`, a copy of
  perception's runner with root `experiment_runs/phase5c` and `SETS` (default `workers,cutin,indoor`): `workers` (the
  three worker cells), `cutin` (`v2_worker_cuts_in_nav`, yielding), `stress` (the same, `--movers-no-yield`), `walkin`
  (`v2_worker_walks_in_nav`, `--movers-no-yield`), `indoor` (the two hallway cells), `controls` (perception's statics
  and door sets).
- Cells: `v2_worker_walks_in_nav` = the cut-in with start (-12.25, 1.0), trigger 1.1 m, 1.0 m/s, end (-12.25, -3.0).
  `v2_worker_hallway_leaves_nav` / `v2_worker_hallway_stays_nav` = `v2_room_r4_nav`'s start and goal, carry, timeout
  480 s; a 0.5 x 0.5 x 1.8 m worker from (11.0, 12.65) to (7.0, 12.65) at 0.8 m/s, trigger 6.0 m; leaves: crossings 2
  with a dwell; stays: crossings 1.

- [ ] **Step 1:** Tests: `MoverMotion.DwellsBetweenCrossings` (start (0,0), end (2,0), 1 m/s, crossings 2, dwell 3 s:
  at trigger + 2 s and + 4.9 s at (2,0); at + 5.5 s at (1.5,0); finished at + 7 s; `blocked_s()` 0 throughout);
  `MoverMotion.NoDwellIsToday` (dwell 0: positions equal to today's at 20 sampled times); `ScenarioSpec.AcceptsDwell`
  and `ScenarioSpec.RejectsNegativeDwell`; `Plant.MoverClearancesSeeThePanel` (a mover box placed 0.30 m from the
  panel's edge: `panel_m` 0.30 ± 0.005, `robot_m` ≤ `panel_m`). Run: FAIL.
- [ ] **Step 2:** Implement the dwell, the validator key, `scenario_setup`'s pass-through and `mover_clearances()`.
  Run the tests: PASS. `tools/run_nav_scenario.py` ignores `dwell_s` (Unity has no pause): one line in its header.
- [ ] **Step 3:** Summary `worker_stats` in the session (accumulated in the cycle callback, summary only). Test
  `Session.WorkerStatsSplitContactsMovingAndStopped` (the walk-in cell, seed 1, given, `movers_yield` false: contact
  ticks > 0 and `contact_ticks_moving + contact_ticks_stopped` equals the plant's mover contact ticks). Reference logs
  EQUAL x3.
- [ ] **Step 4:** `phase5c_stats.py` with `test_table_counts_deadlocks_and_contacts` (two fake summaries: one held 25 s
  not reached, one with stopped-only contacts: deadlock runs 1, contact runs moving 0 / stopped 1) and
  `test_fisher_flags_a_drop` (20/20 vs 12/20: flagged). Run `cpytest`: FAIL, implement, PASS.
- [ ] **Step 5:** The cells and the runner. Smokes (seed 1, given, switch off): the walk-in touches the robot (the
  probes' finding; if not, trigger 1.0 m, recorded); hallway: the worker stands at x 7.0 before the robot reaches the
  C1/H junction, in the perceived condition the robot first sees it standing; leaves: set `dwell_s` so the worker walks
  on after the robot has waited about 5 s (record the value); stays: ends by timeout behind the worker.
- [ ] **Step 6:** Policy-off baselines, 20 seeds: `given b_given` and `perceived b_perc` for `cutin,walkin,indoor`
  (`workers` and `stress` reuse perception's `g_workers_stop2`, `g_stress2`, `p_final`). results.md "Task 1" with the
  table and the suite counts.
- [ ] **Step 7:** Commit; review.

### Task 2: Who is a worker

**Files:**
- Modify: `mobile_manipulator_mpc/{include,src}/world.*`, `test/test_world.cpp`
- Modify: `mobile_manipulator_perception/{include,src}/{types,tracker,perception}.*`, `test/test_tracker.cpp`
- Modify: `mobile_manipulator_campaign/{include,src}/perception_feed.*`, `test/test_perception_feed.cpp`
- Create: `mobile_manipulator_medium/{include/mobile_manipulator_medium,src}/workers.{hpp,cpp}`, `test/test_workers.cpp`
- Modify: `mobile_manipulator_medium/src/medium_config.cpp`, `config/medium.yaml`, `include/.../problem.hpp`
  (`MediumConfig::workers`)

**Interfaces:**
- Produces (mpc): `struct MoverState { std::string name; enum class Kind { Mover, Track, Box } kind; Eigen::Vector3d
  center, velocity, size; double stamp; }`; `std::vector<MoverState> World::mover_states(double now) const` (the movers
  `movers_at` keeps, by name; `update_mover` → Mover, `update_track` → Track, `update_box` → Box).
  `struct StandingWorker { std::string name; Eigen::Vector3d center, size; double since; }`;
  `void World::set_standing_workers(std::vector<StandingWorker>)`, `const std::vector<StandingWorker> &
  World::standing_workers() const` (annotations only: never obstacles, never in `at()`).
  `World World::with_extra_movers(const std::vector<ObstacleBox> & boxes, double stamp) const` (a copy with the boxes
  as zero-velocity movers stamped `stamp`).
- Produces (perception): `PerceptionUpdate::standing` (`std::vector<StandingDetection>`, `{name, center, size, since}`):
  the tracker's `Static` entries with `stood` true that still hold returns this scan.
- Produces (medium): `struct WorkerConfig` (every `workers:` key of the Global Constraints; `policy` false,
  `panel_weight` 0 until Task 6); `MediumConfig::workers`; unknown keys rejected as in the other blocks.
  `struct Worker { std::string name; Eigen::Vector2d center, half, velocity; double height; bool detected_standing; }`;
  `std::vector<Worker> workers_of(const mmm::World & world, double now)`: Mover and Track kinds, then the standing
  workers (velocity zero, `detected_standing` true); Box kinds never.

- [ ] **Step 1:** Tests: `World.MoverStatesCarryKindAndVelocity` (a mover sampled twice 0.1 s apart 0.08 m: velocity
  0.8 m/s, kind Mover; a track keeps its given velocity; a stale one is left out); `World.StandingWorkersAreNoObstacles`
  (`at()` unchanged by `set_standing_workers`); `World.ExtraMoversOnlyInTheCopy`;
  `Tracker.ExportsStandingWorkerSizedStatics` (a 0.5 x 0.5 x 1.8 m cluster still for `confirm_s`: in `standing`; a
  1.2 x 0.8 x 1.0 m one: not; after it walks off: not); `PerceptionFeed.AppliesStandingAtLatency`;
  `Workers.DemoBoxesAreNotWorkers` (Review Focus 1); `Workers.WorkersOfIncludesStandingDetections`;
  `MediumConfig.LoadsTheWorkersBlock` and `MediumConfig.RejectsAnUnknownWorkersKey`. Run: FAIL.
- [ ] **Step 2:** Implement. Tests: PASS. Reference logs EQUAL x3. Suites: mpc, perception, medium, campaign.
- [ ] **Step 3:** Commit; review.

### Task 3: The worker policy (D1, pure logic)

**Files:**
- Create: `mobile_manipulator_campaign/{include/mobile_manipulator_campaign,src}/worker_policy.{hpp,cpp}`,
  `test/test_worker_policy.cpp`

**Interfaces:**
- Consumes: `Worker`, `WorkerConfig` (Task 2).
- Produces:
  ```cpp
  struct RouteBlock { std::string worker; Eigen::Vector2d center, half; };  // the worker's box grown by clearance_m
  struct PolicyInput { double t; std::vector<Worker> workers; std::vector<Eigen::Vector2d> route_ahead; };  // from the robot, along the tracked route
  struct PolicyOutput {
    std::vector<RouteBlock> blocks;       // every still worker in the way, while it stays
    std::set<std::string> still;          // still workers (F2: stop boxes and slow zones), in the way or not
    bool blocks_changed = false;          // the session rebuilds the worker layer and re-plans
    bool blocked_event = false;           // once per blocked episode, at wait_s with no adoptable route
  };
  class WorkerPolicy {
  public:
    explicit WorkerPolicy(WorkerConfig config);
    PolicyOutput update(const PolicyInput & in);
    // A route found while blocked: adoptable at once if not longer than the blocked remainder by more than
    // detour_ratio or detour_m, else only from wait_s after the block began.
    bool may_adopt(double route_length_m, double blocked_remainder_m, double t) const;
    void no_route(double t);              // the search found nothing: "blocked" at wait_s
    void new_goal();                      // timers and episodes restart; the stillness history stays
    void reset();                         // everything clears
  };
  ```

- [ ] **Step 1:** Tests: `WorkerPolicy.StillAfterTwoSeconds` (0.1 m/s from t 0: not still at 1.9 s, still at 2.0 s);
  `WorkerPolicy.JitterDoesNotFlickerTheBlock` (Review Focus 5: still and in the way, then speeds alternating 0.1 /
  0.25 m/s each 0.1 s for 5 s: the block stays, `blocks_changed` false after the first); `WorkerPolicy.
  StillWorkerAheadBlocks` (worker at 3 m on the route: block with half (0.25 + 0.4, 0.25 + 0.4), `blocks_changed`
  once); `WorkerPolicy.WorkerBesideOrBehindDoesNotBlock` (centre 1.1 m beside the route's line, its grown edge 0.45 m from it,
  outside the 0.385 m band; and 1 m behind the robot: no block; the beside one is in `still`);
  `WorkerPolicy.VanishedWorkerLiftsTheBlock` (anti-goal 4: a blocking worker absent from the input, a track ended or a
  standing detection gone: block lifted at once, `blocks_changed`); `WorkerPolicy.ShortDetourAdoptedAtOnce` (remainder 8 m, route 9.5 m: true at
  once); `WorkerPolicy.LongDetourWaitsForTheWait` (route 40 m: false at block + 9.9 s, true at + 10 s);
  `WorkerPolicy.BlockedOnceAfterTheWait` (`no_route` at + 1 s: `blocked_event` true at + 10 s, not again);
  `WorkerPolicy.WalkingAgainLiftsTheBlock` (0.4 m/s for 0.5 s: block gone, `blocks_changed`);
  `WorkerPolicy.TwoWorkersBlockUntilBothLeave` (Review Focus 2); `WorkerPolicy.NewGoalRestartsTheTimers`. Run: FAIL.
- [ ] **Step 2:** Implement. Tests: PASS (campaign suite).
- [ ] **Step 3:** Commit; review.

### Task 4: F2 keeps people first (D3, G3, G4, G8); checkpoint 1

**Files:**
- Modify: `mobile_manipulator_medium/src/workers.cpp`, `test/test_workers.cpp`
- Modify: `mobile_manipulator_medium/{include,src}/{closed_loop,planner,problem}.*`, `test/test_problem.cpp`
- Modify: `mobile_manipulator_campaign/src/session.cpp` (`before_medium_plan`), `src/plant_campaign.cpp`,
  `test/test_session.cpp`; `tools/plant/plant_campaign.py` (`worker_policy=True` → `--worker-policy`)

**Interfaces:**
- Consumes: `workers_of`, `WorkerPolicy::update` (`still`), `World::with_extra_movers`.
- Produces: `std::vector<mmm::ObstacleBox> reservations(const std::vector<Worker> & workers, const std::set<std::string>
  & still, const WorkerConfig & config, double arm_margin_m)`: per walking worker `reserve/<name>/ahead` (its box swept
  along its velocity over `reserve_ahead_s`), `/stop` (its box), `/back` (swept against its velocity over
  `reserve_back_s`); per still worker `/stop` only; each grown horizontally by `clearance_m - arm_margin_m`, height
  the worker's. `struct SlowZone { Eigen::Vector2d center, half; double scale; }`; `std::vector<SlowZone>
  slow_zones(const std::vector<Worker> &, const std::set<std::string> & still, const WorkerConfig &)`.
- Produces: `struct WorkerPlanInputs { std::vector<mmm::ObstacleBox> reserved; std::vector<SlowZone> slow;
  std::vector<Worker> workers; }`; `void ClosedLoopStepper::set_worker_inputs(WorkerPlanInputs)`: the next medium plan
  plans in `world_.with_extra_movers(reserved, now)`, minus the reserved boxes the robot's start footprint (grown by F2's
  base margin) already overlaps, and with the speed share 0 from the robot's place when it dropped one (it stops as soon
  as it can, G3); `RouteTask::slow` (the slow zones) caps `speed_scale` in `schedule_speed`. B5 and the stop check keep
  `world_`.
- Session: with the switch on, `before_medium_plan` runs the policy on the cycle's workers and sets the stepper's
  inputs. With it off nothing is called.

- [ ] **Step 1:** Tests: `Workers.ReservationsCoverTheThreeOutcomes` (worker at (5, 1.5), velocity (0, -1): ahead spans
  y 1.5 → -1.5 and back y 1.5 → 2.5, each ± (0.25 + 0.35) in x, stop the box ± 0.35); `Workers.StillWorkerGetsOnlyItsStopBox`;
  `Workers.SlowZoneOnlyForStillWorkers`; `Problem.SlowZoneCapsTheSpeedShare` (a zone over s 2-3 m: `speed_scale` ≤ 0.5
  there, unchanged elsewhere); `ClosedLoop.ReservationTheRobotIsInIsDroppedAndThePlanStops` (a reserved box over the
  start: the plan is not infeasible and its last sample's speed ≤ 0.02 m/s). Run: FAIL.
- [ ] **Step 2:** Implement `reservations`, `slow_zones`, the stepper's planning world and the speed cap. Tests: PASS.
- [ ] **Step 3:** Session tests (MuJoCo plant, given, seed 1, `--worker-policy`): `Session.PeopleFirstAtTheCrossing`
  (`v2_worker_crossing_nav`: reached, the worker's `blocked_s` 0, no contact, `min_panel_m` ≥ 0.3);
  `Session.CutInWorkerIsNotHeld` (`v2_worker_cuts_in_nav`, yielding: the worker's `blocked_s` < 20 s and the run
  reaches). Run: FAIL before the wiring, PASS after. Reference logs EQUAL x3 (switch off); the switch on in a cell
  without workers frame-equal to off.
- [ ] **Step 4:** Checkpoint 1 ensembles, `--worker-policy`: `given c1_given` and `perceived c1_perc` for
  `workers,cutin,stress,walkin`. Tables against Task 1 and perception's sets; results.md "Task 4"; tune
  `reserve_ahead_s`, `slow_pass_*` only on these ensembles, each change recorded. If the given cut-in still touches
  or holds because of F2's 0.4 s period: rerun with `--medium-config medium_5hz.yaml` and report (Global Constraints:
  the fallback, not a B5 change). Report to the user (checkpoint 1).
- [ ] **Step 5:** Commit; review.

### Task 5: Around, wait, another route, "blocked", resume (G1, G2, D2); checkpoint 2

**Files:**
- Modify: `mobile_manipulator_campaign/{include,src}/{session,goal_manager}.*`, `test/test_session.cpp`,
  `test/test_goal_manager.cpp`; `src/demo_server.cpp` (forwards the event like the others); `tools/plant/phase5c_stats.py`

**Interfaces:**
- Consumes: `PolicyOutput::blocks`, `blocks_changed`, `blocked_event`; `WorkerPolicy::may_adopt`, `no_route`.
- Produces: the worker layer: `RouteBlock`s rasterized as Occupied route cells, merged with perception's layer in
  `apply_route_layer` (in the given condition the worker layer alone); `blocks_changed` rebuilds the map and re-plans
  the tracked route (the existing path of `apply_route_layer`). `GoalEventKind::Blocked` (not terminal; the goal stays
  Tracking or Planning until its deadline). With a worker block in the map, a search that finds nothing calls
  `policy.no_route(t)` instead of `fail_search` and is retried when the blocks change or every `wait_s`; a found route
  is adopted only when `may_adopt` says so, else held and re-checked each cycle. Summary `worker_policy`: `blocks`,
  `replans`, `passes_beside`, `detours`, `blocked_events`, `first_blocked_s`.

- [ ] **Step 1:** Tests (MuJoCo plant, given, seed 1, `--worker-policy`): `Session.StoppedWorkerIsPassedBeside`
  (`v2_worker_stops_in_lane_nav`: reached; `passes_beside` ≥ 1; `detours` 0; `min_robot_m` ≥ 0.3);
  `Session.HallwayWorkerWhoLeavesResumes` (`v2_worker_hallway_leaves_nav`: reached; `detours` 0; `blocked_events` 0);
  `Session.HallwayWorkerWhoStaysDetoursOrReportsBlocked` (`v2_worker_hallway_stays_nav`: either a detour adopted at
  least `wait_s` after the first block and reached, or one `Blocked` event at ≥ `wait_s` and the goal alive until its
  deadline; no contact either way); `Session.WorkerOnTheGoalHoldsAndReportsBlocked` (Review Focus 3: a test scenario
  with a worker standing 0.3 m from the goal; one `Blocked`, no `Failed`, no contact);
  `Session.WorkerBlocksClearOnResetAndNewGoal` (Review Focus 4: blocks and worker layer empty after `reset`; a new goal
  restarts the timers); `GoalManager.BlockedIsNotTerminal`. Run: FAIL.
- [ ] **Step 2:** Implement. Tests: PASS. Reference logs EQUAL x3; the switch on in the control cells frame-equal to
  off.
- [ ] **Step 3:** Checkpoint 2 ensembles, `--worker-policy`: `given c2_given` and `perceived c2_perc` for
  `workers,indoor,cutin`. Tables; results.md "Task 5"; the long way's outcome in `stays` (route found or "blocked")
  named. Report to the user (checkpoint 2).
- [ ] **Step 4:** Commit; review.

### Task 6: The panel kept away from workers (G5, D4)

> **Cut by the user, 2026-12-08, at checkpoint 2** (D4: "cutting it is the user's call"). Not built; the reasons
> and what follows are in results.md "Task 6". The unused keys `workers.panel_range_m` and `workers.panel_weight`
> were removed. Task 8 runs without a panel term; contribution 3 of the thesis introduction is reworded.

**Files:**
- Modify: `mobile_manipulator_medium/{include,src}/{problem,planner,workers}.*`, `test/test_problem.cpp`,
  `test/test_planner.cpp`; `config/medium.yaml` (`workers.panel_weight`, `workers.far_side_seed`)

**Interfaces:**
- Consumes: `WorkerPlanInputs::workers`.
- Produces: a cost term `panel_weight * sum max(0, panel_range_m - d)^2` over the samples, d the panel's (and arm's)
  distance to each worker's box predicted at the sample (walking: constant velocity, capped as `kMoverPredictS`;
  still: where it stands); `far_side_seed`: with a worker within `panel_range_m` of the route ahead, of the side pose
  seeds only the one on the far side from it is offered (as 5B's `inside_side_seed`). Both off: logs byte-identical.

- [ ] **Step 1:** Tests: `Problem.PanelCostZeroBeyondTheRange`, `Problem.PanelCostGradientPointsAway`;
  `Planner.FarSideSeedAwayFromTheWorker` (a still worker 0.9 m left of a straight route: the side seed offered is the
  right one); `Planner.PanelTermKeepsThePanelFarther` (same world: the chosen plan's smallest panel distance to the
  worker larger with the term than without, and the plan still feasible). Run: FAIL.
- [ ] **Step 2:** Implement. Tests: PASS. Reference logs EQUAL x3.
- [ ] **Step 3:** Ensembles, `--worker-policy` with the term on (`panel_weight` the builder's, at most two values
  tried, each recorded): `given c3_given`, `perceived c3_perc` for
  `workers,cutin,indoor`, against checkpoint 2. It ships on only if no cell loses success and median times stay within
  10 % (my call; the spec's "much time"); results.md "Task 6" either way. If it runs long, cutting it is the user's
  call.
- [ ] **Step 4:** Commit; review.

### Task 7: The whole-branch review (before the closing ensembles)

- [ ] **Step 1:** Write the review prompt (the spec, this plan, the diff from ee65ed95, the
  ledger, the anti-goals and Review Focus); the user's agent runs it.
- [ ] **Step 2:** Fix each finding (one commit each, tests first), rerun only the cells each fix can affect plus a
  control; record the review and the resolutions in results.md "The whole-branch review".

### Task 8: The closing ensembles and the records

- [ ] **Step 1:** Set the shipped defaults (`workers.policy: true`; Task 6 was cut); reference logs regenerated only
  if the defaults change a reference run (recorded as a comparability row).
- [ ] **Step 2:** Closing ensembles: `given final_given`, `perceived final_perc` for
  `workers,cutin,stress,walkin,indoor,controls`. The design's D6 table, filled: each "Done when" met or the reason.
  Since the whole-branch review: `indoor` has a third cell (`v2_worker_hallway_detour_nav`, the long way driven to
  its end), which needs its own policy-off baseline (`SETS=detour ... --no-worker-policy`, both conditions); the
  worker cells' policy-off controls run with `--no-worker-policy` (seeds 1-3), now that the policy is the default.
- [ ] **Step 3:** Records: results.md "Phase summary", the roadmap (step 5 marked built, the decision log, the
  comparability rows: F2's planning world with reservations, the route map's worker layer, `GoalEventKind::Blocked`,
  the new cells), ADR 0023 (workers in the medium and route layers: people first, no backing up, standing people as
  workers). Run retention named in results.md.
- [ ] **Step 4:** All suites; commit; report to the user (merge on their word).
