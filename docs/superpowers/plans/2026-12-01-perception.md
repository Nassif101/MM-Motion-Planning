# Perception Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or
> superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Unknown static obstacles and workers reach the route planner, F2 and B5 only through the plant's lidar,
with one independent whole-body stop check, measured against given-information runs on the same cells.

**Architecture:** A new ROS-free C++ package `mobile_manipulator_perception` turns each `LidarObservation` into
map-frame points, removes the robot's own and the known world's returns, splits moving from static, keeps a
persistent voxel layer and exports merged axis-aligned boxes, worker tracks and a route-grid observed layer. The
campaign session applies those exports (after a fixed simulated latency) to B5's and F2's shared `World` through new
additive inputs and to the route planner's `GridSnapshot`. A `StopCheck` in `mobile_manipulator_mpc` sweeps the robot
and panel over a braking motion before every command, through the stepper's existing `command_guard` hook.

**Tech Stack:** C++17, Eigen, FCL (through `mobile_manipulator_mpc::CollisionModel`), gtest (colcon, ctest) in the dev
container; Python 3 + pytest for tools; the MuJoCo plant's `plant_campaign`; run logs read with
`tools/plant/plant_stream.RunLog`.

**Spec:** [docs/superpowers/specs/2026-11-28-perception-design.md](../specs/2026-11-28-perception-design.md)
(approved 2026-12-01, re-checked after 5B).

## Carried in from branch `review-fixes` (merged into `perception` 2026-12-04)

`review-fixes` (the external pipeline review's adopted plan, off c1090a8) was merged on the user's word. Every default
leaves the given runs as they were (reference logs EQUAL after every task), so Anti-goal 1 holds. Records:
[review-fixes/results.md](../../experiments/review-fixes/results.md), the roadmap's entries of 2026-12-03 and 2026-12-04.

- **Landed and active:** the collision pass counts the pairs beyond the budget only on request (F2 about 6.6 % faster,
  the same rows; F2 never requests it). **Landed, off by default:** the passage approach in the router (`--route-approach`, slice 1, stopped: it adds nothing to the door count); the row trace
  at every stage (`--row-trace-all`) and the fork keys `medium_plan_extra`, `b5_medium_feasibility`,
  `b5_heading_weight` (diagnostics); F2's seeds side by side (`parallel_seeds` in medium.yaml, default 1): 4 workers make
  the plans of an unlimited budget (gap 160/160, door 57/60, beam 20/20) with F2's cycle p99 188 -> 82 ms one run at a
  time and 244 -> 131 ms four at once. **Pending the user's decision on that default**, and on a live check that also
  records B5's cycle times and missed deadlines.
- **For this plan's tasks** (also in the ledger, section of 2026-12-03): Tasks 8-9, before the worker cells are judged:
  the mover times in F2 (`schedule_speed`'s dt, the extrapolation), never tested on the given sets. Tasks 7-10, perceived
  mode: re-check the pair budget (margin-relative order, per-obstacle grouping) only if inside-margin drops are frequent.
  Tasks 7 and 9: the reference-time clamp, only if the stop check or crossing workers produce multi-second holds.
- **Not yet answered, raise before Task 7:** the external reviewer's two companion reviews of 2026-12-02 (kept outside the
  repository). Perception and the stop check: 1 Critical (the stop check's sign handling) and 6 Important; they bear on
  Task 6's stop check and on Task 7. The MuJoCo plant: the plant model has no arm-arm or arm-base contact pairs, and the
  campaign's contact counts use the 50 Hz samples only (`Plant::substep_contacts` exists but does not feed the counts):
  both bear on Anti-goal 2, since every "no contact run" so far is blind to those contacts.
- **Open from the review plan:** item 5 (a limited reverse as a recovery) is not built: the door still fails in about 3 of
  60 runs at `speed_fraction` 0.8 (none at the door at 0.6), a knife-edge at the door post (the mouth investigation,
  closed 2026-12-04 without a fix). Item 6's F2 yaw-acceleration row and DAQP `primal_init` path were deferred from
  item 2 as their own slice (they change plans).
- The `review-checks` worktree (off c1090a8, uncommitted, the env-gated review counters `MM_REVIEW_*` the pair-budget
  and clamp re-checks above use): the user has not decided what to keep.

## Amendment 1 (2026-12-04, PROPOSED): before Task 7, and what Tasks 7-10 take from the reviews

The perception review and the plant review of 2026-12-02 were checked against the code and the run logs (2026-12-03/04).
What holds goes in here; what did not hold is left out (the coarsening as the stalls' cause: 17 of 18 door-then-beam
runs at the box cap reached the goal and seed 9 never neared it; `lever_m` 2.0: the farthest panel corner is 1.65 m from
the yaw axis and 1.58 m from the shoulder joints; the box-name churn: B5's depth guard is off).

### Task 6b: before Task 7 (new)

1. **The route-layer fixes** (uncommitted since 2026-12-02, carried across the merge): rebuild on the merged tree
   (`--executor sequential`), the campaign's perception, generated-session and goal-manager tests, reference logs EQUAL
   x3, a review of the diff, commit.
2. **The stop check's sign rule:** an axis whose command opposes its executed velocity is never swept today. Sweep from
   the executed velocities and from the commanded ones on the opposing axes; pass only if both pass. Test first: executed
   +0.02, command -0.5 on one axis, an obstacle on the commanded side (passes today, must fail). B5's own rate clamp
   keeps the real gap near a centimetre, but the check must not lean on B5.
3. **Contacts the plant cannot see** (they make every "0 contact runs" so far blind to them):
   - the campaign counts the physics substeps with a robot contact (`Plant::substep_contacts`) in each run's summary,
     and `perception_stats`' contact gate uses them;
   - the generated robot model pairs the panel with B5's four `self_links` and the distal arm links with the base's
     geoms (today robot geoms collide only through the panel-base pairs); a self-clearance in the ground truth beside
     the world one; checked contact-free in the qualified poses; reference logs must stay EQUAL (pairs that never touch
     change nothing), else the given baselines are redone;
   - the run-log writer checks the stream after every write, flush and close, and `plant_campaign` writes
     `summary.json` only after a clean close (a full disk must not leave a truncated log beside a passing summary).
4. **The audit's oversized boxes** (Task 4-5 review I2): `overreach_max_m`, `excess_m3_max`, `excess_share_max` per run.
5. **Records corrected:** the arm qualification's tolerance is 2 mrad (about 3 mm at the panel corner), not 2 mm; the
   envelope's top speed is 0.3 m/s (F2 drives at 0.8 of it), so the 0.26 m/s braking qualification covers the cruise;
   173 of 260 runs with an unknown obstacle reached the box cap, not every run; B5's depth guard (the per-name state) is
   off by default.
6. **The arm qualification widened:** from the fastest joint speeds the shipped stack produces (measured from the given
   ensembles' logs first), and one combined base, yaw and arm braking case.

### Changes to Tasks 7-10

- **Task 7:** the late-box test places the box by the stopping budget (detection 2.1 s at 0.26 m/s plus the stopping
  distance from the robot's front), one case with room (hold, no contact) and one without (incident); a re-plan is
  requested only after a refusal lasting 1 s AND when the blocking obstacle is a static box reaching into the route
  band (not a track, not overhead); the given condition with the check on counts refusal episodes, and if the tight
  cells show false holds the check's arm stop follows `safe_arm_hold`'s faster stops (measure first). The given
  baselines are redone with the substep contact count (the runs themselves are unchanged). `parallel_seeds` stays 1
  through this phase unless the user rules otherwise (it changes F2's plans, so every baseline would be redone).
- **Tasks 8-9:** the tracker clusters in the horizontal plane (radius about 0.25-0.30 m, z 0.10-2.0 m); a single
  visible face is pushed back along the sensor ray to a worker-sized footprint (0.5 x 0.5 m, at least 1.8 m high) so
  face switches do not inject velocity spikes; only worker-sized clusters are held out of the layer as candidates, and a
  candidate that turns out static keeps its accumulated confirmation; a velocity dead band after a few near-still scans;
  coasting decays after 0.5 s; track points leave `occupied` but keep their rays in `clearing`. For movers the stop
  check accepts a command no worse than holding (per obstacle). The mover-time fixes in F2 (ledger, 2026-12-03) come
  first, with their design decision. One worker cell runs with a non-yielding worker (a plant option) as a stress case.
- **Task 10:** the occlusion count reports both "any corner shadowed" and "every corner and the centre shadowed".
- **Deferred to the plant's own backlog** (not this phase): lidar realism stress profile (mixed pixels, dropout,
  extrinsic tilt), the base-acceleration feedforward ablation, roll/pitch and wheel-contact logging, the BVH ray bound
  speedup.
- **Held** (user 2026-12-03): a fast confirmation tier near the robot waits for the tracker (a walking worker dwells
  about 0.6 s in a voxel, so a short confirmation would leave walls behind it).

## Global Constraints

- Branch `perception` (worktree `.worktrees/perception`, off main 6bc7f2f); never commit on main; one commit per task
  or fix; push/merge only on the user's word.
- **Anti-goal 1:** with the given condition (the default) and the stop check off, every frame after the Hello is
  byte-identical to main for the same arguments: `tools/plant/check_reference_logs.py` (Task 0) against
  `docs/experiments/phase5b/reference_logs.json`, EQUAL x3 at every task that touches the campaign, mpc or medium.
- **Anti-goal 2:** 0 contact runs in the given and perceived conditions. Map error is a measurement, not a gate.
- **Anti-goal 3:** cells with nothing unknown: perceived not worse than given (Fisher's exact one-sided, p < 0.05
  flags a regression, `tools/plant/compare_variants.py`); no perceived box from the robot or the known world.
- **Anti-goal 4:** no persistent cell from a tracked worker; no hold caused by a perceived box on a worker's path.
- **Anti-goal 5:** the plant's labels (`geom`, `cls`) never reach the perception package or the planners; they are
  used only in `perception_metrics` (validation) and tests.
- Perception compute p99 ≤ 30 ms per scan on one core of the MacBook Air M4, the plant's casting excluded.
- Deterministic, bit-identical campaigns: simulation time only; stable ordering; perception runs synchronously when
  the session drains a scan; exports apply at `t_end + latency_s`.
- Known world = site boxes + scenario obstacles with `known` true (default). The robot's pose stays ground truth.
- Every judgement on ensembles (realistic plant, seeds 1-20, the corpus's route source), never single runs. 5B's
  shipped defaults (`tilt_w200`) throughout; the 2.5 Hz Mac profile (`medium.yaml`) is the judged profile.
- B5's 0.05 m arm/panel and 0.12 m base margins, its slack gate and E1's limits stay; not retuned here.
- C++ for package code, Python for tools; no host-absolute paths, credentials or `build/ install/ log/` committed.
- Builds in the container `mm-motion-planning-ma-robot-sim-1`, from the worktree's own `ros2_ws`:
  `MAKEFLAGS=-j3 colcon build --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo` (the first build
  is a full one). Touch host-edited files inside the container before building (mtime trap). Campaign binaries link
  medium/mpc statically: delete `build/mobile_manipulator_campaign` executables after an mpc/medium-only change.
  Helpers recreated in the session scratchpad (not the repo): `cbuild PKG...`, `ctest_pkg PKG REGEX`, `cpytest FILE`.
- Suites per task by the diff (skip the mpc suite when `mobile_manipulator_mpc` and the headers it includes did not
  change); all suites at each checkpoint and at the end. Baselines at 5B's close: mpc 527, medium 204, campaign 222,
  tools 580.
- Host: ensembles under `caffeinate -i`, checked against `pmset -g log`; never overlap with Unity Play or another
  timed ensemble; a new output directory per changed setting under `experiment_runs/perception/`.
- After each task: commit; a subagent review on Opus (prompt, review and response in `docs/reviews/perception/`,
  git-ignored, never committed or cited); ledger `.superpowers/sdd/2026-12-01-perception/progress.md`. Stop for the
  user only at checkpoints and for rulings.
- Records: `docs/experiments/perception/results.md` with a problem/cause/resolution table per task; a roadmap
  decision-log entry per checkpoint; ADR 0022 at the end.

## Review Focus

1. **An unknown obstacle first seen inside braking distance** (it appears from behind a corner or the panel): the stop
   check must hold, and record an incident if stopping room is short. Test: Task 7 `Session.StopCheckHoldsForABoxSeenLate`.
2. **The robot's own geometry while the arm moves fast in sweep mode** (motion distortion within a scan): no perceived
   box may come from the robot or the panel. Test: Task 2 `SelfFilter.UsesEachBatchsConfiguration` and Task 4
   `Session.NoPerceivedBoxFromTheRobotWhileTheArmSwings`.
3. **Clutter that exceeds the box cap:** the export must coarsen, never drop occupied space. Test: Task 3
   `BoxExport.CapNeverDropsOccupiedSpace`.
4. **A session reset versus the next goal of a mission:** the layer and tracks persist across goals and clear on
   `Session::reset`. Test: Task 4 `Session.PerceptionPersistsAcrossGoalsAndClearsOnReset`.
5. **Points outside the route map or outside the height band** (the site's edge, the ground, the sky): ignored, never an
   out-of-range write. Test: Task 3 `RouteLayer.PointsOutsideTheMapAreIgnored`.

## File structure

New package `ros2_ws/src/mobile_manipulator_perception/` (ament_cmake, library `mobile_manipulator_perception`,
depends on `mobile_manipulator_routing` (observation, grid types), `mobile_manipulator_geometry` (primitives,
`FootprintProjector`), `mobile_manipulator_navigation` (`Box`), Eigen; no ROS nodes, no MuJoCo, no mpc):

| File | Responsibility |
|---|---|
| `include/.../types.hpp` | `PerceptionConfig`, `Aabb`, `PerceivedBox`, `Track`, `ScanPoints`, `PerceptionUpdate` |
| `self_filter.{hpp,cpp}` | posed robot + panel primitives per batch, drop points inside them + tolerance |
| `map_subtraction.{hpp,cpp}` | drop points within tolerance of known boxes and the ground |
| `voxel_layer.{hpp,cpp}` | sparse 3D voxels: confirmation, gap, decay, ray clearing, unobserved state |
| `box_export.{hpp,cpp}` | confirmed voxels → merged AABBs, stable names, cap by coarsening |
| `route_layer.{hpp,cpp}` | voxels in the base band → `routing::Cell` observed layer for a grid |
| `tracker.{hpp,cpp}` | (slice 3) clustering, association, constant-velocity filter, moving/static split |
| `perception.{hpp,cpp}` | `Perception::update`: the pipeline per observation |

Modified elsewhere:

| File | Change |
|---|---|
| `mobile_manipulator_mpc/{include,src}/scene.*` | `Scene::box_known` |
| `mobile_manipulator_mpc/{include,src}/world.*` | `set_perceived`, `update_track`, `remove_mover` |
| `mobile_manipulator_mpc/{include,src}/stop_check.*` | (slice 2) `StopCheck` |
| `mobile_manipulator_plant/{include,src}/plant.*` | (slice 2) substep contact recorder |
| `mobile_manipulator_campaign/.../session.{hpp,cpp}` | condition, map error, perception wiring, route layer, stop check |
| `mobile_manipulator_campaign/.../mujoco_plant.{hpp,cpp}` | perceived feed in `update_world` |
| `mobile_manipulator_campaign/.../perception_feed.{hpp,cpp}` | latency queue, applies exports to `World` |
| `mobile_manipulator_campaign/.../perception_metrics.{hpp,cpp}` | validation: detection delay, track error, occlusion count, box audit |
| `mobile_manipulator_campaign/src/plant_campaign.cpp` | `--perception`, `--map-error`, `--stop-check` |
| `mobile_manipulator_navigation/config/scenarios_site_v2.yaml` | `known: false` flags |
| `tools/plant/plant_campaign.py` | `--perception`, `--stop-check`, corpus field `map_error` |
| `tools/plant/check_reference_logs.py`, `tools/plant/perception_stats.py` | new tools (+ tests) |
| `docs/experiments/perception/` | corpus, ensembles script, results |

---

### Task 0: Baselines, corpus and the reference-log check

**Files:**
- Create: `tools/plant/check_reference_logs.py`, `tools/plant/test_check_reference_logs.py`
- Create: `docs/experiments/perception/corpus_perception.json`, `docs/experiments/perception/ensembles.sh`
- Create: `docs/experiments/perception/results.md` (Task 0 section), the ledger

**Interfaces:**
- Produces: `check_reference_logs.py [--reference FILE] [--repeat N] --out DIR` reruns each run of the reference file
  with the built binary, prints `EQUAL` or `DIFF <run>` per run and exits non-zero on any DIFF. Function
  `compare(reference: dict, fingerprints: dict) -> list[str]` (the differing run names).
- Produces: `ensembles.sh given|perceived NAME [--stop-check] [extra plant_campaign.py options]` with
  `SETS=statics,beams,gaps,door,workers,maperror`, `SEEDS` (default 20), always `--lidar --prediction --seed-detail`,
  output `experiment_runs/perception/NAME/<set>`, `--diagnostics` in both conditions (recording only; B5's dropped
  pairs).
- `range_m` 6.0 covers F2's view (8 s at 0.8 of v_max) plus braking and room (the spec's re-check); recorded.
- Corpus cells: `statics` = `v2_low_beam_123_nav`, `v2_low_beam_130_nav`, `v2_door_then_beam_nav`,
  `v2_gate_right_swing_nav` (lattice); `beams` = `e3_beam_straight_1..4`, `e3_beam_turn_1..4` (synthetic);
  `gaps` = `e3_gap_straight_1..4`, `e3_gap_turn_1..4` (synthetic); `door` = `corpus_door.json` (lattice, 3 × 20);
  `workers` = `v2_worker_crossing_nav`, `v2_worker_late_crossing_nav`, `v2_worker_stops_in_lane_nav` (lattice);
  `maperror` = the eight gap cells × `brace_left` offsets dy = −0.01, −0.03, −0.05, −0.08, −0.12 m (into the gap).

- [ ] **Step 1:** Test `test_compare_flags_only_changed_runs`: `compare({"runs": {"a": {"fingerprint": "x"}, "b":
  {"fingerprint": "y"}}}, {"a": "x", "b": "z"}) == ["b"]`; and `test_missing_run_is_a_diff` (a run absent from the
  fingerprints is listed). Run `cpytest tools/plant/test_check_reference_logs.py`: FAIL (no module).
- [ ] **Step 2:** Implement the tool (fingerprints with `medium_diag.log_fingerprint`). Run the test: PASS. Run the
  tool on main's build: `EQUAL` x3 for all three reference runs.
- [ ] **Step 3:** Write the corpus and `ensembles.sh` (perceived mode refuses until Task 1 exists: it passes
  `--perception perceived`, which the binary rejects today). Smoke: `SEEDS=1 SETS=workers ensembles.sh given smoke`
  runs the three worker cells on the plant and each run ends with a reason (they have never run on the plant: record
  what they do).
- [ ] **Step 4:** Given baselines on main's code: `caffeinate -i bash docs/experiments/perception/ensembles.sh given
  base_given` for statics, beams, gaps, door, workers. Record reached / contacts per cell in results.md Task 0, and
  whether `--lidar` changes a run (one reference run with and without `--lidar`: fingerprints equal or not, recorded).
- [ ] **Step 5:** Commit (tools, corpus, script, results Task 0 section).

### Task 1: The `known` flag, the conditions and `World`'s new inputs

**Files:**
- Modify: `mobile_manipulator_mpc/include/mobile_manipulator_mpc/scene.hpp`, `src/scene.cpp`, `test/test_scene.cpp`
- Modify: `mobile_manipulator_mpc/include/mobile_manipulator_mpc/world.hpp`, `src/world.cpp`, `test/test_world.cpp`
- Modify: `mobile_manipulator_campaign/include/.../session.hpp`, `src/session.cpp`, `test/test_session.cpp`,
  `src/plant_campaign.cpp`
- Modify: `mobile_manipulator_navigation/config/scenarios_site_v2.yaml`, `tools/plant/plant_campaign.py`
  (+ its test)

**Interfaces:**
- Produces: `Scene::box_known` (`std::vector<bool>`, index-aligned with `Scene::boxes`; true for site boxes and for
  scenario obstacles without `known: false`).
- Produces in `World`:
  - `void set_perceived(std::vector<ObstacleBox> boxes)`: replaces the perceived boxes; `statics()` and
    `static_bounds()` return the known boxes followed by the perceived ones (bounds computed here); `set_static`
    keeps the perceived set. No velocity, no staleness.
  - `void update_track(const std::string & name, const Eigen::Vector3d & center, double yaw, const Eigen::Vector3d &
    size, const Eigen::Vector3d & velocity, double stamp)`: a mover whose velocity is the given one (not differenced).
  - `void remove_mover(const std::string & name)`.
- Produces in the session: `enum class PerceptionCondition { Given, Perceived }`; `SessionConfig::perception`
  (default `Given`); `struct MapErrorOffset { std::string box; double dx, dy; }`; `SessionConfig::map_error`
  (`std::vector<MapErrorOffset>`); `SessionConfig::stop_check` (bool, default false; used from Task 7).
- `plant_campaign --perception given|perceived`, `--map-error BOX:DX,DY` (repeatable); `plant_campaign.py run
  --perception`, `--stop-check`, corpus cell field `"map_error": [{"box": "brace_left", "dx": 0.0, "dy": -0.03}]`.
- Flags in `scenarios_site_v2.yaml`: `known: false` on `low_beam` (both low-beam cells), `low_beam` and `low_beam_2`
  (`v2_door_then_beam_nav`, gate posts and walls stay known), `approach_shelf` (`v2_gate_right_swing_nav`), and the
  beam of each `e3_beam_*` cell. Gap braces stay known.

- [ ] **Step 1: Failing tests.**
  - `Scene.ObstacleKnownDefaultsTrue`, `Scene.KnownFalseIsRead` (a scenario with one `known: false` obstacle:
    `box_known` false at its index, true elsewhere; site boxes true).
  - `World.PerceivedBoxesFollowTheKnownOnes` (statics() = known then perceived, bounds aligned),
    `World.SetStaticKeepsThePerceived`, `World.EmptyPerceivedLeavesAtUnchanged` (at() equal to before for any t),
    `World.TrackUsesItsOwnVelocity` (two samples 0.1 s apart with velocity (0.8, 0, 0): `movers_at(1.0, t)` centre
    moved 0.8 m regardless of the samples' spacing), `World.RemovedMoverIsGone`.
  - `Session.PerceivedWithholdsUnknownBoxesFromTheWorld` (`v2_low_beam_123_nav`, perceived: the stepper's
    `world().statics()` has no `low_beam`; given: it has), `Session.GivenPassesScenarioBoxesToTheRouteMap`
    (`v2_gate_right_swing_nav`, generated routes, given: the routing grid's known layer is occupied under
    `approach_shelf`; perceived: not), `Session.MapErrorMovesThePlantsBoxOnly` (the plant's `brace_left` geom
    centre moved by dy, the World's not), `Session.PerceivedNeedsTheLidar` and `Session.PerceivedRefusesRecordedRoutes`
    (`std::invalid_argument`), `Session.UnknownMapErrorBoxIsRefused`.
  Run: `ctest_pkg mobile_manipulator_mpc 'Scene|World'` and `ctest_pkg mobile_manipulator_campaign Session`: FAIL.
- [ ] **Step 2:** Implement. Given: World statics = every box as today (same order); routing `known_additions` = all
  scenario obstacles. Perceived: World statics and `known_additions` = only the known ones; the plant always gets every
  box, with the map-error offsets applied to its copy only; movers are withheld from World (the plant's ground-truth
  mover feed in `MujocoPlant::update_world` is skipped).
- [ ] **Step 3:** Tests pass; mpc, campaign, tools suites; navigation's tests (the ROS side must tolerate the `known`
  key; `tools/test_run_nav_scenario.py`) and `tools/test_check_site_plans.py`; `check_reference_logs.py` EQUAL x3.
- [ ] **Step 4:** Commit; comparability-log line in results.md (generated routes in the given condition now see
  scenario obstacles in the base band).

### Task 2: Perception package, map-frame points, self-filter and map subtraction

**Files:**
- Create: `mobile_manipulator_perception/` (`package.xml`, `CMakeLists.txt`), `types.hpp`, `self_filter.{hpp,cpp}`,
  `map_subtraction.{hpp,cpp}`, `test/test_self_filter.cpp`, `test/test_map_subtraction.cpp`
- Create: `mobile_manipulator_campaign/test/test_perception_frames.cpp` (plant fixtures)

**Interfaces:**
- Produces (namespace `mobile_manipulator_perception`):
  ```cpp
  struct PerceptionConfig {
    double voxel_m = 0.05, z_min_m = 0.05, z_max_m = 2.2, range_m = 6.0;
    double self_tolerance_m = 0.03, map_tolerance_m = 0.06;
    double confirm_s = 2.0, gap_s = 1.0, decay_s = 10.0, latency_s = 0.1, route_period_s = 0.5;
    int max_boxes = 64;
  };
  struct ScanPoints {  // map frame
    std::vector<Eigen::Vector3d> points, origins;  // origins[i]: the sensor position of point i's batch
    std::vector<double> t;                          // point i's batch time
  };
  ScanPoints to_map_points(const mobile_manipulator_routing::LidarObservation & observation);
  class SelfFilter {
   public:
    SelfFilter(std::vector<mobile_manipulator_geometry::Primitive> primitives,
               std::shared_ptr<const mobile_manipulator_geometry::FootprintProjector> kinematics,
               std::array<std::string, 6> joint_names, double tolerance_m);
    // Removes points inside any primitive (and the panel box) posed at the point's batch configuration, grown by the
    // tolerance; returns the count removed. `observation` supplies each batch's RobotConfiguration.
    std::size_t apply(const mobile_manipulator_routing::LidarObservation & observation, ScanPoints & points) const;
  };
  class MapSubtraction {
   public:
    MapSubtraction(std::vector<mobile_manipulator_navigation::Box> known, double tolerance_m, double ground_z = 0.0);
    double distance(const Eigen::Vector3d & p) const;  // to the nearest known box surface or the ground
    std::size_t apply(ScanPoints & points) const;       // removes points with distance <= tolerance
  };
  ```
  `ScanPoints` keeps `points`, `origins`, `t` aligned after every removal. The values are initial (spec: "recorded
  with its reason"); `z_max_m` is set from `FootprintProjector::top_z` at the carry pose plus 0.3 m and recorded.

- [ ] **Step 1: Failing tests** (synthetic observations, no plant):
  `SelfFilter.DropsPointsOnThePanel` (points on the panel box's faces at the carry pose: all removed),
  `SelfFilter.KeepsAnObstacleInFrontOfThePanel` (a point 0.10 m beyond the panel face: kept),
  `SelfFilter.UsesEachBatchsConfiguration` (two batches with different shoulder_pan: each batch's panel points removed
  only by its own pose; a mutant that poses all batches at the last configuration fails),
  `MapSubtraction.DropsPointsOnKnownBoxesWithinTolerance`, `MapSubtraction.KeepsAPointJustBeyondTolerance`
  (0.061 m), `MapSubtraction.RespectsYaw`, `MapSubtraction.DropsGround`.
- [ ] **Step 2: Failing plant fixtures** (campaign test, the plant with `enable_lidar`, sweep mode):
  `PerceptionFrames.AKnownBoxLandsWhereItIs` (sensor translated, rotated, and moving: every return labelled with the
  box's geom lies within 0.06 m of its surface after `to_map_points`), `PerceptionFrames.NothingKnownSurvives`
  (the R4 scene, carry pose and a swinging arm: after self-filter and subtraction no remaining point is labelled
  Robot, Panel, Site or Ground; labels read only in the test), `PerceptionFrames.AnUnknownBoxSurvives` (≥ 90 % of its
  returns kept).
- [ ] **Step 3:** Implement; the package builds without ROS client libraries. Tests pass; campaign suite.
- [ ] **Step 4:** Commit.

### Task 3: Voxel layer, box export, route layer and the pipeline

**Files:**
- Create: `voxel_layer.{hpp,cpp}`, `box_export.{hpp,cpp}`, `route_layer.{hpp,cpp}`, `perception.{hpp,cpp}` and their
  tests in `mobile_manipulator_perception/test/`

**Interfaces:**
- Produces:
  ```cpp
  enum class VoxelState : std::uint8_t { Unobserved, Free, Candidate, Occupied };
  class VoxelLayer {
   public:
    explicit VoxelLayer(const PerceptionConfig & config);
    // Clears voxels along each origin->point ray (excluding the end voxel), marks end voxels of `occupied` hits.
    // std::invalid_argument when t is earlier than the last update's.
    void integrate(const ScanPoints & clearing, const ScanPoints & occupied, double t);
    VoxelState state(const Eigen::Vector3i & voxel) const;
    std::vector<Eigen::Vector3i> occupied() const;  // confirmed, sorted (x, y, z)
    std::uint64_t revision() const;                  // increments when the confirmed set changes
    void clear();
  };
  struct Aabb { Eigen::Vector3d lo, hi; };
  struct PerceivedBox { std::string name; Aabb box; };  // name "perceived/<id>"
  class BoxExport {
   public:
    explicit BoxExport(const PerceptionConfig & config);
    std::vector<PerceivedBox> update(const VoxelLayer & layer);  // stable ids while a box's voxels persist
  };
  // The observed layer for `grid`: Occupied where a confirmed voxel lies in the base band [0.02, 0.60] m (the band of
  // routing_inputs' rasterize), Free elsewhere (unobserved stays Free for routing, as Nav2 treats unknown).
  std::vector<mobile_manipulator_routing::Cell> route_cells(const VoxelLayer & layer,
                                                           const mobile_manipulator_routing::GridSnapshot & grid);
  struct PerceptionUpdate {
    double t_scan_end = 0.0;
    std::vector<PerceivedBox> boxes;
    std::vector<Track> tracks;  // `Track` declared in types.hpp here with Task 8's fields; empty until Task 8
    std::optional<std::vector<mobile_manipulator_routing::Cell>> route;  // at most every route_period_s, on change
    std::size_t self_removed = 0, known_removed = 0, unexplained = 0;
    double compute_s = 0.0;  // wall time of update(), for the timing gate only (never feeds results)
  };
  class Perception {
   public:
    Perception(PerceptionConfig config, SelfFilter self, MapSubtraction known,
               std::shared_ptr<const mobile_manipulator_routing::GridSnapshot> route_grid);
    PerceptionUpdate update(const mobile_manipulator_routing::LidarObservation & observation);
    void reset();
  };
  ```
  Confirmation: a voxel hit in scans spanning ≥ `confirm_s` with no gap > `gap_s` becomes Occupied; an Occupied voxel
  not hit for `decay_s` or cleared by a ray returns to Free. Rays clear only through the range `range_m`; the builder
  may bound clearing further for the budget and records it. Only points within `[z_min_m, z_max_m]` and `range_m`
  are integrated.

- [ ] **Step 1: Failing tests.**
  `VoxelLayer.ConfirmsAfterConfirmS`, `VoxelLayer.GapToleratesAMissedScan` (one missed scan of 0.1 s: still
  confirming), `VoxelLayer.DecaysAfterDecayS`, `VoxelLayer.ClearsOnlyAlongRays` (a voxel no ray crosses stays
  Occupied), `VoxelLayer.ShadowedCellsStayUnobserved` (a voxel behind an occupied one is never Free),
  `VoxelLayer.RefusesOutOfOrderTimes`, `VoxelLayer.SimulationSpeedInvariant` (the same observations with different
  wall pacing give equal layers);
  `BoxExport.MergesAWallIntoFewBoxes` (a 2 m × 0.2 m × 1 m wall of voxels → ≤ 3 boxes),
  `BoxExport.BoxesContainEveryConfirmedVoxel`, `BoxExport.NamesAreStableWhileTheVoxelsStay`,
  `BoxExport.CapNeverDropsOccupiedSpace` (200 scattered voxels with `max_boxes` 16: ≤ 16 boxes and every voxel inside
  one);
  `RouteLayer.OnlyTheBaseBandBlocks` (an overhead voxel at 1.25 m leaves the cell Free),
  `RouteLayer.PointsOutsideTheMapAreIgnored`;
  `Perception.UpdateIsDeterministic` (the same observation sequence twice: equal updates but `compute_s`),
  `Perception.RouteCellsAtMostEveryRoutePeriod`.
- [ ] **Step 2:** Implement; tests pass.
- [ ] **Step 3:** Commit.

### Task 4: Campaign wiring: the perceived feed, latency, route layer and logs

**Files:**
- Create: `mobile_manipulator_campaign/include/.../perception_feed.hpp`, `src/perception_feed.cpp`,
  `test/test_perception_feed.cpp`
- Modify: `session.{hpp,cpp}`, `mujoco_plant.{hpp,cpp}`, `test/test_session.cpp`, the campaign `package.xml` and
  `CMakeLists.txt` (depend on `mobile_manipulator_perception`)

**Interfaces:**
- Consumes: Task 1's `World` inputs and condition; Task 3's `Perception`, `PerceptionUpdate`.
- Produces:
  ```cpp
  class PerceptionFeed {
   public:
    explicit PerceptionFeed(double latency_s);
    void push(mobile_manipulator_perception::PerceptionUpdate update);  // in scan order
    // Applies every update with t_scan_end + latency <= t: set_perceived (boxes as ObstacleBox), and from Task 9 the
    // tracks. Returns the route cells that became due (the latest), if any.
    std::optional<std::vector<mobile_manipulator_routing::Cell>> apply(mobile_manipulator_mpc::World & world, double t);
    void reset();
  };
  ```
- Session (perceived condition only): owns `Perception` and `PerceptionFeed`; each drained observation goes to
  `Perception::update`, then to the feed; `MujocoPlant::update_world` calls `feed.apply`. Due route cells rebuild the
  routing grid (`GridSnapshot(width, height, resolution, origin, known, observed, inflation, revision + 1)`), the
  checker and the planner; the executing route's remaining poses are checked with `FootprintChecker::motion` and a
  blocked route calls `goal_manager_->request_replan()`. In synthetic or route-less runs the route step is skipped.
- Logs (perceived only): state header `"perception": {"ms": compute_ms, "boxes": n, "tracks": n, "unexplained": n}`
  on scans; event `"route_invalidated"`; summary `"perception"` block with the counts and the per-scan time p50/p99.

- [ ] **Step 1: Failing tests.**
  `PerceptionFeed.AppliesOnlyAfterTheLatency`, `PerceptionFeed.ReplacesThePerceivedSet`;
  `Session.PerceivedBoxReachesB5AfterConfirmationAndLatency` (perceived `v2_gate_right_swing_nav`: `perceived/*`
  boxes appear in the stepper's `world().statics()` and none before confirm_s + latency after the shelf's first
  return), `Session.GivenConditionNeverRunsPerception` (no `"perception"` field in any frame),
  `Session.RouteThroughANewObstacleIsReplanned` (perceived, generated routes, the shelf on the first route: a
  `route_invalidated` event and a new route that avoids it), `Session.NoPerceivedBoxFromTheRobotWhileTheArmSwings`
  (open yard, a scripted fast pan sweep: no perceived box intersects the robot's primitives),
  `Session.PerceptionPersistsAcrossGoalsAndClearsOnReset`.
- [ ] **Step 2:** Implement; tests pass; campaign and tools suites; `check_reference_logs.py` EQUAL x3.
- [ ] **Step 3:** Commit.

### Task 5: Checkpoint 1: unknown statics on the ensembles

**Files:**
- Create: `mobile_manipulator_campaign/include/.../perception_metrics.hpp`, `src/perception_metrics.cpp`,
  `test/test_perception_metrics.cpp`; `tools/plant/perception_stats.py`, `tools/plant/test_perception_stats.py`
- Modify: `session.cpp` (summary metrics), `docs/experiments/perception/results.md`

**Interfaces:**
- Produces (validation side, may read labels and plant truth):
  `PerceptionAudit` with `void on_scan(const AdaptedScan & scan, const std::vector<PerceivedBox> & applied,
  const mobile_manipulator_plant::GroundTruth & truth)`; summary fields `phantom_boxes` (perceived boxes intersecting a known box grown by
  0.1 m or the robot's primitives), `first_return_t` and `first_export_t` per unknown obstacle (detection delay).
- `perception_stats.py table --given DIR --perceived DIR` prints per cell: reached, contacts, stalls/holds, detection
  delay median, phantom boxes, B5's dropped pairs (from the diagnostics frames; added there if absent), perception ms
  p99; `--fisher` runs `compare_variants` per set.

- [ ] **Step 1:** Failing tests: `PerceptionAudit.CountsABoxOnAKnownWallAsPhantom`,
  `PerceptionAudit.DetectionDelayIsExportMinusFirstReturn`; `test_table_marks_a_contact_run`,
  `test_p99_over_scans`. Implement; pass; commit.
- [ ] **Step 2:** Ensembles: `ensembles.sh perceived p1` for statics, beams, gaps, door. Compare with `base_given`
  (rerun `ensembles.sh given g1` on this code for the same sets if any given-path change was recorded in Tasks 1-4).
- [ ] **Step 3:** Gate (anti-goals 1, 2, 3, 5): 0 contact runs; door and gaps not worse (Fisher); `phantom_boxes` 0;
  reference logs EQUAL. Reported: reached per cell (the perceived condition's cost), detection delay, perception ms
  p99 (against 30 ms; a miss is recorded, the threads question raised, not a stop).
- [ ] **Step 4:** results.md section + problem table; roadmap decision-log entry. **Stop: checkpoint 1 with the
  user** (the cost per cell, any tuning of tolerances or confirmation, whether to continue).

### Task 6: The stop check and its qualification

**Files:**
- Create: `mobile_manipulator_mpc/include/mobile_manipulator_mpc/stop_check.hpp`, `src/stop_check.cpp`,
  `test/test_stop_check.cpp`
- Modify: `mobile_manipulator_plant/include/.../plant.hpp`, `src/plant.cpp`, `test/` (substep contacts)
- Create: `mobile_manipulator_campaign/test/test_stop_check_qualification.cpp`

**Interfaces:**
- Produces:
  ```cpp
  struct StopCheckConfig {
    double delay_s;               // command age + the arm command delay (from the active profile)
    double base_decel, yaw_decel;  // m/s^2, rad/s^2: the envelope's braking limits
    Eigen::Matrix<double, 6, 1> arm_decel;  // rad/s^2 per joint
    double margin_m = 0.01;        // the sweep must keep this clearance
    double step_s = 0.02;
  };
  struct StopCheckResult {
    bool ok = true, incident = false;  // incident: intrusion now, or no stopping room
    std::string reason, link, obstacle;
    double min_distance_m = 0.0, stop_time_s = 0.0;
  };
  class StopCheck {
   public:
    StopCheck(const CollisionModel & collision, StopCheckConfig config);
    // The command held for delay_s from x, then every axis braked at its limit to rest; each step checked with
    // collision.nearest(x_k, world.at(t_k, now)) (known, perceived and predicted movers/tracks).
    StopCheckResult check(const State & x, const Control & command, const Control & executed, const World & world,
                          double now) const;
  };
  StopCheckConfig stop_check_config(const MpcConfig & config);  // derived from the active profile
  ```
- Plant: `int Plant::substep_contacts() const` (physics substeps with a robot contact since reset).

- [ ] **Step 1: Failing unit tests:** `StopCheck.FreeSweepPasses`, `StopCheck.BrakingIntoABoxFails`,
  `StopCheck.PanelSweepIntoABeamFails` (base at rest, the arm's executed velocity carries the panel into an overhead
  beam: fails, `link` is the panel), `StopCheck.PresentIntrusionIsAnIncident`, `StopCheck.PredictsTracksOverTheSweep`
  (a track moving into the stopping path fails, a track moving away passes), `Plant.SubstepContactsSeeATransientTouch`.
- [ ] **Step 2:** Implement; pass.
- [ ] **Step 3: Qualification fixtures** (realistic plant, seeds 1-10): `StopCheckQualification.BaseBraking`
  (commands from 0.1 m/s to v_max then zero: the measured stopping distance ≤ the check's swept distance),
  `StopCheckQualification.TurnBraking`, `StopCheckQualification.ArmBraking` (each joint at its velocity limit).
  A failing fixture widens the derived bounds (`stop_check_config`), recorded with the measured values.
- [ ] **Step 4:** mpc (changed), plant, campaign suites; commit.

### Task 7: Checkpoint 2: the stop check on every command

**Files:**
- Modify: `session.{hpp,cpp}`, `plant_campaign.cpp`, `test/test_session.cpp`, results.md

**Interfaces:**
- Consumes: `StopCheck`, `SessionConfig::stop_check`, the stepper's `ClosedLoopOptions::command_guard`.
- Session: with `stop_check` on, `command_guard` runs `StopCheck::check` against the stepper's `world()` (every command
  and fallback path goes through the guard; a false result holds, as the hook does) and requests a re-plan on a
  failure with generated routes. Events `"stop_check"` (`reason`, `link`, `obstacle`, `min_distance_m`,
  `incident`); summary counts `stop_holds`, `stop_incidents`; `plant_campaign --stop-check`.

- [ ] **Step 1: Failing tests:** `Session.StopCheckOffLeavesLogsUnchanged` (fingerprint equal with the flag absent),
  `Session.StopCheckHoldsForABoxSeenLate` (perceived; a reserved mocap box placed 0.6 m ahead of the moving robot
  mid-run: a hold within one cycle of its export, no contact; `incident` set when the room is short),
  `Session.StopCheckRequestsAReplan`. Implement; pass; suites; reference logs EQUAL x3; commit.
- [ ] **Step 2:** Ensembles `given g_stop --stop-check` and `perceived p_stop --stop-check` on statics, beams, gaps,
  door. Gate: 0 contact runs; with the check on, the given condition's reached not worse than without (Fisher) — a
  check that blocks normal driving is a bug, not a cost. Reported: holds and incidents per cell.
- [ ] **Step 3:** results.md, roadmap entry. **Stop: checkpoint 2 with the user** (whether the check is on in the
  perceived condition from here on; recommended on).

### Task 8: Worker tracks and the moving/static split

**Files:**
- Create: `mobile_manipulator_perception/include/.../tracker.hpp`, `src/tracker.cpp`, `test/test_tracker.cpp`
- Modify: `perception.{hpp,cpp}`, `types.hpp`

**Interfaces:**
- Produces (`Track` already declared in Task 3; listed for its fields):
  ```cpp
  struct Track {
    std::string name;  // "track/<id>"
    Eigen::Vector3d center, size, velocity;
    double stamp = 0.0;
    bool coasting = false;  // no detection this scan
  };
  struct TrackerResult {
    std::vector<Track> tracks;                 // confirmed tracks, coasting included
    std::vector<std::string> ended;            // removed this scan
    std::vector<bool> static_points;           // per unexplained point: may enter the voxel layer
  };
  class Tracker {
   public:
    explicit Tracker(const PerceptionConfig & config);
    TrackerResult update(const ScanPoints & unexplained, double t);
    void reset();
  };
  ```
  `PerceptionConfig` gains the tracker's parameters with initial values the builder records: cluster distance, birth
  scans, association gate, minimum speed for a moving candidate, coast time (long enough for a panel occlusion,
  e.g. 1.5 s). Rules the tests pin: points of a confirmed track or of an unclassified candidate never enter the layer;
  a candidate that stays still for `confirm_s` becomes static evidence; a confirmed track that stops stays a track
  while it is associated.

- [ ] **Step 1: Failing tests:** `Tracker.CrossingWorkerBecomesATrack` (a 0.5 × 0.5 × 1.8 m point box at 0.8 m/s:
  one track, speed within 0.1 m/s after 1 s), `Tracker.CrossingWorkerNeverEntersTheLayer` (through `Perception`: no
  confirmed voxel on its path), `Tracker.StoppedWorkerStaysATrack`, `Tracker.StaticPalletBecomesStatic`,
  `Tracker.OccludedTrackCoasts` (no points for 1.0 s: still a track, coasting), `Tracker.EndedTrackIsListed`,
  `Tracker.IsDeterministic`. Implement; pass; commit.

### Task 9: Checkpoint 3: workers through the lidar

**Files:**
- Modify: `perception_feed.cpp` (tracks → `update_track`, ended → `remove_mover`), `perception_metrics.{hpp,cpp}`
  (track error, ghosts), `session.cpp`, tests, `perception_stats.py`, results.md

**Interfaces:**
- Produces: summary fields `track_position_error_m` and `track_velocity_error_mps` (mean, p95, matched within 1 m of a
  true mover, the velocity B5 uses), `worker_detection_delay_s`, `ghost_boxes` (perceived boxes intersecting any
  mover's true swept path), `ghost_holds` (holds whose deepest obstacle is such a box).

- [ ] **Step 1: Failing tests:** `PerceptionFeed.TracksBecomeMoversWithTheirVelocity`,
  `PerceptionFeed.EndedTracksAreRemoved`, `PerceptionAudit.GhostBoxOnAWorkersPath`,
  `Session.PerceivedWorkerReachesB5AsATrack` (`v2_worker_crossing_nav`: a `track/*` mover in `world()` and no
  ground-truth mover name). Implement; pass; suites; reference logs EQUAL x3; commit.
- [ ] **Step 2:** Ensembles `given g_workers` and `perceived p_workers` (stop check as ruled at checkpoint 2) on the
  workers set. Gate (anti-goals 2, 4, 5): 0 contact runs; `ghost_boxes` and `ghost_holds` 0. Reported: reached per
  cell against given, track errors, detection delay.
- [ ] **Step 3:** results.md, roadmap entry. **Stop: checkpoint 3 with the user.**

### Task 10: Checkpoint 4: map error, occlusion count, timing and the records

**Files:**
- Modify: `perception_metrics.{hpp,cpp}` (occlusion), tests, `perception_stats.py`, results.md
- Create: `docs/adr/0022-perceived-space-as-merged-voxel-boxes.md`
- Modify: `docs/roadmap.md` (step 6 from the design; the 2026-11-03 occlusion deferral note of commit 1d55a4f ported
  to step 6; decision-log entries; comparability log)

**Interfaces:**
- Produces: `bool in_panel_shadow(const Eigen::Vector3d & sensor, const Eigen::Isometry3d & panel_pose,
  const Eigen::Vector3d & panel_size, const Eigen::Vector3d & point)` (the segment sensor→point crosses the panel box
  before the point); summary `occluded_scans` per true mover and unknown obstacle within `range_m` (any of its 8
  corners shadowed counts).

- [ ] **Step 1: Failing tests:** `Occlusion.PointBehindThePanelIsShadowed`, `Occlusion.PointBesideThePanelIsNot`,
  `Occlusion.PointBetweenSensorAndPanelIsNot`. Implement; pass; commit.
- [ ] **Step 2:** Map-error ensembles: `ensembles.sh perceived p_maperr --stop-check` (SETS=maperror) and the same
  with the check off; also given with the offsets (planners on the map position, no perception) as the reference
  curve. Reported, not gated: reached and contact runs per offset; where the curve leaves 0 contacts against the
  map tolerance (0.06 m).
- [ ] **Step 3:** Occlusion counts over every perceived ensemble of Tasks 5, 7, 9 (re-read from logs where possible).
  Timing: p99 of perception ms per scan over all perceived runs against 30 ms.
- [ ] **Step 4:** ADR 0022 (approach A against B, the single stop check, the known flag); roadmap; results.md
  summary with the RQ3 table (given vs perceived per set); thesis claim I-18 left PLANNED for the user to move.
- [ ] **Step 5:** All suites; reference logs EQUAL x3; a whole-branch review on Opus; fixes; commit.
  **Stop: checkpoint 4 with the user** (results, merge on the user's word).
