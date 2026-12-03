# Passage approach, slice 1 (the legs through a given passage) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task, in the session (user, 2026-12-03: Opus, no reviewer subagents). Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** With R4's door given by hand, the plant's router plans its route as legs through an approach pose and an
exit pose on the door's axis, and the door set shows whether that removes the door stops.

**Architecture:** Pure geometry in a new `approach` unit of `mobile_manipulator_routing`; `Search` runs its existing
search as a reusable leg, then, with the switch on, the legs through the poses, and falls back to the first pass's
route on any failure. The campaign passes the setting, records the outcome per route, and gets an offline tool that
re-plans recorded requests.

**Tech Stack:** C++17, the Smac Lattice port (`mobile_manipulator_routing/smac`), GoogleTest, nlohmann/json; Python 3
tools under `tools/plant` with pytest.

**Spec:** `docs/superpowers/specs/2026-12-03-passage-approach-design.md` (approved by the user 2026-12-03). This plan
covers its slice 1 up to checkpoint 1; slice 2 (the detection) gets its own plan after the checkpoint.

## Global Constraints

- Branch `review-fixes`, worktree `.worktrees/review-fixes`. One commit per task; no commit on `main` or `perception`.
- With the switch off every result, log and fingerprint is byte-identical: `tools/plant/check_reference_logs.py`
  prints EQUAL for its three runs after every task that touches `mobile_manipulator_routing` or the campaign.
- No change to `smac/` (ADR 0019: an exact port), to `nav2_global_planning.yaml`, `dynamic_footprint.yaml`, F2 or B5.
- `session.cpp` carries uncommitted perception work on `perception`: touch only the lines Task 4 names.
- Defaults (spec, "My calls"): `narrow_width_m` 1.25, `run_in_m` 0.65, `run_in_steps_m` {0.55, 0.45}, `run_out_m`
  0.5, `run_out_steps_m` {0.25}, `detour_m` 1.0, `max_passages` 4, leg cap = 2 x the first pass's Smac iterations + 4,096.
- Test first, watch it fail. Build in the dev container with `--executor sequential`, check the build's exit code
  before running tests (a failed build leaves stale binaries), `touch` edited sources in the container first.
- Never commit: `ros2_ws/src/mobile_manipulator_campaign/src/route_probe.cpp` and its two CMake lines (the design
  spike; Task 5 deletes them), the `WORKSPACE` line of `tools/plant/plant_campaign.py`, anything under `docs/reviews/`.
- Every ensemble or timing run needs the user's word first. Never build while a set runs.
- After each task: commit, save a review prompt to `docs/reviews/review-fixes/slice1-taskN-prompt.md` (git-ignored),
  and wait: the user's own agent reviews from it (user, 2026-12-03; no reviewer subagents). Fix its Critical and
  Important findings test-first, write `slice1-taskN-response.md`, then start the next task.
- Suites per task: routing always; campaign when the campaign changed; mpc and medium only at the final check.

## Review Focus

1. A request whose start is already beside or inside the door (a re-plan after a hold at the door mouth): the route
   of today, never a failed search. Test in Task 3 (`StartInsideTheRunInKeepsTheFirstPass`).
2. A passage crossed in the other direction (leaving the room): entry and far side swap, the approach pose is inside
   the room. Tests in Task 1 (`CrossingAgainstTheAxisSwapsEntryAndFarSide`) and Task 3 (`BothDirectionsAreApplied`).
3. A search cut into ticks, canceled or made stale between two legs: the same result as uncut, and Canceled or Stale
   reported as today. Tests in Task 3 (`SlicingDoesNotChangeTheLegs`, `CancelBetweenLegsIsCanceled`).
4. A goal within the run-out behind the door, or exactly on the exit pose: no zero-length leg, no in-place turn in
   the route. Test in Task 3 (`AGoalNearerThanTheExitPoseTakesItsPlace`).
5. An approach file that is malformed or names a passage far from any route: a clear error at start-up for the
   first, an untouched route for the second. Tests in Task 4 (`RejectsAMalformedApproachFile`) and Task 3
   (`ARouteThatCrossesNoPassageIsUnchanged`).

---

### Task 1: The approach geometry

**Files:**
- Create: `ros2_ws/src/mobile_manipulator_routing/include/mobile_manipulator_routing/approach.hpp`,
  `ros2_ws/src/mobile_manipulator_routing/src/approach.cpp`, `ros2_ws/src/mobile_manipulator_routing/test/test_approach.cpp`
- Modify: `ros2_ws/src/mobile_manipulator_routing/CMakeLists.txt` (the source into `routing`; `approach` into the
  test `foreach`)

**Interfaces (produces):**

```cpp
namespace mobile_manipulator_routing {
// A passage given by hand: the two points where its axis meets its two faces, and its free width. Undirected.
struct GivenPassage { Point2 a, b; double width_m = 0.0; };
// A passage as a route crosses it: `entry` and `far` on the axis, `yaw` from entry to far.
struct Passage { Point2 entry, far; double yaw = 0.0, width_m = 0.0; };
struct ApproachSettings {
  bool enabled = false;
  double narrow_width_m = 1.25, run_in_m = 0.65, run_out_m = 0.5, detour_m = 1.0;
  std::vector<double> run_in_steps_m{0.55, 0.45};
  int max_passages = 4;
  int leg_iterations = 0;  // a leg's Smac iteration cap; 0: twice the first pass's iterations + 4,096
  std::vector<GivenPassage> given_passages;
};
void validate(const ApproachSettings &);  // throws std::invalid_argument
double nearest_heading(double yaw, const std::vector<double> & lattice_headings);
Pose2 approach_pose(const Passage &, double run_in_m, const std::vector<double> & lattice_headings);
Pose2 exit_pose(const Passage &, double run_out_m, const std::vector<double> & lattice_headings);
// The given passages the route's polyline crosses (its gate: the segment of width_m through the axis' midpoint,
// normal to the axis), in route order, directed by the crossing; a passage crossed twice appears twice.
std::vector<Passage> crossed_passages(const std::vector<Pose2> & route, const std::vector<GivenPassage> & given);
// A pose repeated (within 1e-6 m) with another yaw (over 1e-3 rad), at index > first_free and < size-1-last_free.
bool turns_in_place(const std::vector<Pose2> & poses, bool allow_at_start, bool allow_at_end);
bool ends_at(const std::vector<Pose2> & poses, const Pose2 & pose);          // 1e-4 m and 1e-4 rad
bool straight_between(const std::vector<Pose2> & poses, const Pose2 & from, const Pose2 & to);  // 0.09 rad, 0.05 m
bool straight_up_to(const std::vector<Pose2> & poses, const Pose2 & from, const Pose2 & to);  // up to `to` only
bool same_crossings(const std::vector<Passage> &, const std::vector<Passage> &);  // middles 0.5 m, axes 0.5 rad
bool on_axis(const Pose2 & pose, const Passage &);                             // 0.09 rad, 0.05 m
double length_m(const std::vector<Pose2> & poses);
}
```

Poses keep their computed position (Smac reaches a goal pose itself: the spike's routes ended within 7e-7 m of it);
only the heading is set to the nearest lattice heading. This narrows the spec's "at a lattice state".

- [ ] **Step 1: Write the failing tests** in `test_approach.cpp`, with R4's numbers
  (`GivenPassage r4{{7.825, 13.60}, {7.825, 13.90}, 1.05}` and the 16 headings of `data/diff_5cm.json`):
  - `Approach.PosesForR4`: a route northwards through the gate gives one `Passage` with `entry` (7.825, 13.60), `far`
    (7.825, 13.90), `yaw` pi/2; `approach_pose(p, 0.65, h)` is (7.825, 12.95, pi/2); `exit_pose(p, 0.5, h)` is
    (7.825, 14.40, pi/2) (EXPECT_NEAR 1e-9).
  - `Approach.CrossingAgainstTheAxisSwapsEntryAndFarSide`: a route southwards gives `entry` (7.825, 13.90), `yaw`
    -pi/2, approach pose (7.825, 14.55, -pi/2).
  - `Approach.ARouteBesideTheGateCrossesNothing`: a polyline passing 0.6 m east of the axis, and one stopping
    0.1 m before the gate: empty.
  - `Approach.HeadingsSnapToTheLattice`: `nearest_heading(0.30, h)` is 0.4636476090008061; a passage on a slanted
    axis (yaw 0.25) gets poses with that heading.
  - `Approach.TurnsInPlace`: a pose repeated with another yaw in the middle is true; at index 0 it is false with
    `allow_at_start`, true without; the same for the end.
  - `Approach.EndsAtAndStraightBetween`: an end 0.02 m beside the pose is not `ends_at`; a polyline with one point
    0.06 m off the line, or one chord 0.1 rad off, is not `straight_between`.
  - `Approach.ValidateRejects`: a negative run-in, steps not strictly decreasing below `run_in_m`, `max_passages` 0, a negative `leg_iterations`,
    a given passage with `a == b` or `width_m <= 0` each throw `std::invalid_argument`.
- [ ] **Step 2: Build routing with tests and run `test_approach`.** Expected: does not compile (no `approach.hpp`).
- [ ] **Step 3: Implement `approach.cpp`** to the signatures above.
- [ ] **Step 4: Run `test_approach` and the routing suite.** Expected: `test_approach` passes; routing 7 of 7.
- [ ] **Step 5: Commit** ("Passage approach slice 1, Task 1: the approach geometry").

### Task 2: The search's single pass as a reusable leg (no behaviour change)

**Files:**
- Modify: `ros2_ws/src/mobile_manipulator_routing/src/search.cpp` (only)

**Interfaces (produces, internal to `search.cpp`):** a `struct Leg` holding what `Search::Impl` holds today for one
start-goal pair: the Smac begin/advance, the smoothed-then-raw swept validation, the refusal re-plans with their
marked costmap, blocking cells, `first_end` and retry count. `Leg(planner, start, goal)`;
`void advance(WorkBudget &, const std::function<bool()> & canceled)` consuming the budget it uses;
`SearchStatus status() const`; `const std::vector<Pose2> & poses() const`; `bool smoothed() const`;
`const std::string & reason() const`; `const SearchStatistics & statistics() const`. A new `Leg` always starts from
`planner->costmap` (the unmarked one). `Search::Impl` keeps the revision, cancel and zero-budget handling and runs one
`Leg` for the request.

- [ ] **Step 1: Run the routing suite and record the result** (the regression net: `test_search` covers slicing,
  outcomes, refusals, re-plans). Expected: 7 of 7.
- [ ] **Step 2: Move the single-pass logic into `Leg`;** `Search::Impl` delegates. No new behaviour, no new test.
- [ ] **Step 3: Run the routing suite, the campaign suite and `check_reference_logs.py`.** Expected: routing 7 of 7,
  campaign 21 of 21, EQUAL x3 (the lattice reference run `v2_room_r4_nav-lattice-s1` exercises the search).
- [ ] **Step 4: Commit** ("Passage approach slice 1, Task 2: the search's pass as a leg (no behaviour change)").

### Task 3: The legs through the poses

**Files:**
- Modify: `ros2_ws/src/mobile_manipulator_routing/include/mobile_manipulator_routing/search.hpp`,
  `ros2_ws/src/mobile_manipulator_routing/src/search.cpp`, `ros2_ws/src/mobile_manipulator_routing/test/test_search.cpp`

**Interfaces:**
- Consumes: Task 1's functions; Task 2's `Leg`.
- Produces:

```cpp
struct SearchConfiguration { /* as today */ ApproachSettings approach; };
struct PassageOutcome { Passage passage; bool applied = false, exit_pose = false; double run_in_m = 0.0; std::string reason; };
struct SearchStatistics { /* as today: the first pass and the legs summed */
  std::size_t first_pass_expansions = 0, first_pass_cell_tests = 0, legs = 0; };
struct SearchResult { /* as today */ std::vector<PassageOutcome> passages; };  // empty with the switch off
struct RoutePlanner { /* as today */ std::vector<double> headings; };  // the lattice file's heading_angles
```

`validate(SearchConfiguration)` calls `validate(approach)`. As built (2026-12-03, with the Task 3 review's changes): an exit pose steps
through `run_out_steps_m` ({0.25}; Task 4 review: not the far side itself) before it is dropped, at least 0.1 m before the goal and the next approach pose
(`PassageOutcome::run_out_m`); a turn in place counts within 1 m of route of a pose; a leg's set-up is charged 4,096
iterations of the call's budget; the joined route keeps `max_path_poses`. `PassageOutcome` lives in
`approach.hpp`, beside `ApproachPlan`, which holds the choices and the rules of items 3, 6 and 7 without a search or a
grid, so that they are tested on hand-made legs; `search.cpp`'s `Approach` does the work (sweeps, legs, budget).

**Behaviour** (spec, "Design"; in this order):
1. The first pass as today. Switch off, a status other than Found, a Stationary route, or
   `crossed_passages(first pass, given_passages)` empty: the first pass's result, `passages` empty, statistics as
   today plus `first_pass_*` equal to the totals.
2. More than `max_passages` crossings: the first pass's result, every outcome `applied` false, reason
   "more than max_passages".
3. A choice per passage: (run-in index, exit pose or not), first (`run_in_m`, with exit pose). The run-in index only
   grows and a dropped exit pose stays dropped, so the attempts are bounded. Without a search: a start inside the
   first passage's run-in (along the axis at most `run_in_m` before `entry` and not past `far`, beside it at most half
   the width) drops its approach pose (reason "start inside the run-in"), keeping the exit pose alone when
   `on_axis(start, passage)`; a goal less than `run_out_m` + 0.1 m past the last passage's `far` along the axis leaves no
   exit pose (Smac returns a one-pose route when start and goal share a cell); nor does a next passage whose `entry` is
   nearer to `far` than `run_out_m` + `run_in_m`.
4. Before a leg is searched: `FootprintChecker::pose_clear` of the approach and the exit pose on the validation
   grid, and a swept check of the straight segment between them (without an exit pose: up to `far`). An approach pose
   blocked: the next run-in. The exit pose blocked: without it. Reason "pose blocked".
5. Legs: start to approach 1, approach 1 to exit 1, exit 1 to approach 2, ..., to the goal; each a `Leg` with a cap of
   `leg_iterations` Smac iterations (0: 2 x the first pass's + 4,096), kept inside `Leg` over all its re-plans: it fails
   at exactly the cap, reason "leg over its cap", however the work is cut into calls (Task 2 review I1, I2). A leg
   between the same two poses is searched once per request (kept for the next attempt). Work is counted as the
   iterations Smac ran, not as its counter (which keeps the last search's value when a search ends in `begin`).
6. The first failing leg decides what is tried next, and the attempt starts again with the changed choice. A leg fails
   when it is not Found, does not `ends_at` its pose (every leg but the last), turns in place (but at the route's first
   and at the route's last pose), or breaks its straightness (approach to exit: `straight_between`; an exit pose alone:
   `straight_between` from the start; approach without exit: `straight_up_to` `far`). What it costs, in this order:
   - a turn in place at the leg's first pose: the passage that pose belongs to (its exit pose dropped; an approach
     pose: as the leg after it, below);
   - a leg to an approach pose: that passage's next run-in; none left: the passage dropped;
   - a leg to an exit pose: that exit pose dropped (an exit pose alone: the passage dropped);
   - the leg to the goal, or the leg after an approach pose without its exit: from an exit pose, that exit pose
     dropped; from an approach pose, that passage dropped.
   A dropped passage contributes no poses. All dropped: the first pass's route.
7. The joined route (legs concatenated, each joint pose once) replaces the first pass's when every leg is Found, at
   least one passage is applied, `length_m(joined) <= length_m(first pass) + detour_m x applied`, and
   `same_crossings(crossed_passages(joined), the first pass's list)`. Otherwise the first pass's route, whole, with the outcomes'
   reasons ("leg failed: ...", "detour", "another passage").
8. `resolved_goal`, `kind`, `length_m`, `smoothed` (all legs smoothed) describe the returned route; `reason` gains
   " ; approach applied at N of M passages" when M > 0.
9. Canceled and Stale at any point as today. The budget passed to `advance` is spent across the first pass and the
   legs in order; the result does not depend on how the work is cut into calls.

**Fixture** (in `test_search.cpp`): `door_room()` = `room(8.0, 6.0, {{0.0, 2.9, 3.45, 3.1}, {4.5, 2.9, 8.0, 3.1}})`:
a wall at y 2.9 to 3.1 with a 1.05 m door from x 3.45 to 4.5, axis x = 3.975; the test footprint is 0.6 x 0.5 m.
`door()` = `GivenPassage{{3.975, 2.9}, {3.975, 3.1}, 1.05}`; `approach_on()` = `configuration()` with
`approach.enabled` and `given_passages{door()}`.

- [ ] **Step 1: Write the failing tests** in `test_search.cpp`:
  - `Search.ApproachOffIsUnchanged`: `planner(door_room())` with and without `given_passages` set but `enabled`
    false, request (1.0, 1.0, 0) to (3.975, 5.0, pi/2): poses equal element for element; `passages` empty.
  - `Search.ARouteThatCrossesNoPassageIsUnchanged`: `approach_on()`, request (1.0, 1.0, 0) to (6.5, 1.5, 0): poses
    equal the switch-off result; `passages` empty.
  - `Search.TheApproachIsAppliedThroughTheDoor`: `approach_on()`, starts (1.0, 1.5, 0), (7.0, 1.5, pi) and
    (3.975, 0.8, pi/2), goal (3.975, 5.0, pi/2): Found; one outcome, `applied`, `run_in_m` 0.65; the route contains
    the poses (3.975, 2.25, pi/2) and (3.975, 3.6, pi/2) within 1e-4; every chord between them is within 0.09 rad of
    pi/2 and 0.05 m of x = 3.975; `turns_in_place(poses, true, true)` is false; `length_m` at most the switch-off
    length + 1.0; `statistics.legs` 3; `statistics.expansions > statistics.first_pass_expansions`.
  - `Search.BothDirectionsAreApplied`: start (3.975, 5.0, -pi/2), goal (1.0, 1.5, pi): applied, the approach pose
    (3.975, 3.75, -pi/2) and the exit pose (3.975, 2.4, -pi/2) on the route.
  - `Search.AGoalNearerThanTheExitPoseTakesItsPlace`: goal (3.975, 3.4, pi/2): applied, `exit_pose` false; the route ends at the goal;
    no pose with y above 3.4 + 1e-6; no in-place turn.
  - `Search.StartInsideTheRunInKeepsTheFirstPass`: start (3.6, 2.4, 0.8) (0.5 m before the entry, off the axis):
    Found; poses equal the switch-off result; the outcome not applied, reason "start inside the run-in".
  - `Search.ABlockedPoseFallsBackToAShorterRunIn`: `door_room()` with one extra box behind the 0.65 m pose on the
    axis, placed from the test footprint so that `pose_clear` fails for the 0.65 m pose and holds for the 0.45 m one
    (the test asserts both with a `FootprintChecker` before searching): applied with `run_in_m` 0.55 or 0.45.
  - `Search.ABlockedExitPoseKeepsTheApproach`: `approach.run_out_m = 2.5` in a room whose far wall is 2.9 m behind the
    door (the exit pose's footprint meets the room's wall), goal (3.975, 5.0, pi/2): applied, `exit_pose` false,
    `run_in_m` 0.65; the route contains (3.975, 2.25, pi/2) and is `straight_up_to` (3.975, 3.1).
  - `Search.ATurnAtTheExitPoseDropsIt`: goal (1.5, 3.7, pi) (beside the door, level with the exit pose): Found; no
    in-place turn inside the route; the outcome is applied without its exit pose, or dropped with a reason.
  - `Search.EveryApproachPoseBlockedKeepsTheFirstPass`: `approach.run_in_m = 2.8`, steps {2.75, 2.7} in `door_room()`
    (every approach pose meets the wall at y 0.1): Found, poses equal the switch-off result, the outcome not applied,
    reason "pose blocked".
  - `Search.ALegOverItsCapKeepsTheFirstPass`: `approach.leg_iterations = 1`: Found, poses equal the switch-off
    result, the outcome's reason "leg over its cap"; with budgets {1000000, 1, 7, 256} and `leg_iterations` one less
    than the first leg needs: identical results and statistics.
  - `Search.TwoDoorsInARowDropTheFirstExitPose`: a second wall 0.8 m behind the first, its door on the same axis: both
    passages applied, the first without its exit pose; no in-place turn inside the route.
  - `Search.SlicingDoesNotChangeTheLegs`: the applied case with budgets {1000000, 1, 7, 256} as in
    `SlicingDoesNotChangeTheResult`: identical poses and outcomes.
  - `Search.CancelBetweenLegsIsCanceled`: advance with budget {64, 524288} until `statistics.legs >= 1`, then
    `cancel()`: status Canceled.
  - `Search.RejectsMalformedConfiguration` gains: `approach.run_in_m = -1` throws.
- [ ] **Step 2: Build and run `test_search`.** Expected: does not compile (`approach`, `passages`), then, with the
  members added and no logic, the applied cases fail on `passages.size()`.
- [ ] **Step 3: Implement** the behaviour above in `Search::Impl`; `RoutePlanner` reads `headings` from the lattice
  file's `lattice_metadata.heading_angles`.
- [ ] **Step 4: Run the routing suite, the campaign suite and `check_reference_logs.py`.** Expected: routing 7 of 7,
  campaign 21 of 21, EQUAL x3.
- [ ] **Step 5: Commit** ("Passage approach slice 1, Task 3: the route as legs through the approach and exit pose").

### Task 4: The campaign's switch and the route record

**Files:**
- Modify: `ros2_ws/src/mobile_manipulator_campaign/src/plant_campaign.cpp` (the flag), `src/routing_inputs.cpp` and
  `include/mobile_manipulator_campaign/routing_inputs.hpp` (the file's reader), `include/.../goal_records.hpp` and
  `src/goal_records.cpp` (`RouteRecord`), `src/session.cpp` (three places: the routing metadata near the
  `connector_radius_cells` entry, the `RouteAccepted` details, the `RouteRecord` fill), `tools/plant/plant_campaign.py`
- Create: `docs/experiments/review-fixes/approach_r4.json`
- Test: `ros2_ws/src/mobile_manipulator_campaign/test/test_routing_inputs.cpp`, `test/test_generated_session.cpp`,
  `tools/plant/test_plant_campaign.py`

**Interfaces:**
- Consumes: `ApproachSettings`, `SearchResult::passages`.
- Produces:
  - `mobile_manipulator_routing::ApproachSettings load_approach_settings(const std::string & path)` in
    `routing_inputs.hpp`: a JSON object with any of `enabled`, `narrow_width_m`, `run_in_m`, `run_in_steps_m`,
    `run_out_m`, `run_out_steps_m`, `detour_m`, `max_passages`, `leg_iterations`, `given_passages` ([{"a": [x, y], "b": [x, y], "width_m": w}]); an
    unknown key or a wrong type throws `std::invalid_argument`; the result is validated.
  - `plant_campaign --route-approach FILE` sets `config.routing_search.approach`; without `--routes lattice` it throws.
  - `RouteRecord::approach` (`nlohmann::json`, null by default): with the switch on, an array of
    `{"entry": [x, y], "far": [x, y], "yaw": r, "width_m": w, "applied": b, "exit_pose": b, "run_in_m": r, "run_out_m": r,
    "reason": s}`. The Route
    frame's header gets the key `approach` only when it is not null; the `RouteAccepted` details likewise.
  - The summary's `routing` metadata gets `approach` (the settings) only when enabled, so the routing fingerprint of
    a switch-off build is unchanged and a switch-on set cannot resume into a switch-off one.
  - `plant_campaign.py run --route-approach FILE` (repository-relative) passes the flag to every run and needs
    `--tag` (as `--iteration-budget` does).
  - `approach_r4.json`: `{"enabled": true, "given_passages": [{"a": [7.825, 13.60], "b": [7.825, 13.90],
    "width_m": 1.05}]}`.

- [ ] **Step 1: Write the failing tests:**
  - `RoutingInputs.LoadsApproachSettings`: `approach_r4.json` gives `enabled`, one passage, the defaults elsewhere;
    `RoutingInputs.RejectsAMalformedApproachFile`: an unknown key, `"run_in_m": "x"`, and a passage without `b`
    each throw.
  - `GeneratedSession.ApproachOffLeavesTheRouteRecordAsItWas`: a lattice session on `v2_room_r4_nav` without the
    setting: the Route frame's header has no `approach` key and the summary's `routing` none.
  - `GeneratedSession.ApproachOnRecordsTheOutcome`: the same session with `load_approach_settings(approach_r4.json)`,
    driven to the first accepted route for the scenario's goal: the header's `approach` has one entry with
    `applied` true and `run_in_m` 0.65, and the adopted path contains (7.825, 12.95) within 1e-3.
  - `test_plant_campaign.py::test_route_approach_needs_a_tag_and_reaches_the_command`: `--route-approach` without
    `--tag` raises `ValueError`; with it the run's command holds `--route-approach` and the file's workspace path.
- [ ] **Step 2: Build the campaign with tests and run the three.** Expected: compile errors, then failures on the
  missing key.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run the campaign suite, `pytest tools/plant/test_plant_campaign.py` and `check_reference_logs.py`.**
  Expected: campaign 21 of 21 plus the new cases, pytest green, EQUAL x3.
- [ ] **Step 5: Commit** ("Passage approach slice 1, Task 4: the campaign's switch and the route record").

### Task 5: The offline gate on the recorded door requests

**Files:**
- Create: `ros2_ws/src/mobile_manipulator_campaign/src/route_requests.cpp` (replaces the spike's `route_probe.cpp`,
  which is deleted with its CMake lines), `tools/plant/route_approach_report.py`,
  `tools/plant/test_route_approach_report.py`, `docs/experiments/review-fixes/door_requests.json`,
  `docs/experiments/review-fixes/door_requests_extra.json`, `docs/experiments/review-fixes/results.md`
- Modify: `ros2_ws/src/mobile_manipulator_campaign/CMakeLists.txt`

**Interfaces:**
- `route_requests --scenario NAME --requests FILE [--route-approach FILE]`: plans every request of FILE
  (`{"description": ..., "requests": [{"set": s, "start": [x, y, yaw], "goal": [x, y, yaw]}, ...]}`) with the session's
  router settings (`load_routing_inputs`, as `Session` builds its planner; the scenario's own obstacles are not in the
  map) and the default tick budget, one planner for all in order, and prints one JSON object per request: `status`,
  `reason`, `smoothed`, `length_m`, `poses`, `passages` (`passage_records`), `expansions`, `cell_tests`,
  `first_pass_expansions`, `first_pass_cell_tests`, `legs`, `calls_ms` (wall time of each `advance`).
- `door_requests.json`: the 159 recorded requests to R4 (set = the corpus cell), copied from
  `experiment_runs/review_fixes/route_probe/door_cases_full.json` without the recorded routes.
- `door_requests_extra.json`: the same starts to four goals in R4 off the door's axis ((6.4, 15.2) facing west,
  (9.1, 15.2) east, (6.6, 15.9) north, (9.0, 14.7) south), and out of R4: from (7.825, 15.2) facing north, east and
  south, (6.4, 15.2) west and (9.1, 15.2) east, to C1's mouth (5.275, 12.65, north) and the hallway's two ends
  (3.5, 12.65) and (11.5, 12.65), each facing towards R4's door and away from it.
- Settings files beside `approach_r4.json`: `approach_r4_free.json` (`detour_m` 100: what the detour limit costs) and
  `approach_r4_short.json` (`run_in_m` 0.45, no steps: what a shorter run-in changes).
- `route_approach_report.py --requests FILE.json --off OFF.jsonl --on ON.jsonl [--gate]`: per set and in total: routes
  found with the approach off and on, the share applied, the run-ins and run-outs used, the reasons of the others, the
  polyline's heading error to the passage's axis at 0.6, 0.45 and 0.3 m before its middle (off and on: median, p90,
  maximum), turns in place inside the route (off and on) and within 1 m of route of the approach pose, the length
  against off (median, maximum), the search work against the first pass's (`expansions`, `cell_tests` apart: median,
  maximum; requests over the larger of three times the first pass's expansions and 4,096), the calls per request and
  their wall time (p99, maximum; off and on). With `--gate` it exits 1 unless: every request found with the approach off
  is found with it on; at least 95 % of those are applied; on the applied routes the heading error at 0.6, 0.45 and
  0.3 m is at most 0.09 rad, no turn in place lies within 1 m of route of the approach pose (but at the route's start),
  and none turns in place inside the route more often than off.

- [ ] **Step 1: Write the failing tests** `test_route_approach_report.py`, on hand-made results: the heading error of a
  straight and of a crooked route at each distance, in both directions through the passage; turns at the start, inside
  and near the approach pose; the gate's pass and each of its failures; a result count different from the request count
  raises `ValueError`.
- [ ] **Step 2: Run pytest.** Expected: FAIL (no module).
- [ ] **Step 3: Implement the report; write `route_requests.cpp`; create the request and settings files; delete the spike.**
- [ ] **Step 4: Run** `route_requests` on `door_requests.json` without and with `approach_r4.json` and the report with
  `--gate`; on `door_requests_extra.json` without and with each of the three settings files, and `door_requests.json`
  with `approach_r4_short.json` (seconds to a minute; no closed loop). Expected: without the file the 159 routes have the
  spec's heading error (0.48 rad median at 0.6 m); with it the gate passes. If it fails: stop, write the numbers to
  `results.md`, report to the user.
- [ ] **Step 5: Write `results.md`** (the tables, the reasons of every route not applied, the search work ratios, what the detour limit and
  a shorter run-in change) and the roadmap problem table's line. Run the campaign suite. Commit ("Passage approach slice 1, Task 5:
  the offline gate").

### Task 6: The door set and checkpoint 1

**Files:**
- Modify: `docs/experiments/review-fixes/results.md`, `docs/roadmap.md` (decision log entry at the checkpoint)

- [ ] **Step 1: Ask the user for the word to run** (60 runs, realistic plant; say the expected duration from the
  baseline set's wall time). Final check before it: all suites (routing, mpc, medium, plant, campaign) and
  `check_reference_logs.py`.
- [ ] **Step 2: Run** `python3 tools/plant/plant_campaign.py run --corpus docs/experiments/medium-diagnosis/corpus_door.json
  --mode realistic --seeds 20 --kinds f2 --routes lattice --route-approach docs/experiments/review-fixes/approach_r4.json
  --tag approach --out experiment_runs/review_fixes/door_approach` under `caffeinate -i`, nothing else running. Stop
  it early if the gate is already lost (3 failed runs, or 2 from the east).
- [ ] **Step 3: Report** against the baseline `experiment_runs/perception/base_given/door` (54 of 60 on `c1090a8`;
  the main tree, read only): goals reached per cell, contact runs, time to goal (median), per run the applied run-in
  (the Route frames' `approach`), the base's sideways error from x = 7.825 and its heading error at the door plane
  (from the State frames at the crossing of y = 13.75; median, p90, maximum), B5's holding cycles, and for every
  failed run where and why it stopped. Gate: at least 58 of 60, the east approach at least 19 of 20, no contact run.
- [ ] **Step 4: Commit the results and stop for checkpoint 1.** The user rules on: the run-in length; a closed-loop
  cell for the reverse trip; if the gate fails at every run-in, in-place turns inside a route. Then slice 2's plan.

## Self-review notes

- Spec coverage: first pass, given passages, approach and exit pose, pre-checks, legs and cap, the applied rule,
  start inside the run-in, never-worse fallbacks, the logged outcome, determinism (Tasks 1-4); the offline gate and
  the reported sets (Task 5); the door set and checkpoint 1 (Task 6). Left for slice 2: the detection, joining two
  passages on one axis (slice 1 has one given passage), the search-work gate (reported here, gated there).
- The contact gate counts contacts at the plant's 50 Hz samples and the plant has no arm-against-arm pairs (the
  plant review's two open findings, roadmap entry 2026-12-03): the same counting as the baseline, so the comparison
  holds; the report says so.
