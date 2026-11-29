# Phase 5B fixes (the F2/B5 hand-over, the standstill, the late passage turn): implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or
> superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Get F2 + B5 through E3's gap cells, the R4 door and the low beam by fixing the hand-over between the two
layers: F2's plans that the skid-steer cannot drive (the standstill and the late turn, revised 2026-11-26), the shared
margin, and F2's late passage turn.

**Revision 2026-11-26 (the user agreed the root cause, docs/experiments/phase5b/root_cause.md):** Task 1's time index
and Task 2's floor and fork tooling are kept behind their switches (off); slice 1 is now "drivable F2 plans"
(Tasks 2-2c below, the spec's "Slice 1, revised"). Tasks 3-9 unchanged, except that Task 6 starts by re-measuring the
door turn on slice 1's plans.

**Architecture:** Three slices, each behind switches whose old values keep today's logs byte-identical, each judged on
perturbed-run ensembles against a fresh baseline (Task 0) and closed by a user checkpoint. Runtime code in C++
(`mobile_manipulator_mpc` B5, `mobile_manipulator_medium` F2 and its closed loop, `mobile_manipulator_campaign` the
session and forks), tools in Python (`tools/plant/`).

**Tech Stack:** C++17 + gtest (colcon, ctest) in the dev container; Python 3 + pytest; the MuJoCo plant's
`plant_campaign`; run logs read with `tools/plant/plant_stream.RunLog` and `tools/plant/medium_diag.py`.

**Spec:** [docs/superpowers/specs/2026-11-25-phase5b-fixes-design.md](../specs/2026-11-25-phase5b-fixes-design.md)

## Global Constraints

- Branch `phase5b-fixes`; never commit on main; one commit per task or fix; push/merge only on the user's word.
- Every new switch at its old value: every frame after the Hello byte-identical to main 8a12cd2 for the same
  arguments (`medium_diag.log_fingerprint` against Task 0's `reference_logs.json`). Defaults move only after a slice's
  gate passes and the user rules at its checkpoint.
- Every judgement on ensembles (realistic plant, seeds 1-20, lattice routes where the corpus uses them), never on
  single runs. Gap cells: `e3_gap_straight_1..4`, `e3_gap_turn_1..4` of
  `docs/experiments/execution-fixes/corpus_e3_tight.json` (160 runs); door: `corpus_door.json` (60); beam: the
  `v2_low_beam_123_nav` cell of `corpus_diag.json` (20).
- B5's safety stays: its 0.05 m arm/panel and 0.12 m base margins, its slack gate, E1's limits. No new contacts.
- The 2.5 Hz Mac profile (`medium.yaml`) is the judged profile; `medium_5hz.yaml` must still load and run.
- Builds: `MAKEFLAGS=-j3 colcon build --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo`.
  Container `mm-motion-planning-ma-robot-sim-1`; helpers recreated in the session scratchpad (not the repo):
  `cbuild PKG...`, `ctest_pkg PKG REGEX`, `cpytest FILE` (as in the medium-diagnosis plan).
- Host: long runs under `caffeinate -i`, checked against `pmset -g log`; no Unity Play during timed runs; a new output
  directory per changed setting under `experiment_runs/phase5b/`.
- After each task: commit, a subagent review (prompt, review and response in `docs/reviews/phase5b-fixes/`, git-ignored,
  never committed or cited), the user's self-contained review prompt saved there; ledger
  `.superpowers/sdd/2026-11-25-phase5b-fixes/progress.md`.
- Records: results in `docs/experiments/phase5b/results.md` with a problem/cause/resolution table per task; a roadmap
  decision-log entry per slice; ADR 0021 for the hand-over contract.

**Correction against the spec (my call, Task 1):** the spec's slice 1 formula `min(speed_at_time, max(speed_at(s),
v_breakaway))` slows a robot that runs *ahead* of the plan's clock to the plan's earlier (slower) speed, which its own
intent ("lift a start from rest up to the breakaway, never more than F2 planned at that place") does not ask for. The
plan uses `max(speed_at(s), min(speed_at_time(tau), v_breakaway))`: the arc speed as today, lifted by the time index to
at most the breakaway. Task 1 updates the spec line.

## Review Focus

1. **A plan older than its own samples** (a long `stale_reused` run, age beyond the last sample's `t`): the time lookup
   takes the last sample's speed (as `speed_at` beyond the samples), never extrapolates. Test in Task 1
   (`SpeedAtTimeBeyondTheSamplesTakesTheLast`).
2. **An in-place turn plan** (every sample at one `s`, translational speed 0): the lift is `min(speed_at_time, ...)`, so
   it stays 0; the base is never pushed forward during a planned turn on the spot. Test in Task 1
   (`TimeIndexDoesNotLiftAnInPlaceTurn`).
3. **A plan from the ROS node without times** (an old bag or publisher with `t` all 0): `MediumReference` rejects
   decreasing sample times only when the switch is `time`; with `arc` it accepts them. Test in Task 1
   (`ArcIndexAcceptsSamplesWithoutTimes`).
4. **Two passages in one horizon, or a passage whose conflict never leaves the horizon** (the goal inside the room):
   the passage ends only when its conflict is behind the robot; a second conflict starts its own onset (one full
   multistart each). Test in Task 6 (`SecondPassageGetsItsOwnOnset`).
5. **`plan_extra_arm_m` larger than a gap allows** (F2 infeasible at its own margin everywhere): `status` reads
   `infeasible` but `feasible_b5` can be true, and B5 keeps following; the logs carry both so the geometry-bound cells
   are visible. Test in Task 4 (`PlanInfeasibleAtItsMarginCanBeFeasibleForB5`).
6. **A goal behind the robot with sideways motion expensive** (the hallway overshoot and turnaround): the base must
   still settle within the goal tolerance; a turnaround that leaves a sideways residual is Task 2b's case. Test with
   Task 2b's fix.
7. **F2's cycle time with a stiff skid weight:** the SCP may need more iterations; the cycle p99 against Task 0's in
   Task 2c's gate, and `medium_5hz.yaml` still runs (Task 9's smoke run).
---

### Task 0: Today's numbers and the turn metric

**Files:**
- Create: `docs/experiments/phase5b/ensembles.sh` (modes `baseline` and `variant`), `docs/experiments/phase5b/results.md`,
  `docs/experiments/phase5b/reference_logs.json`
- Modify: `tools/plant/medium_diag.py` (subcommand `turn`), `tools/plant/test_medium_diag.py`

**Interfaces:**
- Produces: `medium_diag.door_turn(frames, plane_y=13.75) -> dict | None` with keys `t_cross`, `joint`, `change`,
  `exec_half_s`, `plans` (list of `{before_s, half_s, pose_diff}` for the plans made 5, 4, 3, 2, 1 s before
  `t_cross` that cross the plane); CLI `medium_diag.py turn --runs DIR [--out FILE]` printing the medians;
  `ensembles.sh baseline|variant NAME [--b5-config F] [--medium-config F]` writing `experiment_runs/phase5b/<NAME>/{gap,door,beam}`.

- [ ] **Step 1: Write the failing tests** in `test_medium_diag.py`, on synthetic frames (states kind 10, plans kind 11
  with 81 display samples of `[t, x, y, yaw, q0..q5]` in block 1):
  - `test_door_turn_measures_the_executed_half_turn`: a base crossing y 13.75 at t 20.0 with joint 3 ramping 0 -> 0.9
    rad linearly over t 17.0-19.0: `joint == 3`, `abs(exec_half_s - 2.0) < 0.05`.
  - `test_door_turn_reads_each_plans_own_turn_and_pose`: one plan at t 16.0 whose samples cross at plan t 4.0 and move
    joint 4 by 1.0 rad over plan t 3.0-3.6: its entry has `before_s == 4`, `abs(half_s - 0.7) < 0.11`,
    `pose_diff > 0.5` against the executed pose.
  - `test_door_turn_without_a_crossing_is_none`.
  Definitions (the spec's Slice 3 measurement): passage joint = largest executed change between `t_cross - 10` and
  `t_cross`; half time = first time the joint passes half its change; per plan the same on its own samples up to its
  crossing sample; `pose_diff` = largest joint difference between the plan's crossing pose and the executed pose at
  `t_cross`.
- [ ] **Step 2: Run** `cpytest tools/plant/test_medium_diag.py`. Expected: FAIL (no `door_turn`).
- [ ] **Step 3: Implement `door_turn` and the `turn` subcommand.** The 2026-11-25 recon script
  (`late_turn.py` in the brainstorm session's scratchpad, may be gone) is the reference; the definitions above rule.
- [ ] **Step 4: Run** the tests: PASS. Run `medium_diag.py turn --runs experiment_runs/medium-diag/door`: executed
  half-turn median 1.29 s on 58 runs (the recon's number), else find the difference before going on.
- [ ] **Step 5: Write `ensembles.sh`** after `diag_ensembles.sh` (same `plant_campaign.py run` arguments: realistic,
  `--kinds f2`, seeds 1-20, `--prediction --seed-detail`, the gap cells with `--tag m050`, door and beam with
  `--routes lattice`), passing `--b5-config`/`--medium-config` through in `variant` mode.
- [ ] **Step 6: Run** `caffeinate -i bash docs/experiments/phase5b/ensembles.sh baseline base_8a12cd2` on 8a12cd2's
  build (this branch has no code change yet). Then `medium_diag.py report` per set and `medium_diag.py turn` on the
  door set. Record in `results.md`: gap stalls by class (against the diagnosis' 74 of 160), door reached, beam reached,
  beam runs without a side swing (homotopy never `left`/`right`; 5 of 20 in the diagnosis), `fold_back` winning
  cycles, contacts, the executed half-turn median. Write `reference_logs.json` (fingerprints of 3 short reference runs,
  as `docs/experiments/medium-diagnosis/reference_logs.json`).
- [ ] **Step 7: Commit** `medium_diag.py`, its test, `docs/experiments/phase5b/`.

### Task 1: Slice 1 code: sample times and the time-indexed speed lift

**Files:**
- Modify: `ros2_ws/src/mobile_manipulator_interfaces/msg/MediumPlanSample.msg` (add `float64 t`, s from the plan's
  stamp), `mobile_manipulator_medium/include/mobile_manipulator_medium/planner.hpp` (`PlanSample::t`),
  `mobile_manipulator_medium/src/planner.cpp` (~349, fill `t` while sampling), `mobile_manipulator_medium/src/medium_horizon_node.cpp`
  (~248), `mobile_manipulator_medium/src/closed_loop.cpp` (~121, 146, 352),
  `mobile_manipulator_mpc/include/mobile_manipulator_mpc/medium_reference.hpp`, `src/medium_reference.cpp`,
  `src/medium_switch.cpp`, `include/.../formulation.hpp`, `src/formulation.cpp` (~611-628 and ~847-858),
  `src/wholebody_mpc_node.cpp` (~777-787), `config/wholebody_mpc.yaml`, the spec's slice 1 formula line
- Test: `mobile_manipulator_mpc/test/test_medium_reference.cpp`, `test_formulation.cpp`,
  `mobile_manipulator_medium/test/test_planner.cpp`, `test_closed_loop.cpp`

**Interfaces:**
- Produces: `MediumSample{s, x, y, yaw, speed, q, t}` (`t` last so existing brace-inits fail to compile only where a
  time must be supplied: update every construction site); `double MediumReference::speed_at_time(double tau) const`;
  `MpcConfig::medium_speed_index` (enum `MediumSpeedIndex { Arc, Time }`, yaml key `medium_speed_index: arc|time`,
  default `arc`); `Inputs::medium_age_s` (double, set by `MediumSwitch::update` as `now - stamp` of the followed plan);
  `PlanSample::t`.

- [ ] **Step 1: Write the failing tests:**
  - `MediumReference.SpeedAtTimeInterpolatesBetweenSamples` (samples at t 0, 0.5, 1.0 with speeds 0, 0.1, 0.2:
    `speed_at_time(0.75) == 0.15`).
  - `MediumReference.SpeedAtTimeBeyondTheSamplesTakesTheLast` (Review Focus 1).
  - `MediumReference.ArcIndexAcceptsSamplesWithoutTimes` / `TimeIndexRejectsDecreasingTimes` (Review Focus 3; the
    constructor takes the index; `std::invalid_argument`).
  - `Formulation.TimeIndexLiftsAStartFromRestToTheBreakaway`: a plan from rest (speed 0 at s 0, 0.3 m/s at t 1 s),
    age 0.2 s, `Time`: stage 1's progress reference speed `== min(plan speed at t 0.3, breakaway.linear_mps)` and
    `> 0.005`; with `Arc` it is the arc speed (the frozen value, asserted equal to today's).
  - `Formulation.TimeIndexNeverExceedsTheArcSpeedAboveTheBreakaway`: a robot behind a cruising plan (arc speed at
    its s 0.05, time speed 0.4): reference `== max(0.05, min(0.4, breakaway))`.
  - `Formulation.TimeIndexDoesNotLiftAnInPlaceTurn` (Review Focus 2).
  - `Formulation.ObjectiveAndBuildAgreeUnderTimeIndex`: the merit's progress term and the QP's progress reference
    use the same speeds (one helper for both lambdas).
  - `Planner.SampleTimesIncreaseAndMatchTheTrajectory`: `t` of the first sample 0, never decreasing over moving
    samples, the last within one `collision_dt` of the plan's time at its last sample.
- [ ] **Step 2: Run** `cbuild mobile_manipulator_interfaces mobile_manipulator_mpc mobile_manipulator_medium`, then
  `ctest_pkg mobile_manipulator_mpc "MediumReference|Formulation"`, `ctest_pkg mobile_manipulator_medium Planner`.
  Expected: build errors / FAIL on the new names.
- [ ] **Step 3: Implement.** One free function `double medium_progress_speed(const MediumReference &, double s,
  double tau, MediumSpeedIndex, double breakaway_mps)` used by both `Formulation::build` and `Formulation::objective`
  (`tau = medium_age_s + k * dt`); the formula is the plan's correction above. The planner's sample time comes from
  its trajectory's time at each arc-length sample (the planner already evaluates the trajectory at times when it
  samples). Update the spec's slice 1 formula line to the corrected one with a note.
- [ ] **Step 4: Run** the tests above plus the packages' full suites (`ctest_pkg mobile_manipulator_mpc .`,
  `ctest_pkg mobile_manipulator_medium .`, `ctest_pkg mobile_manipulator_campaign .`): PASS. Run Task 0's three
  reference runs with the default (`arc`): fingerprints equal.
- [ ] **Step 5: Commit.**

### Task 2: Close the first slice 1 (record, no code)

**Files:** Modify `docs/experiments/phase5b/results.md`, `docs/roadmap.md` (decision log).

- [ ] **Step 1:** results.md "Task 2": the forks (`forks_speed`, `forks_speed2`, `forks_skid` reports: control 0/19,
  time 10/19, floor 9/19, skid500 11/19, skid5000 15/19 reached) and the four ensembles (Task 0, `s1_time`,
  `s1_skid_only`, `s1_skid5000`: gap reached, standstills, contact runs, door, beam), the problem/cause/resolution
  table (the standstill read as a speed problem; the floor; the sideways plans; the contacts and hallway misses with
  skid 5000), and a pointer to root_cause.md. Roadmap entry: the time index built and left off; the root cause; the
  revised slice 1.
- [ ] **Step 2: Commit.**

### Task 2a: The contacts with skid 5000 (diagnose, then fix)

**Files:** per the finding; tests with the fix.

- [ ] **Step 1: Replay** `e3_gap_turn_3-…-s15` and `e3_gap_turn_4-…-s14` of `s1_skid_only` (their summary args, with
  `--diagnostics --row-trace`) from 3 s before the first contact: per B5 cycle the plan followed, B5's predicted
  panel-brace distance and rows (row trace), the executed command, the plant's distance; per F2 plan the panel's
  distance at its 0.16 s collision samples and between them (the display block every 0.1 s). Expected: one of (i) F2's
  samples miss the swept panel during a fast base turn, (ii) B5's rows do not hold the swing, (iii) the switch from the
  infeasible fallback starts B5 on a plan far from the state.
- [x] **Step 1 finding:** B5's arc-length reading of F2's turn on the spot (spec "Slice 1, revised"); user: B5
  follows F2's plan by time (option 1 of three).
- [ ] **Step 2: F2's time samples** (`mobile_manipulator_medium`: `MediumConfig::sample_dt`, key `sample_dt`, 0 off;
  `samples_of` also emits a sample when `time - t_last >= sample_dt`). Tests first:
  `Planner.SampleDtAddsSamplesInTime` (sample_dt 0.2: no two consecutive sample times more than 0.2 + 0.02 apart on a
  plan from rest; with 0 the samples equal today's, `Planner.SampleTimesIncreaseAndMatchTheTrajectory` unchanged),
  `MediumConfig` parses and refuses a negative value.
- [ ] **Step 3: B5's trajectory index** (`mobile_manipulator_mpc`): `MediumSpeedIndex::Trajectory` ("trajectory");
  `MediumReference::yaw_at_time(tau)` (shortest-turn interpolation in t), `posture_at_time(tau)`; `MpcConfig::
  medium_max_lead_m` (0.3, finite > 0); Formulation helpers `medium_yaw_ref(in, s, k)`, `medium_posture_ref(in, s, k)`,
  `lag_reference(in, goal_s, s, k)` used by build and objective alike (the arc values unless Trajectory);
  `medium_progress_speed` under Trajectory = `speed_at_time(tau)`. Tests first: `YawAtTimeTakesTheShortestTurn`,
  `PostureAtTimeInterpolates`, `MpcConfig.MediumSpeedIndexLoadsAndIsValidated` (trajectory, max lead),
  `MediumMode.TrajectoryIndexKeepsAnInPlaceTurnsTiming` (a fresh plan every 0.4 s that turns the base 0.6 rad over 4 s
  within 1 cm of arc, then drives: under arc the executed yaw rate in the first second is near B5's limit, under
  trajectory within 1.5x of the plan's), `MediumMode.TrajectoryIndexStartsTheBaseOnAPlanFromRest` (as Task 1's),
  and the lag reference never more than 0.3 m ahead. Fork key `b5_medium_speed_index=trajectory` accepted.
- [ ] **Step 4:** the two contact seeds with `medium_skid5000_dt.yaml` (skid 5000, sample_dt 0.2) and
  `b5_trajectory.yaml`: no contact; then the 19 standstill seeds and Task 2b's 9 seeds as whole runs (`--seed-list`),
  reported against `s1_skid_only`. Full suites, the reference logs EQUAL. **Commit** per step.

### Task 2b: The final approach and the door standstill with skid 5000 (diagnose, then fix)

**Files:** per the finding; tests with the fix.

- [ ] **Step 1: Read the logs** (no new runs): the 5 `r4_from_west` hallway misses of `s1_skid_only` (seeds 7, 8, 11,
  17, 18): the base's sideways offset from the lattice route along the run (where it builds up: the overshoot, the
  turnaround), the winning plan's cost terms and the other seeds at the end, the goal tolerance the session applies.
  And the door standstills with skid 5000 (`r4_from_east` s1 and s16 of `s1_skid_only`, s5 and s16 of `s1_skid5000`,
  all at about (7.7, 13.3), where Task 0's s18 stalls): the plans and cost terms at the stop, as root_cause.md did
  for the gap (Task 2 review I2).
- [ ] **Step 2: Candidates by the finding,** each as a medium-config variant from the start of the run (a fork would
  start after the offset has built up, and these runs have no fork point; Task 2 review I3): (a) a stronger route
  pull (`contour` 0.5 to 2 and 5 in `medium_skid5000.yaml` copies), so no residual builds up; (b) if the residual comes
  from the turnaround itself, a goal-approach move for a residual (back up, turn, drive); (c) for the door standstill,
  by its finding. Each candidate on the 5 hallway seeds and the 4 door-standstill seeds first (`plant_campaign.py run
  --seed-list`), then the door set (60) **and the gap set (160)**: reached gap runs cross 0.10-0.13 m off the route,
  which a stronger pull may undo (Task 2 review I4). Test-first for any code.
- [ ] **Step 3: Commit.**

### Task 2c: Slice 1 gate and checkpoint 1

**Files:** `docs/experiments/phase5b/medium_drivable.yaml` (medium.yaml with the chosen skid and Task 2b's setting),
results.md, roadmap.

- [ ] **Step 1: Ensembles** `ensembles.sh variant s1_drivable --medium-config docs/experiments/phase5b/medium_drivable.yaml`
  (plus Task 2a's B5 setting, if any, with `--b5-config`).
- [ ] **Step 2: Gate** (spec "Slice 1, revised"): gap stalls below 74/160 (Fisher p < 0.05), no new contacts (no
  contact run other than Task 0's `e3_gap_turn_4` s2, 1 tick; reported with ticks and the deepest plant clearance,
  Task 2 review I5), door not worse than 59/60 and no cell failing clearly more (`sets --against`), beam 20/20; F2's cycle
  p99 (summary `medium_solve_s`) against Task 0's; **time to goal** on the runs reached in both Task 0 and the
  variant (median ratio, and the last metre's time), reported for checkpoint 1 (Task 2a review I1: the trajectory
  reading took the 15 gap seeds reached with skid alone 1.28x longer, the base entering the goal tolerance at
  0.03 m/s instead of 0.06). The door turn (`medium_diag.py turn`) recorded for Task 6.
- [ ] **Step 3: Commit; stop for checkpoint 1:** the user rules the defaults. On "yes", the defaults in
  `medium.yaml` (and `wholebody_mpc.yaml` if Task 2a changed B5) in their own commit, the reference logs regenerated.

### Task 3: Slice 2's geometry check

**Files:**
- Create: `tools/plant/gap_geometry.py`, `tools/plant/test_gap_geometry.py`
- Modify: `docs/experiments/phase5b/results.md`

**Interfaces:**
- Produces: `gap_geometry.cell_room(cell, site_boxes, carried_widths) -> {pose: room_m}` (the narrowest free width
  across the passage minus the pose's carried width, at margin 0) and CLI `gap_geometry.py --corpus F --cells ...`
  printing, per cell and qualified pose, the room at 0.05 m and at 0.05 m + `extra` (default 0.02).

- [ ] **Step 1: Failing test** `test_room_of_a_gap_between_two_boxes`: two boxes 1.00 m apart, a pose 0.80 m wide:
  room 0.20 m, at margin 0.05 m per side 0.10 m, at 0.07 m 0.06 m.
- [ ] **Step 2-4:** run (FAIL), implement (boxes from the scenario's Hello/site model; carried widths from the
  qualified poses' panel and arm extents, `qualified_payload.json`), run (PASS).
- [ ] **Step 5:** Run on the eight gap cells; record which cells have no room at 0.07 m (geometry-bound: still run
  and reported, not tuned). **Commit.**

### Task 4: Slice 2 code: the planning margin and `feasible_b5`

**Files:**
- Modify: `mobile_manipulator_medium` (`problem.hpp/.cpp`: the collision rows' margin; `planner.hpp/.cpp`:
  `PlanOutput::feasible_b5`; `medium_config.cpp`; `config/medium.yaml`, `config/medium_5hz.yaml`;
  `closed_loop.cpp`; `medium_horizon_node.cpp`), `mobile_manipulator_interfaces/msg/MediumPlan.msg`
  (`bool feasible_b5`), `mobile_manipulator_mpc` (`medium_switch.cpp`, `formulation.hpp/.cpp` config,
  `wholebody_mpc_node.cpp`, `config/wholebody_mpc.yaml`), `mobile_manipulator_campaign/src/session.cpp` (plan frame
  field, fork key `plan_extra_arm_m`)
- Test: `test_problem.cpp`, `test_planner.cpp`, `test_closed_loop.cpp`, `mobile_manipulator_mpc/test/test_controller.cpp`
  (MediumSwitch tests live there or in a new `test_medium_switch.cpp`), `test_session.cpp`

**Interfaces:**
- Produces: `MediumConfig::plan_extra_arm_m` (yaml `margins.plan_extra_arm`, default 0.0 = today); the collision
  rows use `arm_margin_m + plan_extra_arm_m`, every other use of `arm_margin_m` (`tight_speed_scale`'s schedule,
  `comfort_scale`'s `full` at problem.cpp ~238, the waiting test) unchanged; `PlanOutput::feasible_b5` (bool: the
  published solution's collision distances all >= B5's margins minus `slack_feasible_m`);
  `MpcConfig::medium_feasibility` (`status` default | `b5`); `MediumSwitch::set_plan(..., std::optional<bool> feasible)`
  receives `feasible_b5` instead of the status-derived value when `b5` (stale_reused still nullopt). The run log's
  plan frame header gets `feasible_b5` only when `plan_extra_arm_m > 0`.

- [ ] **Step 1: Failing tests:**
  - `Problem.PlanningMarginWidensOnlyTheCollisionRows`: with extra 0.02, a sample at 0.06 m from an obstacle is a
    violated row; `comfort_scale` and the seeds' speed schedule equal to extra 0.
  - `Planner.PlanInfeasibleAtItsMarginCanBeFeasibleForB5` (Review Focus 5): a solution at 0.06 m with extra 0.02:
    `status == "infeasible"`, `feasible_b5 == true`.
  - `MediumSwitch.FeasibilityB5DecidesTheInfeasibleLimit`: plans `status` infeasible but `feasible_b5` true for 3 s
    with `medium_max_infeasible_s` 2.0: `b5` keeps following (`MediumFallback::None`), `status` falls back
    (`Infeasible`).
  - `Session.PlanFrameCarriesFeasibleB5OnlyWithExtra`.
- [ ] **Step 2: Run** (`cbuild ...`, `ctest_pkg` per package): FAIL.
- [ ] **Step 3: Implement** to the interfaces above.
- [ ] **Step 4: Run** the new tests and the four packages' full suites: PASS; reference fingerprints equal at the
  defaults.
- [ ] **Step 5: Commit.**

### Task 5: Slice 2 runs, gate, ADR and checkpoint 2

**Files:**
- Create: `docs/experiments/phase5b/medium_extra002.yaml` (`margins.plan_extra_arm: 0.02`),
  `docs/experiments/phase5b/b5_s2a.yaml` (slice 1's default + `medium_feasibility: b5`),
  `docs/experiments/phase5b/b5_s2c.yaml` (slice 1's default + `medium_max_infeasible_s: -1`),
  `docs/adr/0021-medium-b5-hand-over.md`
- Modify: `results.md`, `docs/roadmap.md`

- [ ] **Step 1: Ensembles** on slice 1's default: `variant s2a` (`--medium-config medium_extra002.yaml --b5-config
  b5_s2a.yaml`), `variant s2c` (`--b5-config b5_s2c.yaml`). If s2a's gap stalls are mostly F2 infeasible at
  0.07 m on cells Task 3 marks as having room, one more set at extra 0.01 m (`medium_extra001.yaml`).
- [ ] **Step 2: Gate** (revised 2026-11-26, user: Task 3 review I2, option a): on the six gap cells with room
  (0.60, 0.54, 0.48 m; 120 runs), stalls below slice 1's (5/120) by a one-sided Fisher exact test (p < 0.05,
  `scipy.stats.fisher_exact` on reached/stalled of 120), or, if that is out of reach, not worse there; the two
  0.42 m cells reported apart (stalls, `feasible_b5`, F2's kept clearance), not gated; no new contact run; door and
  beam not worse. Report per variant, per cell.
- [ ] **Step 3: ADR 0021** (the hand-over contract: B5 reads F2's speed by arc with the time lift; F2 plans with a
  wider collision margin than B5 enforces and reports `feasible_b5`; what B5 judges a plan by), roadmap entry,
  problem/cause/resolution table. **Commit.**
- [ ] **Step 4: Stop for checkpoint 2:** the user picks 2a, 2c or both and the extra; that default in its own commit
  (reference logs re-recorded).

### Task 6: Slice 3a: the passage and the posture class (revised 2026-11-27, spec "Slice 3, revised")

The first Tasks 6-9 (onset multistart, sticky pose, candidates (a)/(b)) are superseded by the spec's revision; the door
turn was re-measured by the F2 analysis (executed half-turn 1.78 s on `s1_traj`).

**Files:**
- Modify: `mobile_manipulator_medium`: `problem.hpp/.cpp` (`Passage`, `RouteTask::passage`, `schedule_speed`,
  `MediumProblem::passable`), `planner.hpp/.cpp` (`SeedStats::passable`, the label suffix, `PlanOutput::passage`),
  `medium_config.cpp` and `config/medium*.yaml` (`passage.commitment`, `passage.commit_m`); `mobile_manipulator_campaign/
  src/session.cpp` (the Plans header); `tools/plant/medium_diag.py` (the posture metric)
- Test: `test_problem.cpp`, `test_planner.cpp`, `test_medium_config` (in `test_problem.cpp`), `test_session.cpp`,
  `tools/plant/test_medium_diag.py`

**Interfaces:**
- Produces: `struct Passage { double s_start, s_end, s_narrowest; }` (route arc lengths); `RouteTask::passage`
  (`std::optional<Passage>`), set by `schedule_speed` only with `MediumConfig::passage_commitment`: the first stretch
  of its comfort-pose samples (`free_c`) below 0 from the start on, `s_narrowest` the least `free_c`;
  `bool MediumProblem::passable(const Joints & q, const RouteTask & task, const mmm::World & world, double now) const`:
  the base on the route at `s_narrowest`, offsets -0.10..0.10 m (0.02 m) sideways and -0.15..0.15 rad (0.05 rad) in
  heading, one `collision_.rows` call over the grid; true if some state's obstacle rows all keep `distance -
  b5_margin(row) >= 0` (true without a passage); `SeedStats::passable` (`std::optional<bool>`: the posture at the
  sample nearest `s_narrowest`, else the last sample); with a passage, the label gains `+pass` or `+blocked`;
  `PlanOutput::passage` (the task's); `MediumConfig::passage_commitment` (false), `commit_m` (1.0, > 0), yaml
  `passage: {commitment, commit_m}`. The Plans header gets `passage` ([s_start, s_end, s_narrowest]), `s0` and per
  seed row `passable` only with the switch.
- Consumes: `schedule_speed`'s comfort samples (problem.cpp ~254-277), `b5_margin`, `homotopy_label` (planner.cpp ~187).

- [ ] **Step 1: Failing tests:**
  - `Problem.PassageIsTheFirstComfortConflictAhead`: E3's braces (the `test_planner` 0.42 m world) on
    `straight_route(-2, 2)`, from x = -1.5: with the switch, `s_start < s_narrowest < s_end`, `s_narrowest` within
    0.1 m of the braces' centre (s = 2.0), `s_start` before 1.8; without the switch, no passage.
  - `Problem.FaceOnIsBlockedAndEdgeOnPassesTheGap` (0.54 m braces): `passable(pose("carry"))` false,
    `passable(pose("vertical_carry"))` true; no passage: true.
  - `Planner.SeedRowsCarryThePassabilityOnlyWithTheSwitch`: a cycle in front of the 0.54 m braces: every solved
    seed's `passable` set and its label ending `+pass`/`+blocked` with the switch; unset and today's labels without.
  - `MediumConfig.PassageKeysLoadOffByDefaultAndRefuseABadCommit`.
  - `Session.PlanFrameCarriesThePassageOnlyWithTheSwitch`.
  - `test_passable_before_the_passage`: `medium_diag.passage_posture(frames)` gives, per run, the winner's
    `passable` on the last cycle whose `s0` is before `s_start` (None without passage headers); `sets` reports the
    reached share split by it.
- [ ] **Step 2: Run:** FAIL.
- [ ] **Step 3: Implement** to the interfaces. Record the cost of `passable` per cycle (`medium_bench` on a gap cell,
  p99): the spec allows about 20 ms; a coarser grid or a cache per posture is the fix if it is over.
- [ ] **Step 4: Run** the new tests and the four suites: PASS; reference fingerprints EQUAL (switch off).
- [ ] **Step 5: Commit;** review prompt `task6-prompt.md`.

### Task 7: Slice 3b: the commitment rule, runs

**Files:** `planner.hpp/.cpp`, `test_planner.cpp`; `docs/experiments/phase5b/medium_s3b.yaml` (`passage.commitment:
true`); results.md.

**Interfaces:**
- Produces: in `MediumPlanner::plan`, with the switch: a solved seed is *committed* when its last sample's base is at
  or past `s_start - commit_m` and not past `s_end`; a feasible committed seed whose `passable` is false is not
  eligible while another feasible seed is (applied before the slowing/moving filter, planner.cpp ~584-603); the
  incumbent *blocked* (`passable` false with a passage) builds the pose seeds hold-first (`pose_seed(..., hold)`,
  today `waiting_` only, planner.cpp ~435) and adds every pose seed in turn (the rule at ~526-532 extended).
- Consumes: Task 6's `Passage`, `passable`, `SeedStats::passable`.

- [ ] **Step 1: Failing tests:**
  - `Planner.ACommittedBlockedPlanIsNotEligible`: two feasible solutions in front of the 0.54 m braces, the cheaper
    one ending within `commit_m` with a blocked posture: with the switch the other wins; without, the cheaper.
  - `Planner.ABlockedPlanThatCrossesThePassageIsJudgedByItsRows`: a plan that crosses the whole passage within the
    horizon is not filtered (its rows judge it).
  - `Planner.ABlockedIncumbentBuildsHoldFirstSeedsAndTriesThemAll`: every pose seed in the cycle's rows, each holding
    the base for its first samples.
- [ ] **Step 2-4:** run (FAIL), implement, run (PASS); the four suites; fingerprints EQUAL.
- [ ] **Step 5:** `ensembles.sh variant s3b --medium-config docs/experiments/phase5b/medium_s3b.yaml` (gap, door, beam;
  240 runs); `medium_diag.py sets --against s1_traj`, the posture split, the door turn (`medium_diag.py turn`), F2's
  cycle p99. Results, problem/cause/resolution rows. **Commit;** review prompt `task7-prompt.md`.

### Task 7b: Slice 3b revised: the Task 7 review fixes and the door's base dead end (spec "3b, revised")

**Files:** `planner.hpp/.cpp`, `problem.hpp/.cpp`, `test_planner.cpp`, `test_problem.cpp`; `tools/plant/medium_diag.py`
(the wedge metric), `test_medium_diag.py`; results.md.

**Interfaces:**
- Produces: `bool same_homotopy(const std::string & a, const std::string & b)` (labels equal without the `+pass`/
  `+blocked` suffix; the homotopy hysteresis uses it); `struct CommitmentCandidate { bool feasible; std::optional<bool>
  passable; bool committed; }` and `std::vector<bool> commitment_eligible(const std::vector<CommitmentCandidate> &)`
  (feasible and not blocked if any such; else feasible and not committed if any such; else feasible);
  `bool MediumProblem::base_wedged(const mmm::State & x, const RouteTask & task, const mmm::World & world, double now)
  const` (a base obstacle row within B5's base margin + 0.01 m and a heading more than 0.3 rad off the route's at
  `s_narrowest`); `passes()` returns false for a wedged last state; a blocked incumbent (`blocked_`) gets
  `waiting_iterations_`; the all-seeds trigger's seeds hold first from the next cycle (the same-cycle hold dropped
  after the bisection); `SeedStats::held`. Task 7b review: the uncommitted tier removed (dead code); a short plan the
  rule chose over a cheaper blocked one waits (`waits_under_commitment`).

- [ ] **Step 1: Failing tests:** `Planner.SameHomotopyIgnoresThePassageClass`, `Planner.CommitmentEligiblePrefersPassable
  ThenUncommitted`, `Problem.ASkewedBaseAtADoorPostIsWedged` (posts 1.05 m apart; aligned not wedged: a mutant without
  the heading condition fails), `Planner.ABlockedIncumbentTriesEveryPoseSeedHoldingFirst` asserting `held` per seed
  (a mutant building them with `waiting_` fails), `test_wedge_replaced_progress`.
- [ ] **Step 2-4:** run (FAIL), implement, run (PASS); the four suites; fingerprints EQUAL.
- [ ] **Step 5:** the six failing door seeds (s3b c1 s11, east s19, west s18, s20; s1_traj east s2, s7) as single
  runs; then `variant s3b2` on all three sets; results. **Commit;** review prompt `task7b-prompt.md`.

### Task 8 (only if Task 7 leaves the door's half-turn below about 3 s): Slice 3c, the lead term

**Files:** `problem.hpp/.cpp`, `planner.cpp`, `medium_config.cpp`, yaml (`passage.lead_s`, `weights.passage_lead`),
`test_problem.cpp`; `docs/experiments/phase5b/medium_s3c.yaml`.

- [ ] **Step 1: Failing tests** `Problem.LeadTermActsFromLeadSBeforeThePassage` (zero on samples before the window,
  nonzero inside, zero without a kept posture) and `Planner.TheKeptPostureIsTheWinningPassablePlans` (kept for the
  passage, cleared when the passage is behind).
- [ ] **Step 2-4:** run (FAIL), implement (the cost on the joint distance to the kept passable posture on the samples
  from `lead_s` before the passage's first sample; the kept posture = the winning passable plan's posture at the
  passage), run (PASS); fingerprints EQUAL.
- [ ] **Step 5:** door ensembles at `lead_s` 3.5 and one more value if the median is between; the comfort release at
  3 m as a compared variant only; then the chosen one on all three sets (`variant s3c`). **Commit;** review prompt.

### Task 9: Slice 3 gate, defaults and checkpoint 3

- [ ] **Step 1: Gate** (spec "Slice 3, revised"): gap, all eight cells, fewer stalls than slice 1's 31/160 (one-sided
  Fisher p < 0.05), per cell; the door's executed half-turn median about 3 s or more and reached not below 58/60; beam
  20/20 with swing-free passes and `fold_back` winning cycles not down; no new contact run; F2's cycle p99 within
  `solve_cap_s`; a 5-seed door smoke run with `medium_5hz.yaml` (the passage keys on) without a config or timing error.
  All at the session's iteration budget 30.
- [ ] **Step 2:** results, problem/cause/resolution table, roadmap entry, ADR 0021 amended (F2 commits to a passable
  posture before a passage). **Commit.** **Stop for checkpoint 3:** the user rules on the defaults (their own commit,
  references re-recorded), then the whole-branch review and, on the user's word, push/merge. Recorded for after 5B:
  the door's base against the frame post, reverse motion, the goal taper, plans riding the margin; then the F1/F3 spec.

### Task 10: the arrival step (spec "The arrival step", user 2026-11-28)

**Files:** `mobile_manipulator_medium` (`problem.hpp/.cpp`: the contour ramp, `target_speed`; `medium_config.cpp`; yaml),
`mobile_manipulator_mpc` (`formulation.hpp/.cpp`: `progress_speed_at`'s cap; the config loader; `wholebody_mpc.yaml`),
tests in `test_problem.cpp`, `test_formulation.cpp` / `test_controller.cpp`; `docs/experiments/phase5b/` variants.

**Interfaces:**
- `MediumWeights::goal_contour` (yaml `weights.goal_contour`, 0 = off): the contour weight is `contour + (goal_contour -
  contour) * goal_approach(goal_s, s)` when `goal_contour > contour`, else `contour`.
- `MediumConfig::goal_taper` and `MpcConfig::goal_taper` (`linear` default | `decel`), with `goal_taper_decel_share`
  (start 0.5 of the envelope's deceleration): the reference speed `max(breakaway, min(v_nom, sqrt(2 a d)))` for `decel`.

- [ ] **Step 1: Failing tests:** `Problem.GoalContourRampsInOverTheLastMetre` (the contour term's weight at 2 m, 0.5 m and
  at the goal), `Problem.GoalContourGradientPredictsTheMeritChange`, `Problem.DecelTaperIsAConstantDecelerationProfile`
  (sqrt(2 a d) above the floor, linear unchanged), the B5 counterpart for `progress_speed_at`, the config keys (off by
  default, bad values refused).
- [ ] **Step 2-4:** run (FAIL), implement, run (PASS); medium, mpc (it changes), campaign suites; fingerprints EQUAL.
- [ ] **Step 5:** door sets: Part 1 (goal_contour 20), Part 2 (decel), both; then gap and beam for the chosen one;
  results; **commit**; review prompt and subagent review.
- [ ] **Step 6:** the user rules on the defaults; their own commit, references re-recorded.

### Task 11: the passage side (spec "Slice 3, the passage side", user 2026-11-28)

**Files:** `mobile_manipulator_medium` (`planner.hpp/.cpp`: the side seed at a passage; `medium_config.cpp`, yaml: the
switch; the named poses in the qualified-pose file F2 loads), tests in `test_planner.cpp` / `test_problem.cpp`;
`tools/plant/medium_diag.py` (`door_turn`'s half-turn distance, `exec_half_m`) and its test; `docs/experiments/phase5b/`
variants; results.md.

- [ ] **Step 1:** the half-turn distance metric (medium_diag, test first); the c7d baseline in metres.
- [ ] **Step 2:** the inside side seed (a switch, default off; tests first: at a passage on a left turn only the left side
  seed, on a right turn only the right, without a passage both); door sets with the weak pull off and on.
- [ ] **Step 3 (if the bar is still missed or the door is short):** the named edge-on poses, then the fixed lead target.
- [ ] **Step 4:** the chosen setting on gap and beam (and the door's hallway goals); results, ledger; the user rules on
  the defaults.

### Task 12: the passage clearance (spec "Slice 3, the passage clearance", user 2026-11-28)

**Files:**
- `mobile_manipulator_medium`:
  - `problem.hpp/.cpp`: the term;
  - `planner.hpp/.cpp`: the retried seed and the origin seed carried through `previous`;
  - `medium_config.cpp` and the three shipped yaml files: the keys, off;
  - tests in `test_problem.cpp`, `test_planner.cpp`, and the config tests where the passage keys are tested.
- `tools/plant/medium_diag.py`: `passable_commit`, with its test.
- `tools/plant/panel_clearance.py` (new): forward kinematics from the plant's `robot.xml` and the site's `boxes.yaml`,
  with its test.
- `docs/experiments/phase5b/`: `medium_t12_*.yaml` and results.md.

**Interfaces:**
- **Config:**
  - `MediumWeights::passage_clearance` (yaml `weights.passage_clearance`, default 0 = off; refused unless finite >= 0);
  - `MediumConfig::passage_clearance_m` (yaml `passage.clearance_m`, default 0.10; refused unless above
    `arm_margin_m`);
  - `MediumConfig::retry_passable_seed` (yaml `passage.retry_passable_seed`, default false).
- **`MediumProblem::passage_clearance(const Trajectory &, const RouteTask &, const mmm::World &, double now) const`**
  returns `std::optional<PassageClearance>{double distance_m; int sample; mmm::State at; gradient}`, the least over
  the states that pass the passage (the spec's list, as built):
  - nullopt without a passage, with the robot past its end, or with nothing of it judged;
  - `sample` is -1 for the end posture placed beyond the plan's end.
  `cost_terms` gains `passage_clearance` only when the weight is > 0.
- **`medium_diag.passable_commit(frames, plane_y=DOOR_PLANE_Y)`** returns
  `{"first_m", "good_m", "lost": {"relaxed", "infeasible", "not_retried"}}`, in route metres to the last passage's
  narrowest point before the crossing (first_pass.py's definitions).
- **`panel_clearance.py`:** `crossing(frames, door)` returns the panel's least clearance to the door's boxes and its
  width across the door while the base crosses.

- [ ] **Step 1: The two diagnostics, tests first.**
  - `passable_commit` on synthetic Plans frames: first, good and each kind of loss.
  - `panel_clearance`:
    - `carry`'s panel extent matches `footprint_profiles.yaml` less its 0.02 m allowance (x -0.68..0.52,
      y ±0.60), and `vertical_carry`'s panel lies within the wheels' ±0.385 m;
    - at door B with the base centred, `vertical_carry` clears its jamb by 0.28 m and the executed blend by 0.059 m.
  - Run them on `c7d`. Expected: first 2.80 m, good 0.55 m, 146 lost. **Commit.**
- [ ] **Step 2: Failing tests for the term.**
  - `Problem.PassageClearanceIsOffWithoutTheWeightOrAPassage`.
  - `Problem.PassageClearancePricesTheEndPostureOverThePassage`, in a two-jamb door world: the blend pays,
    `vertical_carry` at the target pays nothing.
  - `Problem.PassageClearanceUsesThePlansOwnSamplesWithinThePassage`.
  - `Problem.PassageClearanceIgnoresTheBaseRows`.
  - `Problem.PassageClearanceGradientPredictsTheMeritChange`.
  - `MediumConfig.PassageClearanceKeysLoadOffByDefault`, which also checks the refusals.
- [ ] **Step 3: Failing tests for the retry.**
  - `Planner.TheLastPassableWinnersSeedIsRetriedWhileThePassageIsAhead`, including when `previous` carried it.
  - `Planner.TheRetriedSeedIsDroppedOnceThePassageIsBehind`.
- [ ] **Step 4: Implement, then the gates.** Run (FAIL), implement, run (PASS). Each test must fail against a mutant:
  - the base rows counted;
  - the end posture always used;
  - the seed never dropped;
  - the origin not carried.
  Then:
  - the medium, campaign and tools suites (mpc skipped: unchanged);
  - the reference fingerprints EQUAL x3, everything off.
  **Commit** (code).
- [ ] **Step 5: Door sets** (caffeinated), each against `c7d`, with the measures from the spec's "Measured" list:
  - first `t12_retry`, `t12_c10`, `t12_c15`;
  - then `t12_cf1` on the better of `t12_c10` and `t12_c15`.
  Results. **Commit.**
- [ ] **Step 6: Gap, beam and the review.**
  - Run the chosen setting on gap and beam, plus `gate_right_swing` x20 if `comfort_free` changed.
  - Results and the ledger; review prompt; subagent review.
  - The user rules on the defaults.


#### Task 12 (A): the per-passage target (user 2026-11-28)

**Files:**
- `problem.hpp/.cpp`: `RouteTask::passage_target_m`; `MediumProblem::passage_room(q, task, world, now)`; the term uses
  the task's target.
- `planner.hpp/.cpp`: `PlanOutput::passage_target`, set each cycle with the term on.
- `session.cpp`: logs `passage_target` when present.
- Tests in `test_problem.cpp` and `test_planner.cpp`; variant `docs/experiments/phase5b/medium_t12_rel.yaml` (the
  `t12_w0` settings).

- [ ] **Step 1: Failing tests, then the code.**
  - `Problem.PassageRoomIsTheArmAndPanelsLeastDistanceOverThePassage`: upright 0.18 m and blend 0.06 m at a 1.05 m
    door; none without a passage.
  - `Problem.PassageClearanceUsesTheTasksTarget`.
  - `Planner.ThePassageTargetIsTheBestPosesRoomCappedAtTheClearanceTarget`: the door keeps the cap; E3's 0.48 m gap
    gets the best room; no target with the term off.
  - Mutants: the target uncapped, never set, ignored by the term.
- [ ] **Step 2: Suites and commit.** Medium, campaign and tools suites; reference logs EQUAL x3. **Commit.**
- [ ] **Step 3: Runs.** `t12_rel` on door, gap and beam against `c7d`, with Task 12's measures plus the per-passage
  targets from the logs. Results; review prompt; subagent review. The user rules on the defaults.

### Task 13: the inside side rule (user 2026-11-29, option 1 after Task 12's analysis)

**Why.** Nearly every remaining failure of the early-turn settings has the arm panned to the outside of the route's turn
at the passage: `t12_rel` turn gaps 25/50 against 29/30 otherwise, R4 11/15 against 45/45. Outside-pan runs enter 0.2 m
wide and 0.4 rad under-turned, and the panel ends 0.033 m from the outside obstacle. The seed filter alone
(`t12_in`) halves the outside pans but does not remove them.

**Built:** `passage.inside_side_rule` (off by default). At a passage after a turn, a feasible plan whose pan leaves
`kPanSideRad` to the outside is not eligible while another feasible plan is (`outside_pan`, `side_eligible`). It is
applied before the commitment rule. `SeedStats::outside` is logged as the Plans header's `outside`, only when judged.

- [ ] **Step 1:** tests first (`Planner.OutsidePanIsThePanBeyondTheSideThresholdAwayFromTheTurn`,
  `Planner.SideEligibleDropsOutsidePlansWhileAnotherFeasibleOneIsNot`,
  `Planner.AtAPassageAfterATurnNoOutsidePlanIsPublishedWhileAnotherIsFeasible`,
  `MediumConfig.InsideSideRuleLoadsOffByDefault`), code, mutants, suites, reference logs EQUAL. **Commit.**
- [ ] **Step 2:** `t12_rule` and `t12_rule_in` on door and gap; the better one on beam. Results; review; the user
  rules on the defaults.
