# Whole-Route Posture Profile Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Plan the arm's posture along the whole route once, as a smooth profile `q(s)` with a speed cap, and have F2 follow it without pose seeds.

**Architecture:** A new unit in `mobile_manipulator_medium` builds the profile in two steps: a shortest-path search over candidate postures placed on the route, then a continuous smoothing solve. The planner owns the profile's lifecycle (route change, trouble, failure after three tries) and hands F2's problem a reference posture and a speed cap per arc length. Everything is behind `profile.enabled`; off keeps the run logs byte-identical.

**Tech Stack:** C++17, Eigen, the package's `MediumProblem` collision and torque models and its dense QP solver (daqp); gtest; Python tools with pytest.

**Spec:** `docs/superpowers/specs/2026-11-29-posture-profile-design.md`

**Starts after** Phase 5B is merged, on a new branch `posture-profile` off main.

## Global Constraints

- ROS-free framework packages; C++ for runtime code, Python for tools.
- Every behaviour change behind a switch whose off value keeps the run logs byte-identical (the three reference logs in `docs/experiments/phase5b/reference_logs.json` stay EQUAL after every task).
- Test-first; each new test is seen failing before its code; a mutant check per behaviour; one commit per task step that the plan names.
- Suites per task: medium, campaign, tools. The mpc suite only when that package changes; every suite at the final check.
- Builds and plant runs in the dev container. Touch changed sources inside the container before building (host edits can keep old timestamps there). Caffeinate builds and runs. Never overlap timed runs.
- Judgements on ensembles (20 seeds per cell), never single runs.
- A subagent review per task, on Opus.
- Start values from the spec: `ds` 0.2 m; side offsets 0 and ±0.1 m; trouble after 3 cycles; at most one recompute per second; a trouble window of 5 m; goal failure after 3 unhelpful recomputes.

## Review Focus

Inputs the spec implies and no task's happy path exercises; each has a test in the task named:

1. **A route shorter than one sample, or the robot already at the goal:** a one-layer profile equal to the measured posture, no cap (Task 3).
2. **A turn-in-place at the route's start** (`turn_first`: the heading changes while `s` does not advance): candidates are placed with the route's heading after the turn, and the first transition may need a standstill cap (Task 3).
3. **No candidate survives screening, or the measured posture is itself outside every joint range:** the builder refuses to construct with a clear error; a measured posture outside the candidates is still a valid start node (Tasks 1 and 3).
4. **A recompute while the robot is inside a tight passage:** the window starts at the measured base pose, and the profile keeps the passage's posture instead of swinging inside it (Task 6).
5. **A new goal while a profile is active:** the old profile is dropped at once; F2 follows carry until the new one exists (Task 6).

## File Structure

- `include/mobile_manipulator_medium/posture_candidates.hpp`, `src/posture_candidates.cpp`: the candidate list, generation, static screening.
- `include/mobile_manipulator_medium/posture_profile.hpp`, `src/posture_profile.cpp`: node pricing, the search, the smoothing, the `PostureProfile` value type.
- `problem.hpp/.cpp`: the reference posture and the speed cap in `RouteTask`, used by the comfort term and `target_speed`.
- `planner.hpp/.cpp`: lifecycle and triggers.
- `medium_config.cpp`, the three shipped yaml files: the `profile:` block, off.
- `mobile_manipulator_campaign/src/session.cpp`: the held-by-B5 report, the goal failure, the log frame.
- `tools/plant/plant_stream.py`, `tools/plant/medium_diag.py`: the Profile frame and two measures.
- Tests: `test/test_posture_candidates.cpp`, `test/test_posture_profile.cpp`, additions to `test_problem.cpp`, `test_planner.cpp`, `test_session.cpp`, `tools/plant/test_medium_diag.py`.

---

### Task 1: Candidates and static screening

**Files:**
- Create: `include/mobile_manipulator_medium/posture_candidates.hpp`, `src/posture_candidates.cpp`, `test/test_posture_candidates.cpp`
- Modify: `CMakeLists.txt` (the library's sources, the new test)

**Interfaces:**
- Produces:
  - `struct PostureCandidate { std::string name; Joints q; };`
  - `struct ScreeningLimits { Joints q_min, q_max; Joints torque_limits_nm; double self_clearance_m; double ground_clearance_m; };`
  - `bool passes_screening(const Joints & q, const ScreeningLimits &, const mmm::StaticTorque &, const mmm::CollisionModel &);`
  - `std::vector<PostureCandidate> qualified_candidates(const std::map<std::string, Joints> & poses);` (the six, by name)
  - `std::vector<PostureCandidate> generated_candidates(const std::vector<PostureCandidate> & anchors, int steps, const ScreeningLimits &, ...);` returns the anchors plus the screened in-betweens, named `<a>~<b>@<k>/<steps>`.

- [ ] **Step 1: Failing tests** in `test_posture_candidates.cpp`:
  - `Candidates.TheSixQualifiedPosesPassScreening`.
  - `Candidates.APoseBeyondAJointRangeFails`, `...BeyondATorqueLimitFails`, `...WithThePanelInTheBaseFails`, `...WithThePanelBelowTheGroundClearanceFails` (0.15 m, the qualification's `min_panel_ground_clearance_m`).
  - `Candidates.GeneratedSetHoldsTheAnchorsAndOnlyScreenedInBetweens`: with 4 steps between each anchor pair, every returned posture passes screening, the six anchors are present, and the carry-to-fold_back midpoint (panel through the arm) is absent.
  - `Candidates.GenerationIsDeterministic`: two calls give the same list in the same order.
- [ ] **Step 2: Run** `build/mobile_manipulator_medium/test_posture_candidates`. Expected: FAIL (undefined symbols until stubs, then assertion failures).
- [ ] **Step 3: Implement.** In-betweens are joint-space interpolations between each pair of anchors at `k/steps`; self clearance from the collision model's self rows at the posture; ground clearance from the panel's lowest point.
- [ ] **Step 4: Run.** Expected: PASS. Mutants: the torque check skipped; the self-clearance check skipped. Each fails a test.
- [ ] **Step 5: Suites, reference logs EQUAL x3, commit.**

### Task 2: Pricing a posture on the route

**Files:**
- Create: `include/mobile_manipulator_medium/posture_profile.hpp`, `src/posture_profile.cpp`, `test/test_posture_profile.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: `MediumProblem` (its collision model, `b5_margin`, `comfort()`), `mmm::Route`, `mmm::World`.
- Produces:
  - `struct ProfileConfig { double ds = 0.2; std::vector<double> side_offsets_m = {0.0, 0.1, -0.1}; double clearance_m = 0.15; double w_margin = 1000.0, w_clearance = 200.0, w_carry = 0.05, w_motion = 1.0, w_time = 1.0; double window_m = 5.0; };`
  - `struct NodeCost { double cost; double clearance_m; double offset_m; };`
  - `NodeCost price_node(const MediumProblem &, const ProfileConfig &, const mmm::Route &, double s, const Joints & q, double clearance_target_m, const mmm::World &, double now);`
  - `std::vector<double> clearance_targets(...)`: per sample, the smaller of `clearance_m` and the best candidate's clearance there.

- [ ] **Step 1: Failing tests** (door world and E3 gap world as in `test_problem.cpp`):
  - `Profile.NodeAtADoorPricesTheBlendAboveUpright`: upright keeps 0.18 m and pays no clearance; the blend pays.
  - `Profile.NodeInsideAMarginPaysTheMarginWeightButIsNotDropped`: carry at the door line has a finite, large cost.
  - `Profile.NodeUsesTheBestSideOffset`: in the 0.54 m gap the upright posture's clearance at ±0.1 m is larger than on the centreline, and `offset_m` reports it.
  - `Profile.ClearanceTargetIsCappedByTheBestCandidate`: 0.15 m at the door, below 0.10 m in the 0.48 m gap.
  - `Profile.NodeInFreeSpaceCostsOnlyTheCarryDistance`.
- [ ] **Step 2: Run.** Expected: FAIL.
- [ ] **Step 3: Implement.** One `collision rows` call per sample with every candidate at every offset. Arm and panel rows give the clearance; base rows count toward the margin shortfall only.
- [ ] **Step 4: Run.** Expected: PASS. Mutants: the offsets ignored; the base rows counted in the clearance. Each fails a test.
- [ ] **Step 5: Suites, reference logs, commit.**

### Task 3: The search

**Files:**
- Modify: `posture_profile.hpp/.cpp`, `test/test_posture_profile.cpp`

**Interfaces:**
- Consumes: Task 1's candidates, Task 2's `price_node` and `clearance_targets`.
- Produces:
  - `struct ProfileNode { double s; Joints q; double v_cap; double clearance_m; std::string candidate; };`
  - `std::vector<ProfileNode> search_profile(const MediumProblem &, const ProfileConfig &, const mmm::Route &, double s0, const mmm::State & measured, const std::vector<PostureCandidate> &, double v_ref, const mmm::World &, double now, std::optional<ProfileNode> end = std::nullopt);`
    - `end`: the fixed last node of a windowed recompute.
    - Throws `std::invalid_argument` with no candidates.

**The algorithm** (the signature and tests do not determine it):
- Layers at `s0, s0 + ds, ..., goal` (or the window's end). Layer 0 has one node, the measured posture.
- A transition from posture A at layer i to posture B at layer j > i takes `T = max_joint(|B - A| / qd_max)`.
  - It is allowed at full speed when `T <= (j - i) ds / v_ref`. Use the smallest such j.
  - It is also allowed in one step (j = i + 1) with a speed cap `v_cap = ds / T` on that step, at the price `w_time (T - ds / v_ref)`.
- The postures interpolated along a multi-step transition are priced with `price_node` at their layers.
- Staying at A costs nothing in motion. Motion costs `w_motion |B - A|^2`.
- Dynamic programming over (layer, candidate) keeps the cheapest predecessor; ties keep the lower candidate index.

- [ ] **Step 1: Failing tests:**
  - `Search.FreeRouteStaysAtCarry`.
  - `Search.TurnsUprightBeforeADoorAndBackAfter`: on a 6 m straight route through the door world, the sequence reaches an upright candidate at least `1.74 / 0.6 * v_ref` metres before the door line and returns to carry after it.
  - `Search.ASwingSpansAsManySamplesAsItsTimeNeeds`: at `v_ref` 0.24 m/s the carry-to-upright transition covers at least 4 samples.
  - `Search.AStandstillStartGetsASpeedCap`: with the robot 0.3 m before the door in carry, the first transition has `v_cap < v_ref`.
  - `Search.TheStartNodeIsTheMeasuredPosture`: a measured posture that is no candidate is the first node.
  - `Search.ARouteShorterThanOneSampleIsOneNode` (Review Focus 1).
  - `Search.ATurnInPlaceStartUsesTheHeadingAfterTheTurn` (Review Focus 2).
  - `Search.NoCandidatesThrows` (Review Focus 3).
  - `Search.AFixedEndNodeIsReached`: with `end` set, the last node equals it.
  - `Search.IsDeterministic`.
- [ ] **Step 2: Run.** Expected: FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run.** Expected: PASS. Mutants: single-step transitions only (the door test fails); the time price dropped (the standstill test fails); the interpolated postures unpriced.
- [ ] **Step 5: Suites, reference logs, commit.**

### Task 4: The smoothing and the profile value

**Files:**
- Modify: `posture_profile.hpp/.cpp`, `test/test_posture_profile.cpp`

**Interfaces:**
- Consumes: Task 3's node sequence.
- Produces:
  - `class PostureProfile { public: Joints q(double s) const; double v_cap(double s) const; double clearance(double s) const; double s_begin() const; double s_end() const; const std::vector<ProfileNode> & nodes() const; };`
    - `q` and `v_cap` interpolate linearly between nodes and clamp outside the range.
  - `PostureProfile smooth_profile(const MediumProblem &, const ProfileConfig &, const mmm::Route &, std::vector<ProfileNode> nodes, double v_ref, const mmm::World &, double now, DenseQpSolver &);`
  - `PostureProfile build_profile(...)`: search, then smooth.

**The smoothing problem:**
- Variables: the node postures except the first (and the last when it is fixed).
- Cost: second differences in `s` (weight `w_motion`), distance from carry (`w_carry`), the clearance hinge at each node's best offset (`w_clearance`, linearized from the collision rows), the margin shortfall (`w_margin`, slacked).
- Constraints: joint ranges; static torque rows as in F2; `|q_{i+1} - q_i| <= qd_max * ds / v_cap_i` per joint.
- Sequential convex steps with the package's dense QP solver, a trust region as in `solve_scp`, at most 10 iterations. The result is accepted only if its total cost is not above the search's.

- [ ] **Step 1: Failing tests:**
  - `Smooth.KeepsTheFirstNode` and `Smooth.KeepsAFixedEndNode`.
  - `Smooth.NeverCostsMoreThanTheSearchResult`.
  - `Smooth.RespectsTheJointSpeedAtTheSpeedCap` on every interval.
  - `Smooth.RespectsJointRangesAndTorque` at every node.
  - `Smooth.ReducesTheSecondDifferencesAtADoor` against the searched sequence.
  - `Profile.InterpolatesAndClamps`.
  - `Profile.BuildsWithinTheBudget`: a 15 m route in the door world under 0.5 s, a 5 m window under 0.1 s (wall time; skipped under sanitizers).
- [ ] **Step 2: Run.** Expected: FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run.** Expected: PASS. Record the two timings in the task's commit message. If a budget is missed, stop and report: the spec names the budget as a start value to confirm.
- [ ] **Step 5: Suites, reference logs, commit.**

### Task 5: F2 follows a profile

**Files:**
- Modify: `problem.hpp/.cpp`, `medium_config.cpp`, the three yaml files, `test/test_problem.cpp`

**Interfaces:**
- Consumes: `PostureProfile`.
- Produces:
  - `RouteTask::profile` (`const PostureProfile *`, null: none).
  - With a profile, the comfort term's target at a sample is `profile->q(s)` instead of `q_comfort_`, and `target_speed` returns the smaller of its value and `profile->v_cap(s)`.
  - yaml `profile: { enabled: false, candidates: qualified | generated, generated_steps: 4, ds: 0.2, clearance_m: 0.15, window_m: 5.0, trouble_cycles: 3, min_recompute_s: 1.0, max_recomputes: 3 }` loaded into `MediumConfig::profile`. With `enabled: true` the loader requires `seeds: [previous]` unless `profile.keep_seeds: true` (the development switch).

- [ ] **Step 1: Failing tests:**
  - `MediumConfig.ProfileKeysLoadOffByDefault`, including the refusals (unknown `candidates`, `ds <= 0`, seeds with the profile on and `keep_seeds` false).
  - `Problem.ComfortPullsTowardTheProfileWhereThereIsOne`: the comfort term is zero for a plan on the profile and positive for a plan at carry where the profile is upright.
  - `Problem.TargetSpeedIsCappedByTheProfile`.
  - `Problem.WithoutAProfileTheCostTermsAreUnchanged`: every cost term equal to today's on a fixed trajectory.
  - `Problem.ProfileComfortGradientPredictsTheMeritChange`.
- [ ] **Step 2: Run.** Expected: FAIL.
- [ ] **Step 3: Implement.** The profile path adds its own branch; the no-profile arithmetic is left untouched.
- [ ] **Step 4: Run.** Expected: PASS. Mutants: the target left at carry; the cap ignored.
- [ ] **Step 5: Suites, reference logs, commit.**

### Task 6: Lifecycle in the planner and the session

**Files:**
- Modify: `planner.hpp/.cpp`, `mobile_manipulator_campaign/src/session.cpp`, `tools/plant/plant_stream.py`, `test/test_planner.cpp`, `mobile_manipulator_campaign/test/test_session.cpp`, `tools/plant/test_plant_stream.py`

**Interfaces:**
- Consumes: `build_profile`, `MediumConfig::profile`.
- Produces:
  - `MediumPlanner::profile()` (`const PostureProfile *`), `MediumPlanner::report_held(bool held)` (the session calls it each cycle with B5's hold state), `PlanOutput::profile_id` (0: none), `PlanOutput::profile_failed_at_s` (`std::optional<double>`).
  - A log frame `PROFILE` (kind 14): header `{t, profile_id, route_id, reason, s_begin, ds, solve_s}`, one block of nodes `[q0..q5, v_cap, clearance]`. Written only with the profile on.

**Rules:**
- **Build** on `set_route` for a new goal, and for a route update whose polyline ahead of the robot differs from the profile's by more than 0.05 m at any node. Otherwise keep the profile.
- **Trouble:** F2's published status infeasible, or `report_held(true)`, for `trouble_cycles` cycles in a row; or the profile's clearance at a node within reach falls below B5's arm margin against the current world.
- **A trouble recompute** covers `window_m` from the robot. Its first node is the measured posture, placed at the measured base pose for the nodes within 1 m. Its end node is the old profile's posture there. If the search cannot reach the end node, it rebuilds to the goal.
- **Rate limit:** `min_recompute_s` between trouble recomputes.
- **Failure:** after `max_recomputes` trouble recomputes with no feasible, unheld cycle in between, `profile_failed_at_s` is set to the robot's arc length; the session fails the goal with the reason `posture profile: cannot pass at s = X m`.
- **A new goal** drops the profile at once.

- [ ] **Step 1: Failing tests:**
  - `Planner.ProfileIsBuiltWithTheRouteAndKeptForAnUnchangedPathAhead`.
  - `Planner.ProfileIsRebuiltWhenThePathAheadMoves`.
  - `Planner.TroubleRecomputesAWindowFromTheMeasuredPose` (Review Focus 4: inside the 0.9 m gap the recomputed profile keeps the passage's posture).
  - `Planner.TroubleRecomputesAreRateLimited`.
  - `Planner.AfterThreeUnhelpfulRecomputesTheProfileReportsFailure`.
  - `Planner.ANewGoalDropsTheProfile` (Review Focus 5).
  - `Planner.WithTheProfileOffNothingIsBuilt`.
  - `Session.AFailedProfileFailsTheGoalWithItsReason`.
  - `Session.ProfileFramesAreWrittenOnlyWithTheSwitch`.
  - `test_plant_stream.py::test_profile_frame_round_trips`, and `test_unknown_kinds_are_skipped` if the reader does not already skip them.
- [ ] **Step 2: Run.** Expected: FAIL.
- [ ] **Step 3: Implement.** The build runs inside the planner's call; its wall time is added to the cycle's `solve_s` so the session's timing sees it.
- [ ] **Step 4: Run.** Expected: PASS. Mutants: the path-ahead match always true; the rate limit off; the failure count never reached; the measured base pose ignored.
- [ ] **Step 5: The viewer check.** Start the demo server with the profile on and connect the built viewer once: it must run and ignore the new frame. Record the result. **Suites, reference logs, commit.**

### Task 7: Measures

**Files:**
- Modify: `tools/plant/medium_diag.py`, `tools/plant/test_medium_diag.py`

**Interfaces:**
- Produces: `label_changes(frames, plane_y=DOOR_PLANE_Y)` (homotopy label changes over the last passage's approach, `passable_commit`'s segment) and `profile_stats(frames)` (`{"builds", "trouble_recomputes", "solve_s_max", "failed"}`); both reported by `set_summary` when present.

- [ ] **Step 1: Failing tests** on synthetic frames for both functions and for `set_summary`'s new keys.
- [ ] **Step 2-4:** run (FAIL), implement, run (PASS); mutants: the earlier passage counted; trouble recomputes counted as builds.
- [ ] **Step 5:** run both on the recorded `c7d` and `rule_w600` door sets and record the numbers (arm A and arm B). **Commit.**

### Task 8: The comparison

**Files:**
- Create: `docs/experiments/posture-profile/medium_profile_qualified.yaml`, `medium_profile_generated.yaml` (`docs/experiments/phase5b/medium_c7d.yaml`, the checkpoint-3 defaults, with the profile on and `seeds: [previous]`; the shipped `medium.yaml` has the passage clearance term and the inside side rule on since 5B's close, so these files set `weights.passage_clearance: 0.0` and `passage.inside_side_rule: false` explicitly), `docs/experiments/posture-profile/results.md`
- Modify: `docs/roadmap.md` (a decision entry), an ADR for the layer if the result is adopted

- [ ] **Step 1: Door sets** (60 runs each, against the recorded `c7d` and `rule_w600` sets): the qualified list, then the generated list. Measures: the executed half-turn, R4, the hallway first goal, the panel's clearance at R4's frame, label changes, contacts, F2's cycle p99, the profile's build times.
- [ ] **Step 2: The better list on gap and beam** (160 and 20 runs), plus the right-swing gate scenario (20) and a 5-seed door smoke at 5 Hz.
- [ ] **Step 3: One switch study if the door bars are missed:** `profile.keep_seeds: true` on the door set, to tell a profile fault from an F2 tracking fault.
- [ ] **Step 4: Results** against the spec's "How it is judged", with a problem / cause / resolution table. Review prompt and subagent review. **Commit.**
- [ ] **Step 5: Stop for the user's ruling** on adoption and defaults.
