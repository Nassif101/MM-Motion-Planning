# F2's Seeds Side by Side Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.
> **This branch (user, 2026-12-03):** executed natively in the session; after each task write
> `docs/reviews/review-fixes/seed-bank-taskN-prompt.md` (git-ignored, never committed) and STOP until the user's agent's
> review is in. No reviewer subagents.

**Goal:** F2 solves the seeds of a cycle on parallel workers in two rounds, publishing exactly the plans of today's planner
without a budget, so its six-seed cycles fit the 0.28 s cap.

**Architecture:** a fixed worker pool (`SeedPool`, one DAQP solver per worker) runs `solve_scp` calls; a lane budget
(`SeedLanes`) is the campaigns' deterministic stand-in for the clock; `MediumPlanner::plan` gets a parallel branch
(round 1, the incumbent's escalation, round 2) that hands the results to today's post-processing in today's order.
`parallel_seeds` 1 keeps today's loop.

**Tech Stack:** C++17, std::thread, Eigen 3.4, DAQP (vendored), ament_cmake/gtest, the plant campaign tools (Python).

**Spec:** `docs/superpowers/specs/2026-12-04-parallel-seed-bank-design.md` (approved 2026-12-04, review taken in 078ae5de).

## Global Constraints

- `medium.yaml` `parallel_seeds: 1` (an integer of at least 1); with 1 the planner runs today's serial loop: reference
  logs EQUAL x3 after every task (`tools/plant/check_reference_logs.py --repeat 3`).
- `parallel_seeds` above 1 only with `qp_backend: daqp` (refused at config load otherwise).
- Equivalence: with `parallel_seeds` of at least 4 and the campaigns' `iteration_budget` 30, the plans equal the
  budget-120 runs' (never capped).
- With `parallel_seeds` above 1, `capped` is set only for a seed not started or interrupted.
- No wall-clock value in any run-log frame; round wall times go to the summary under `--profile-timing`.
- Builds in the container: `--executor sequential`, `MAKEFLAGS=-j3`, touch the changed files first (mtime trap; the host
  passes the list: git does not work in the container for this worktree), a failed build stops the script.
- Never commit `docs/reviews/`, host-absolute paths, or the local `WORKSPACE` line of `tools/plant/plant_campaign.py`
  (stage it with the ledger's `stage_driver.sh`). One commit per task, review fixes in their own commit.
- Suites: medium and campaign every task, mpc only if it changed (user rule); tools/plant pytest where Python changed.
- Every plant run (Task 5) needs the user's word first.

## Review Focus

- A planner destroyed or moved while its pool exists (session reset, node shutdown, `bench_setup` moves the planner):
  workers must hold no pointer into the planner and join cleanly. Tests: Task 2 `DestroysIdleAndAfterRuns`, Task 3
  `MovedPlannerPlansInParallel`.
- A seed's SCP throwing inside a worker: rethrown on the planning thread, the pool usable afterwards. Test: Task 2
  `RethrowsTheLowestIndexExceptionAndStaysUsable`.
- Fork settings changed between cycles with `parallel_seeds` above 1 (`iteration_budget`, `max_iter`, `medium_plan_extra`):
  the workers must see them from the next cycle. Test: Task 4 `ForkIterationBudgetReachesParallelSeeds`.
- `parallel_seeds` 2 or 3 (below the equivalence floor): the lanes cut where the rules say, `capped` set, the run goes on.
  Test: Task 3 `TwoWorkersCutTheEscalationsSecondRoundAndSayCapped`.
- Live contention (ROS, B5, Unity on the performance cores): not testable here; the 4-job contended timing set in Task 5
  is the nearest measure, the live check the user's call.

---

### Task 1: The lane budget and the config key

**Files:**
- Create: `ros2_ws/src/mobile_manipulator_medium/include/mobile_manipulator_medium/seed_lanes.hpp`, `src/seed_lanes.cpp`,
  `test/test_seed_lanes.cpp`
- Modify: `include/mobile_manipulator_medium/problem.hpp` (`MediumConfig::parallel_seeds`), `src/medium_config.cpp:69-145`
  (key, validation), `config/medium.yaml` (after `seeds_per_cycle`), `CMakeLists.txt` (source, test), `test/test_problem.cpp`

**Interfaces:**
- Produces: `class SeedLanes { SeedLanes(int workers, int budget); void begin_round(); int lane(int index_in_round) const;
  int left(int lane) const; void spend(int lane, int iterations); int elapsed() const; };` (each lane a clock of iterations
  spent this cycle; `begin_round` sets every lane's clock to `elapsed()`, the longest clock; `left` = budget - clock, at
  least 0; `lane(i)` = i % workers; `std::invalid_argument` for workers < 1 or budget < 1). `int MediumConfig::parallel_seeds = 1;`

- [ ] **Step 1: Write the failing tests** (`test_seed_lanes.cpp`)

```cpp
TEST(SeedLanes, OneWorkerIsTodaysSharedBudget) { SeedLanes l(1, 30); l.begin_round(); EXPECT_EQ(l.left(0), 30);
  l.spend(0, 15); EXPECT_EQ(l.left(0), 15); l.begin_round(); EXPECT_EQ(l.left(0), 15); l.spend(0, 15); EXPECT_EQ(l.left(0), 0); }
TEST(SeedLanes, ARoundStartsEveryLaneAtTheLongestLane) { SeedLanes l(4, 30); l.begin_round(); l.spend(l.lane(0), 15);
  l.spend(l.lane(1), 12); l.begin_round(); for (int k = 0; k < 4; ++k) EXPECT_EQ(l.left(k), 15); EXPECT_EQ(l.elapsed(), 15); }
TEST(SeedLanes, AFullMultiStartPutsTwoSeedsInALane) { SeedLanes l(4, 30); l.begin_round(); for (int i = 0; i < 4; ++i)
  l.spend(l.lane(i), 15); EXPECT_EQ(l.lane(4), 0); EXPECT_EQ(l.left(l.lane(4)), 15); }
TEST(SeedLanes, TwoWorkersCutTheEscalationsSecondSeedInALane) { SeedLanes l(2, 30); l.begin_round(); l.spend(0, 15);
  l.spend(1, 15); l.begin_round(); l.spend(l.lane(0), 15); EXPECT_EQ(l.left(l.lane(2)), 0); }
TEST(SeedLanes, RefusesNoWorkerOrNoBudget) { EXPECT_THROW(SeedLanes(0, 30), std::invalid_argument);
  EXPECT_THROW(SeedLanes(4, 0), std::invalid_argument); }
```

And in `test_problem.cpp`: `MediumConfig.ParallelSeedsLoadsAndRefusesBadValues`: default 1; `parallel_seeds: 4` loads 4;
`parallel_seeds: 0` throws `std::runtime_error`; `parallel_seeds: 4` with `qp_backend: osqp` throws; the shipped
`medium.yaml` has 1.

- [ ] **Step 2: Build; the tests fail to compile (no `SeedLanes`, no `parallel_seeds`).**
- [ ] **Step 3: Implement `SeedLanes` and the key** (`integer(root, "parallel_seeds", ...)`, added to `only(root, {...})`;
  error text names the key; the backend check after both keys are read). `medium.yaml`: `parallel_seeds: 1  # review plan
  item 2: seeds solved side by side on this many workers (1: one after another, today); above 1 with daqp only`.
- [ ] **Step 4: Build; `test_seed_lanes` and `test_problem` pass; medium suite passes.**
- [ ] **Step 5: Commit.** Review prompt `seed-bank-task1-prompt.md`; STOP for the review.

### Task 2: The worker pool

**Files:**
- Create: `include/mobile_manipulator_medium/seed_pool.hpp`, `src/seed_pool.cpp`, `test/test_seed_pool.cpp`
- Modify: `CMakeLists.txt` (source, test, `find_package(Threads REQUIRED)`, `Threads::Threads` on `medium`)

**Interfaces:**
- Consumes: `std::unique_ptr<DenseQpSolver> make_dense_solver(const std::string & backend, DenseQpOptions options)`.
- Produces: `class SeedPool { SeedPool(int workers, std::unique_ptr<DenseQpSolver> first, const std::string & backend,
  DenseQpOptions options); ~SeedPool(); int workers() const; void run(const std::vector<std::function<void(DenseQpSolver &
  solver, int worker)>> & jobs); };` Worker 0 owns `first`, the others `make_dense_solver(backend, options)`. `run` gives
  job i to worker i % workers(), each worker's jobs in index order, returns when all are done, rethrows the exception of
  the lowest-index job that threw (the others still run). Threads start in the constructor and idle between runs; the
  destructor stops and joins them. `Eigen::initParallel()` in the constructor. Not copyable or movable (held by pointer).

- [ ] **Step 1: Write the failing tests:** `RunsEveryJobOnItsWorkerInOrder` (8 jobs, 3 workers: each job records (index,
  worker, std::this_thread::get_id()); job i on worker i % 3; per worker increasing indices; 3 distinct thread ids, none the
  test's); `KeepsItsThreadsAcrossRuns` (the same ids in two runs); `EachWorkerHasItsOwnSolver` (3 distinct `&solver`, worker
  0's is the injected object); `RethrowsTheLowestIndexExceptionAndStaysUsable` (jobs 1 and 3 throw "one"/"three": `run`
  throws "one", all 5 jobs ran; a second `run` succeeds); `DestroysIdleAndAfterRuns` (construct and destroy 50 pools, half
  after a run; no hang); `RefusesNoWorkerOrNoSolver` (0 workers, null `first`: `std::invalid_argument`).
- [ ] **Step 2: Build; the tests fail to compile.**
- [ ] **Step 3: Implement `SeedPool`** (one mutex and condition variable per pool, a generation counter per run; per-worker
  `std::exception_ptr` slots, the lowest index rethrown).
- [ ] **Step 4: Build; `test_seed_pool` passes 20 times in a row (`--gtest_repeat=20`); medium suite passes.**
- [ ] **Step 5: Commit.** Review prompt `seed-bank-task2-prompt.md`; STOP for the review.

### Task 3: The planner's rounds

**Files:**
- Modify: `include/mobile_manipulator_medium/planner.hpp` (`std::unique_ptr<SeedPool> pool_`; `PlanOutput::round_lanes`,
  `PlanOutput::round_wall_s`), `src/planner.cpp:97-110` (the pool made when `parallel_seeds` > 1, `solver_` moved into it),
  `src/planner.cpp:675-785` (the parallel branch; the per-seed bookkeeping of lines 705-769 extracted into one private
  method both branches call, so it exists once)
- Test: `test/test_closed_loop.cpp`, `test/test_planner.cpp`

**Interfaces:**
- Consumes: `SeedLanes` (Task 1), `SeedPool` (Task 2), `solve_scp(problem, solver, seed, task, world, now, deadline, int *
  iterations_left)`.
- Produces: `std::vector<std::vector<int>> PlanOutput::round_lanes;` (per round, per lane, the iterations spent; empty with
  `parallel_seeds` 1) and `std::vector<double> PlanOutput::round_wall_s;` (per round, wall time; empty with 1).

Behaviour (the design's "Rounds" and "The clock and its stand-in"): round 1 = the seeds built today before the loop; jobs
run `solve_scp` only, each into its slot; with an iteration budget, a job takes `share = lanes.left(lane)` (the waiting
incumbent `min(left, waiting_iterations_)` and today's `interrupted` reset), passes `&share`, then `lanes.spend(lane, given -
share)`; a seed with `left == 0`, or started after the deadline, is not started. Then on the planning thread in seed order:
the bookkeeping; the escalation flags from the incumbent's own result before index 1 is merged; round 2 (the escalation's
seeds, built as today) after `lanes.begin_round()`; its bookkeeping in order. `capped`: a seed not started or interrupted.
Everything after the loop unchanged.

- [ ] **Step 1: Write the failing tests:**
  - `ClosedLoop.ParallelSeedsMakeTheSamePlansAsSerialWithoutABudget`: the Rig's angled door and low beam, `parallel_seeds` 4
    and 1, no iteration budget, the cap 10 s, fixed latency: every `PlanOutput` (via `ClosedLoopOptions::on_plan`) equal in
    `seed`, `cost`, `status`, `capped`, `samples` (x, y, yaw, q exact) and the seeds' names, iterations and merit; the same
    `ClosedLoopResult` (`time_s`, `final_state`, cycles); at least one cycle with more than 2 seeds (round 2 or a full
    multi-start), and the count of cycles whose slot 0 is not the incumbent printed (the merge-swap case); every cycle of
    the 4-worker run has a non-empty `round_lanes` (the round trace only the parallel branch writes).
  - `ClosedLoop.FourWorkersAtBudget30EqualSerialAtBudget120`: the angled door, `parallel_seeds` 4 with
    `set_iteration_budget(30)` against 1 with 120: equal as above, no cycle `capped`.
  - `ClosedLoop.TwoWorkersCutTheEscalationsSecondRoundAndSayCapped`: the angled door, 2 workers at budget 30: some cycle
    `capped`, the run ends as normal (no throw), `round_lanes` non-empty and every entry at most 30.
  - `Planner.RepeatedParallelPlanningIsIdentical`: one cycle with a full multi-start planned by 20 fresh planners with 4
    workers: equal outputs.
  - `Planner.MovedPlannerPlansInParallel`: a planner with 4 workers move-constructed, then two cycles planned: equal to an
    unmoved one's.
  - `Planner.OneWorkerLeavesTheRoundTraceEmpty`: `round_lanes` and `round_wall_s` empty with `parallel_seeds` 1.
- [ ] **Step 2: Build; the tests fail:** with the key read but ignored the 4- and 2-worker runs have empty `round_lanes`,
  and `FourWorkersAtBudget30EqualSerialAtBudget120` differs (serial at 30 against 120). Verify these are the failures,
  not a crash.
- [ ] **Step 3: Implement the parallel branch** as specified above.
- [ ] **Step 4: Build; the new tests pass; medium and campaign suites pass; reference logs EQUAL x3.**
- [ ] **Step 5: Commit.** Review prompt `seed-bank-task3-prompt.md`; STOP for the review.

### Task 4: The session, the campaign tools and the thread check

**Files:**
- Modify: `ros2_ws/src/mobile_manipulator_campaign/src/session.cpp:720-766` (Plans header `lanes` when non-empty),
  the summary (`medium_round_wall_s` with `profile_timing` when non-empty), `src/plant_campaign.cpp:129-132`
  (`--iteration-budget 0`: the time cap only), `tools/plant/plant_campaign.py:90-94` (0 allowed, still a tagged variant),
  `docs/experiments/mujoco-plant/stream-protocol.md` (the `lanes` key, the summary field)
- Create: `.superpowers/sdd/2026-12-03-passage-approach-slice1/tsan_build.sh` (not committed)
- Test: `test/test_session.cpp`, `tools/plant/test_plant_campaign.py`

**Interfaces:**
- Consumes: `PlanOutput::round_lanes`, `round_wall_s` (Task 3).
- Produces: Plans header key `"lanes"` (array per round of lane iterations; absent with `parallel_seeds` 1); summary key
  `"medium_round_wall_s"` (absent unless `--profile-timing` and `parallel_seeds` > 1); CLI `--iteration-budget 0`.

- [ ] **Step 1: Write the failing tests:** `Session.ParallelSeedsChangeOnlyTheLanesKey` (door_105, 40 cycles, a medium
  config variant with `parallel_seeds` 4 against 1, both `iteration_budget` 1000: every frame equal once Hello's medium
  config entries and Plans' `lanes` are removed; `lanes` on every Plans frame of the 4-worker run, none on the 1-worker
  run); `Session.ForkIterationBudgetReachesParallelSeeds` (the 4-worker variant forked at 1.0 s to `iteration_budget` 5:
  frames before equal, every `lanes` entry after at most 5); `Session.IterationBudgetZeroUsesTheCap` (the session accepts 0;
  its summary has `medium_solve_s`); `test_runs_pass_an_iteration_budget_of_zero` (Python: `--iteration-budget 0` in the
  run's args, a tag required).
- [ ] **Step 2: Run; they fail.**
- [ ] **Step 3: Implement** the header key, the summary field, the two CLI checks (`< 0` refused), the protocol doc.
- [ ] **Step 4: Run; campaign suite, tools/plant pytest pass; reference logs EQUAL x3.**
- [ ] **Step 5: The thread check:** `tsan_build.sh` builds `daqp_vendor` and `mobile_manipulator_medium` with
  `-fsanitize=thread -g -O1` into `/home/vscode/review-fixes/build_tsan` and runs `test_seed_pool` and `test_closed_loop
  --gtest_filter='ClosedLoop.ParallelSeeds*:ClosedLoop.FourWorkers*'`; expected: no `WARNING: ThreadSanitizer` line. Audit
  for global state in the system FCL (`fcl::distance` path) and libccd (GJK/EPA) used by `collision.cpp:182-184`; record
  the result in the ledger.
- [ ] **Step 6: Commit** (the driver via `stage_driver.sh`). Review prompt `seed-bank-task4-prompt.md`; STOP for the review.

### Task 5: The gate (each run set needs the user's word)

**Files:**
- Create: `docs/experiments/review-fixes/probe_parallel4.yaml`, `probe_parallel6.yaml` (the shipped `medium.yaml` with
  `parallel_seeds` 4 / 6), a driver in the ledger directory
- Modify: `docs/experiments/review-fixes/results.md` (section and problems rows), `docs/roadmap.md` (entry), the ledger

- [ ] **Step 1: The campaign check** (ask first): 10 of the recorded budget-120 runs (6 gap incl. `straight_4`, 4 door) with
  `--medium-config probe_parallel4.yaml` and the default budget 30, 2 of them with `probe_parallel6.yaml`: every summary
  field of the seed controls' comparison equal to the budget-120 run's. Expected: 12 of 12 the same. Then the budget-120
  gap, door and beam sets stand for the outcome gate.
- [ ] **Step 2: The timing set** (ask first): `--iteration-budget 0 --profile-timing`, the door's 3 cells x 3 seeds and the
  gap's 8 cells x 1 seed, arms `parallel_seeds` 1, 4, 6; one job at a time, no Unity, `caffeinate`; then the same at 4 jobs.
  Report per arm: F2 cycle p50 / p99 / share over 210 ms, `deadline_cut` cycles, round wall times, first against last runs
  (heat). Gate: p99 under 210 ms and no more deadline cuts than `parallel_seeds` 1, at one job.
- [ ] **Step 3: Record** results, problems rows and the roadmap entry; commit; report to the user with the default
  decision (and the live check) left to them.
