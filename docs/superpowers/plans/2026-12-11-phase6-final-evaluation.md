# Phase 6 (final run, ablations, timing) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Produce the thesis's main tables, fourteen ablations and the timing tables on the frozen pipeline, on one
named PC, without changing the pipeline.

**Architecture:** A run matrix derived from `corpus_final.json` is the only input of two runners (in process through
`plant_campaign.py`; B1-B4 through `run_nav_scenario.py --sim plant`, one container per stack). Every run set is one
condition in one directory with a manifest. Tables are generated from manifests. Timing comes from raw per-cycle
samples the campaign binary writes beside a run.

**Tech Stack:** Python 3 (the tools, pytest), C++17 (`mobile_manipulator_campaign`, gtest), Docker Compose, the
existing plant, bridge and Nav2/MoveIt stacks at the tag.

**Spec:** [docs/superpowers/specs/2026-12-10-phase6-final-evaluation-design.md](../specs/2026-12-10-phase6-final-evaluation-design.md)
(read it first; Section 10 lists what the campaign revision's outcome changed).

## Start state (this plan travels to another computer; the assistant's notes do not)

- Tag `pipeline-frozen-2026-12-11` = main d25901a7. Branch `phase6` on it, documents only so far.
- Final corpus `docs/experiments/campaign-revision/corpus_final.json`: 46 cells; F2 and B5 alone run 43, B1 and B2 20,
  B3 and B4 the 3 missions, `f2_4joint` the 2 tilted cells.
- Tag defaults: F2 at 2.5 Hz (`medium.yaml`), `parallel_seeds: 1`, `workers.policy: true`, tilt seeds on; the stop
  check is a flag (`--stop-check`). Reference logs: `docs/experiments/campaign-revision/reference_logs.json` (5 runs).
- Hosts (user, 2026-12-11): the Mac (the tools, the door missions' trial, a dry run, the probe set's Mac half);
  then a pause; the Ryzen 7 7800X3D (the reference host, from about 2026-12-31) on its native Linux boot for every
  run, its Windows boot for development, the viewer and the demo. The Intel is not used.
- Ledger: `.superpowers/sdd/2026-12-11-phase6-final-evaluation/progress.md` (create at Task 1; read first on every resume).

## Global Constraints

- **No pipeline change.** Allowed changes only: tools under `tools/`; measurement code in the campaign session's
  summary and timing record, proved by reference logs EQUAL; configuration files that differ from a shipped one in
  the ablated keys only; the door missions' alignment step. Anything else stops for the user.
- After any C++ change: the touched packages' suites green and `check_reference_logs.py --repeat 3` EQUAL.
- 20 seeds a cell (1-20), realistic mode, the stop check on in every in-process run of record, the given condition
  without the lidar, the perceived condition with `--lidar --scan-decimation 100`.
- One condition per directory: `experiment_runs/phase6/<stage>/<run set>/`. A table holds one host, one tag, one
  build (the campaign binary and the tree of `ros2_ws/src`) and one seed count.
- Timing runs: one at a time, nothing else on the machine, pinned, after a warm-up run. The baselines run with no
  in-process run set beside them (the stacks' number is qualified that way, Task 10). The host's lock enforces
  both: a timing run set and the baseline runner take the host alone, the other in-process run sets share it.
- No rerun of a failed run. Only the invalid-run rule (Task 4) reruns, at most twice, all attempts kept.
- F2's timing limit: solve p99 at most 75 % of the cap (210 ms at 2.5 Hz, 105 ms at 5 Hz).
- Process: implement inline. A task that changes code or a scenario ends with one Opus review, before its runs; fix
  its findings and go on. A task that only runs has no review of its own: the whole-branch review of Task 7 stands
  before every run of record, the one of Task 14 before the close. Stop only at checkpoints and for rulings.
  Check a running ensemble about every 30 minutes for wrong outcomes per cell
  and stop it early if off. Record problems and decisions in `docs/experiments/phase6/results.md` as they are
  solved. No commits on main; one commit per step that says "commit"; merge and push on the user's word only.
- Shell scripts LF; no host-absolute paths in the repository; new shell scripts read the container name from
  `MM_CONTAINER`.

## Review Focus

Failure modes no task's happy path shows, most likely first. Each has its test in the task that owns the code.

1. **A resumed run set under a changed setting** mixes into a finished directory. Expected: the runner compares the
   directory's manifest with the matrix and refuses a mismatch (Task 2).
2. **A dead or missing run** drops out of a denominator. Expected: a cell with fewer than 20 run directories, or a
   run without a readable summary, is listed and counted as not reached; a table of record refuses an incomplete set
   unless `--allow-incomplete` (Task 5).
3. **A method's own failure classed as a stack fault** biases the baselines upward. Expected: the invalid-run rule
   reads only the bridge's pacing and process records, never the outcome (Task 4).
4. **Load during a timing run.** Expected: the timing tables refuse a run set whose manifest has `jobs` above 1 or no
   pinning, and print the load average recorded at each run's start (Task 3, Task 6).
5. **A pair with one side missing** in a paired test. Expected: the pair is dropped and counted in the table's notes;
   never an unpaired test under the paired column (Task 5).

---

## Slice 1: the tools (the Mac)

### Task 1: the run matrix, the variant configurations, the manifest

**Files:**
- Create: `tools/phase6/__init__.py`, `tools/phase6/run_matrix.py`, `tools/phase6/variants.py`,
  `tools/phase6/manifest.py`, `tools/phase6/test_run_matrix.py`, `tools/phase6/test_variants.py`,
  `tools/phase6/test_manifest.py`
- Create: `docs/experiments/phase6/run_matrix.json`, `docs/experiments/phase6/configs/*.yaml`,
  `docs/experiments/phase6/results.md`, `.superpowers/sdd/2026-12-11-phase6-final-evaluation/progress.md`
- Modify: `tools/plant/plant_campaign.py`, `tools/medium_bench.py`, `tools/plant/model_rollout.py`,
  `tools/plant/compare_lidar.py`, `tools/run_nav_scenario.py` (the fixed container name)

**Interfaces (Produces):**
- `run_matrix.build(corpus: dict) -> dict`: `{"tag", "corpus_sha256", "run_sets": [RunSet]}`. A `RunSet` is
  `{"name", "stage", "method", "condition", "cells": [...], "seeds": 20, "variant": str | None, "options": [...],
  "medium_config": path | None, "b5_config": path | None, "timing": bool}`; `name` matches `^[a-z0-9_]+$`; its
  directory is `experiment_runs/phase6/<stage>/<name>`.
- `run_matrix.invocations(run_set: dict, corpus: dict, jobs: int, seeds: int | None = None) -> list[list[str]]`:
  `plant_campaign.py run` argument lists for an in-process run set, one per group of cells that share the routes
  (`lattice`: `--routes lattice`; `own`: no `--routes`, no bag) and `movers_no_yield`, each with `--cells`.
- `run_matrix.baseline_runs(run_set: dict, seeds: int | None = None) -> list[dict]`: `{"cell", "method", "seed",
  "controller_args": [...]}`; B1 `--controller dwb`, B2 `--controller mppi`, B3 `--controller rpp`, B4
  `--controller rpp --footprint-mode dynamic`.
- Stages and run-set names: `s1` (`f2_25_1_given`, `f2_25_1_perc`, `f2_25_4_*`, `f2_50_1_*`, `f2_50_4_*`), `final`
  (`b5_given`, `b5_perc`, `f2_4joint_given`, `f2_4joint_perc`, `b1`, `b2`, `b3`, `b4`), `abl` (`a04_4joint`,
  `a05_f1`, `a05_f3`, `a06_midstage`, `a07_contact`, `a08_osqp`, `a09_h10`, `a09_h30`, `a10_nostop`,
  `a11_nomodel`, `a12_nopolicy`, `a14_notilt`; perceived; `a04_4joint` leaves out the tilted cells, whose rows are
  `final/f2_4joint_perc`'s), `timing` (one per timed configuration, incl.
  `a03_serial120`), `probe` (the host transfer check), `dryrun` (the Mac: one seed, a few cells), `rehearsal` (every set above with 2
  seeds).
- Sets of cells per ablation (design 5.6): the core's 13 navigate cells always; plus tightness for A4, A6, A7, A8,
  A9, A11, A14; tilted for A4, A6, A11, A14; low passes for A4, A6, A14; workers for A9, A10, A12; unknown for A10.
  A5 runs the cells of `docs/experiments/f1-f3/` (branch `f1-f3`) that the final corpus holds.
- `variants.derive(base: Path, changes: dict[str, object], out: Path) -> None` and
  `variants.changed_keys(base: Path, variant: Path) -> set[str]` (dotted keys). Files: `medium_ps4.yaml`
  (`parallel_seeds: 4`), `medium_5hz_ps4.yaml`, `medium_notilt.yaml` (`passage.tilt_seeds: []`),
  `medium_contact.yaml` (`contact_points: true`), `medium_f1.yaml`, `medium_f3.yaml` (the f1-f3 branch's keys),
  `b5_midstage.yaml` (the mid-stage rows on), `b5_osqp.yaml` (`solver.backend: osqp`), `b5_h10.yaml`, `b5_h30.yaml`
  (`horizon`). After checkpoint 1 the medium variants are derived again from the main-table profile.
- `manifest.host_facts() -> dict` (CPU model, cores, memory, operating system, kernel, Docker version, WSL version
  or null, governor or power plan or null; Linux, WSL and macOS); `manifest.write(run_dir: Path, run_set: dict,
  jobs: int, pinning: str | None) -> None` (adds the tag, the commit, checksums of the corpus and every
  configuration, the image digest, the build type, the date); `manifest.matches(run_dir: Path, run_set: dict) ->
  list[str]` (the differing fields; empty: the same run set).
- The container name: every tool reads `MM_CONTAINER` (default `mm-motion-planning-ma-robot-sim-1`); `--container`
  still overrides.

- [ ] **Step 1: failing tests.**
  `test_run_matrix.py`: `test_f2_and_b5_run_43_cells_and_no_mission`; `test_b1_b2_run_20_cells_without_cut_in_and_walk_in`;
  `test_b3_b4_run_the_three_missions_only`; `test_f2_4joint_runs_the_two_tilted_cells`;
  `test_own_route_cells_get_no_routes_argument` (the tightness and tilted cells);
  `test_no_yield_cells_get_their_own_invocation_with_the_flag` (`v2_worker_cuts_in_nav`, `v2_worker_walks_in_nav`);
  `test_every_in_process_run_set_of_record_has_the_stop_check_but_a10_nostop`;
  `test_given_has_no_lidar_and_perceived_has_lidar_and_decimation_100`;
  `test_b5_run_sets_have_no_worker_policy_option`; `test_every_run_set_name_is_unique_and_one_condition`;
  `test_every_ablation_holds_the_13_core_navigate_cells`; `test_a_run_set_with_a_config_has_a_tag_without_hyphen`;
  `test_the_committed_matrix_equals_build_of_the_committed_corpus`.
  `test_variants.py`: `test_each_variant_differs_from_its_base_in_the_listed_keys_only` (every file under
  `configs/`; `medium_4joint.yaml` is the named exception with `arm_joints` and `bezier.segments`).
  `test_manifest.py`: `test_matches_reports_a_changed_config_checksum`; `test_matches_reports_another_tag`;
  `test_host_facts_have_every_key_on_this_host`.
- [ ] **Step 2:** run them; they fail. **Step 3:** implement; write `run_matrix.json` and the configurations;
  `results.md` with its header (tag, hosts, an empty problems and decisions table); the ledger.
- [ ] **Step 4:** `pytest -q tools/phase6 tools/plant` and `pytest -q tools/test_run_nav_scenario.py` pass; commit.

### Task 2: the in-process runner

**Files:**
- Create: `tools/phase6/run_sets.py`, `tools/phase6/test_run_sets.py`
- Modify: `tools/plant/plant_campaign.py` (`--pin CPUS`: the run's command is prefixed with `taskset -c CPUS`;
  the load average at each run's start into `<run>/load.json`)

**Interfaces:**
- Consumes: Task 1's `run_matrix` and `manifest`.
- Produces: `python3 tools/phase6/run_sets.py run NAME... [--stage S] [--seeds N] [--jobs J] [--pin CPUS]
  [--out-root DIR]`; `run_sets.py status [--stage S]` (per run set: runs finished of expected, per-cell reached so
  far). `run` writes the manifest first, then runs the invocations in order; a directory whose manifest does not
  match (`manifest.matches`) is refused with the differing fields. A `timing` run set forces `--jobs 1` and needs
  `--pin`.

- [ ] **Step 1: failing tests** (the campaign binary stubbed): `test_run_writes_the_manifest_before_the_first_run`;
  `test_a_directory_with_another_manifest_is_refused` (Review Focus 1); `test_a_finished_run_set_runs_nothing`;
  `test_a_timing_run_set_refuses_jobs_above_one_and_no_pin` (Review Focus 4);
  `test_status_counts_a_run_directory_without_summary_as_not_reached`;
  `test_the_pin_prefixes_taskset` (in `test_plant_campaign.py`).
- [ ] **Step 2:** fail. **Step 3:** implement. **Step 4:** tests pass.
- [ ] **Step 5: smoke on the build at hand:** `run_sets.py run f2_25_1_perc b5_perc --seeds 1 --out-root
  experiment_runs/phase6/smoke` restricted to four cells (`v2_open_yard_nav`, `e3_gap_straight_1`,
  `v2_worker_cuts_in_nav`, `tilt_beam_nav`): eight summaries, the routes and the no-yield flag as the corpus says.
  Commit.

### Task 3: the timing record

**Files:**
- Modify: `ros2_ws/src/mobile_manipulator_campaign/src/session.cpp`,
  `ros2_ws/src/mobile_manipulator_campaign/include/mobile_manipulator_campaign/session.hpp`,
  `ros2_ws/src/mobile_manipulator_campaign/src/plant_campaign.cpp`
- Test: `ros2_ws/src/mobile_manipulator_campaign/test/test_session.cpp`
- Create: `tools/phase6/timing.py`, `tools/phase6/test_timing.py`
- Modify: `tools/plant/check_reference_logs.py` (`--write FILE`)

**Interfaces (Produces):**
- With `--profile-timing` the binary writes `DIR/timing.json` beside the summary (nothing new in `run.mmlog` or in
  the summary's existing keys): `{"b5": {"linearize_s": [...], "collision_s": [...], "setup_s": [...],
  "solve_s": [...], "total_s": [...], "cycle_s": [...]}` (per B5 cycle; `cycle_s` is the session's cycle with the
  stop check), `"stop_check_s": [...]` (per call), `"f2_solve_s": [...]`, `"f2_round_wall_s": [[...]]`,
  `"perception_s": [...]` (per scan), `"route_search_s": [...]`, `"plant_step_s": [...]`, `"scan_cast_s": [...]`,
  `"process": {"cpu_user_s", "cpu_system_s", "peak_rss_kb"}` (`getrusage` at the run's end), `"sim_time_s"`,
  `"medium_period_s"`, `"medium_cap_s"}`. `Session::timing_record() const -> nlohmann::json`.
- `timing.pool(run_dirs: list[Path]) -> dict` (per layer the pooled samples); `timing.percentiles(samples) ->
  {"n", "mean", "p50", "p90", "p95", "p99", "max"}` (ms); `timing.over(samples, budget_s) -> float` (share);
  `timing.f2_limit(run_dirs) -> {"p99_ms", "limit_ms", "cap_ms", "over_cap_share", "passes"}` (limit = 0.75 x the
  runs' `medium_cap_s`); `timing.load(run_dirs) -> {"cpu_s_per_sim_s", "without_simulator", "peak_rss_mb"}`;
  `python3 tools/phase6/timing.py table RUN_SET_DIR... --out FILE.md [--csv FILE.csv]`. Budgets: B5's `cycle_s`
  against 20 ms; F2 against its cap and 75 % of it; perception against 30 ms.
- `check_reference_logs.py --write FILE --out DIR`: runs the default reference file's runs and writes FILE with
  this host's fingerprints, each run repeated twice and required equal; `--reference FILE` then compares as today.

- [ ] **Step 1: failing tests.** C++: `Session.TheTimingRecordHasOneB5SamplePerCycle` (open yard, ideal:
  `total_s`, `solve_s` and `cycle_s` as long as `b5_cycles`; every `solve_s` at most its `total_s`);
  `Session.TheTimingRecordIsEmptyWithoutProfileTiming`; `Session.ProfileTimingLeavesTheLogAsItIs` (two runs, with
  and without: equal log fingerprints). Python: `test_percentiles_of_a_known_series`; `test_over_counts_strictly_above`;
  `test_f2_limit_is_three_quarters_of_the_cap`; `test_table_refuses_a_run_set_with_jobs_above_one`;
  `test_table_refuses_a_run_set_without_pinning` (Review Focus 4);
  `test_write_refuses_a_run_whose_two_repeats_differ`.
- [ ] **Step 2:** fail. **Step 3:** implement (the samples come from the vectors the session keeps today and from
  the controller's `CycleTiming`).
- [ ] **Step 4:** the campaign suite and `pytest -q tools/phase6 tools/plant` pass; `check_reference_logs.py
  --repeat 3` EQUAL; commit.

### Task 4: the baseline runner

**Files:**
- Create: `.devcontainer/docker-compose.stacks.yml`, `tools/phase6/baseline_runner.py`,
  `tools/phase6/test_baseline_runner.py`

**Interfaces:**
- Consumes: `run_matrix.baseline_runs`, `manifest`; `tools/run_nav_scenario.py --sim plant --site
  construction_site_v2 --controller ... --seed N --real-time-factor F --container NAME CELL`.
- Produces: the compose file's one service `stack` (the development image, the repository and the main project's
  build and install volumes mounted, no published ports); stack `i` is the compose project `mm-stack-<i>`, so each
  has its own network and container `mm-stack-<i>-stack-1`.
  `python3 tools/phase6/baseline_runner.py up N | down`; `baseline_runner.py run NAME... [--stacks N]
  [--real-time-factor F] [--seeds N]`: a queue of runs over N stacks, each run's directory moved to
  `experiment_runs/phase6/<stage>/<run set>/<cell>-<method>-s<seed>[-r<attempt>]/`.
  `baseline_runner.validity(summary: dict) -> str | None`: the reason a run is invalid, from the stack's own records
  only: `"stalled"` (`stalls` > 0), `"late"` (`late_steps` / `bridge_steps` >= 0.01), `"no_truth"`
  (`plant_truth_finished` is not true), `"arm_control"` (the runner's arm-controller wait failed), `"crashed"` (a
  stack process died that is not the navigation task's own abort); else `None`. An invalid run is run again with
  the same seed, at most twice; `baseline_runner.record(run_set_dir) -> {"valid", "invalid": {reason: n}, "reruns"}`.

- [ ] **Step 1: failing tests** (the runner stubbed): `test_a_stalled_run_is_invalid_and_rerun_with_the_same_seed`;
  `test_a_third_invalid_attempt_stays_and_no_fourth_is_made`; `test_a_valid_failed_run_is_not_rerun` (an aborted
  drive with clean pacing; Review Focus 3); `test_validity_never_reads_the_outcome` (the same pacing with reached
  true and false gives the same answer); `test_two_stacks_never_get_the_same_run`;
  `test_every_attempt_directory_is_kept`.
- [ ] **Step 2:** fail. **Step 3:** implement. **Step 4:** tests pass.
- [ ] **Step 5: smoke:** `baseline_runner.py up 2`, then one seed of `v2_open_yard_nav` for B1 and B2 side by side:
  two valid runs, neither container sees the other's topics (`ros2 topic list` in one while the other runs);
  `down`. Commit.

### Task 5: the statistics and the tables

**Files:**
- Create: `tools/phase6/stats.py`, `tools/phase6/tables.py`, `tools/phase6/test_stats.py`,
  `tools/phase6/test_tables.py`

**Interfaces (Produces):**
- `stats.wilson(k: int, n: int) -> tuple[float, float]` (95 %); `stats.mcnemar_exact(b: int, c: int) -> float`
  (two-sided; `b`, `c` the discordant pairs); `stats.fisher_two_sided(k1, n1, k2, n2) -> float`;
  `stats.median_ci(values: list[float], seed: int = 0, draws: int = 10000) -> tuple[float, float, float]`
  (bootstrap 95 %); `stats.holm(p_values: list[float]) -> list[float]`.
- `tables.load(run_set_dir: Path) -> dict[str, list[Run]]` by cell; a `Run` has `seed`, `outcome`, `reached`,
  `contact`, `clearance_m`, `time_s`, `end_state`, `tilt_seed_cycles`, `valid`. `tables.outcome(summary, method) ->
  "reached" | "no_plan" | "blocked" | "not_reached"`; in process: `reached`, the session's blocked report, else
  `not_reached`; baselines: as `tools/summarize_nav_runs.py` classes a run, a refused plan as `no_plan`.
  A run directory without a readable summary is a `Run` with `outcome "not_reached"` and `end_state "died"`.
- `tables.py main --matrix FILE --profile NAME --out DIR` (one Markdown and one CSV per set and a summary: per cell
  and pooled, per method: reached of 20 with the Wilson interval, expected outcome met, contact runs, smallest
  clearance, median time of the reached runs, end states of the others; the missions' table sets B3 and B4 beside
  F2's and B5 alone's rows of `v2_door_105_nav` and `v2_scaffold_tunnel_nav` and says so in its caption);
  `tables.py pair --base DIR... --variant DIR... --out FILE.md` (per set: reached on both sides, the discordant pairs, the
  McNemar p, Holm-corrected over the table; contact runs; medians of time and clearance over the pairs both
  reached; the pairs dropped); `tables.py unpaired --a DIR --b DIR` (Fisher; B1-B4 against the others);
  `tables.py candidates --timing DIR... --out FILE.md` (design 5.3: per candidate the timing limit, per set the
  outcomes, and the rule's result); `tables.py transfer --mac DIR --pc DIR`; `tables.py tilt --out FILE.md` (per
  F2 run set and cell: runs and cycles with a tilt seed admitted, read from the Plans frames' seed rows through
  `medium_diag.cycles`; the F2 run sets record `--seed-detail`).
- Every table's caption: the host, the tag, the seeds, the run sets' names. A table of record refuses a cell with
  fewer than 20 run directories unless `--allow-incomplete`.

- [ ] **Step 1: failing tests.** `test_wilson_18_of_20` (0.699 to 0.972 to three decimals);
  `test_mcnemar_exact_known_values` (b 0, c 5: 0.0625; b 1, c 9: 0.0215);
  `test_holm_is_monotone_and_capped_at_one`; `test_median_ci_is_reproducible_with_a_seed`;
  `test_a_dead_run_counts_as_not_reached` and `test_a_cell_with_19_runs_is_refused_without_the_flag` (Review Focus
  2); `test_a_pair_with_one_side_missing_is_dropped_and_counted` (Review Focus 5);
  `test_the_time_median_uses_only_pairs_both_reached`; `test_expected_no_plan_met_is_not_reached`
  (`v2_door_105_nav`, B1: expected outcome met, goals reached 0);
  `test_blocked_meets_f2s_expectation_at_the_worker_that_stays`;
  `test_the_rule_takes_5hz_only_when_better_in_a_set_and_worse_in_none` (fixtures: better, equal, worse in one set,
  one more contact run, timing limit missed); `test_the_rule_judges_the_rate_before_parallel_seeds`;
  `test_the_caption_names_host_tag_and_seeds`; `test_two_hosts_in_one_table_are_refused`.
- [ ] **Step 2:** fail. **Step 3:** implement, reusing `perception_stats.summaries` for reading a directory.
- [ ] **Step 4:** tests pass; the tables of Task 2's smoke directory render with `--allow-incomplete`; commit.
---

## Slice 2: the Mac (the door missions, the dry run), then the pause

### Task 6: the door missions' alignment step

**Files:** Modify `ros2_ws/src/mobile_manipulator_navigation/config/scenarios_site_v2.yaml`; `docs/roadmap.md`
(comparability log); `docs/experiments/phase6/results.md`.

- [ ] **Step 1: the stock result:** B3 and B4 on `v2_door_105_mission`, seeds 1 to 3, as the scenario stands (the
  stall of spec 3's checkpoint 2 is expected), one stack, nothing else running. Keep the runs under
  `experiment_runs/phase6/door/stock`.
- [ ] **Step 2:** add one `navigate` step on the door's centre line (x 16.275) between the reconfiguration and the
  drive through door B, in front of the lane; the same six runs under `door/aligned`. Nothing but mission steps
  changes: no tolerance, no controller, costmap or collision-monitor value.
- [ ] **Step 3:** if every aligned run passes door B: the same step in `v2_through_building_mission` before its
  1.05 m door, its three seeds for B3 and B4; `test_final_corpus.py` and the navigation suite green; commit with a
  comparability-log row. If not: revert the scenario file, record the stock result and the trial in `results.md`.
- [ ] **Step 4:** in-process runs do not read the steps: `check_reference_logs.py --repeat 1` EQUAL.

### Task 7: the Mac's dry run and the whole-branch review

- [ ] **Step 1: the dry run** (stage `dryrun`, one seed, under `caffeinate`, nothing else running): every in-process
  run set of the matrix on at most three cells of its sets (the open yard and one cell of each named set); B1 and
  B2 on `v2_open_yard_nav`; the timing protocol on two cells (unpinned: macOS has no `taskset`; these numbers are
  not results). This is the switch audit's first pass.
- [ ] **Step 2:** every table of Task 5 from the dry run's directories with `--allow-incomplete`.
- [ ] **Step 3:** `results.md`: what broke and how it was fixed; the switches that did not run. Commit.
- [ ] **Step 4: the whole-branch Opus review, before any run of record:** the tools against the design's 5.1 to 5.8,
  the timing record, the matrix against the corpus; it recounts three of the dry run's tables from the summaries.
  Fix its findings; the suites green; reference logs EQUAL x3.

**Checkpoint 0 (stop for the user; the pause):** the dry run's findings, the door missions' trial, the switches
that do not run (cited or dropped, not repaired). Push `phase6` on the user's word, so the PC can pull it. The phase
then waits for the reference host.

---

## Slice 3: the reference host, Stage 1

### Task 8: bring-up, the rehearsal, the host transfer check, the switch audit

**Files:** Modify `docs/running-the-stack.md` (a section "Phase 6 on the reference host").

- [ ] **Step 1: bring-up** (the PC's Linux boot, Docker Engine; its Windows boot keeps development, the viewer and
  the demo and takes no part here): the development container, the build at the branch's head, every package's
  suite and `pytest -q tools` green. Fix only what is the host's (paths, the container's name, `sysctl` or
  `caffeinate` in a script): a failing pipeline test stops for the user. The host's user has UID 1000 (`id -u`):
  the stacks' containers run as UID 1000 and share the run directories with the runner; with another UID the
  stacks get `user:` in `.devcontainer/docker-compose.stacks.yml`.
- [ ] **Step 2: the reference logs, at the tag and at the head** (design 5.2; the Mac's fingerprints are not
  expected here). The tag's sources under the head's tools: `git checkout pipeline-frozen-2026-12-11 -- ros2_ws/src`,
  build, `check_reference_logs.py --write docs/experiments/phase6/reference_logs_<host>.json`. Then the head's
  sources back (`git checkout HEAD -- ros2_ws/src`, `git status` clean), build, `check_reference_logs.py
  --reference` that file `--repeat 3`: EQUAL. This proves on this host that the measurement code changes no run.
- [ ] **Step 3:** the governor set to `performance`; the timing runs' pin set (six physical cores, their sibling
  threads idle, two cores left to the system) and the outcome runs' `--jobs` written in the runbook (the outcome
  runs may share cores: the fixed delay and the iteration budget make their results independent of the load);
  `manifest.host_facts()` checked by eye; the runbook section (setup, `MM_CONTAINER`, the stacks, how to keep the
  machine awake); commit.
- [ ] **Step 4: the rehearsal** (2 seeds): every run set of the matrix on every cell, B1-B4 on two stacks, the
  timing protocol on two cells, every table with `--allow-incomplete`:
  `baseline_runner.py up 2`, then `dry_run.py run --out-root experiment_runs/phase6/rehearsal --seeds 2 --all-cells
  --baselines b1,b2,b3,b4 --pin CPUS --jobs J`, then `dry_run.py tables --out-root experiment_runs/phase6/rehearsal`.
  `results.md`: what broke and how it was fixed; the measured time per run and per stack, and from it the estimate
  for the phase. The door missions again, both of them, on two stacks side by side (the Mac's trial does not carry
  over): `baseline_runner.py run b3 b4 --seeds 3 --cells v2_door_105_mission,v2_through_building_mission --out-root
  experiment_runs/phase6/door_pc`. `v2_through_building_mission` has no alignment step (6 of 6 on the Mac as it
  stands): if it fails at door B here, it gets the step of Task 6 with its comparability-log row.
- [ ] **Step 5: the probe set** (`probe` stage: `v2_door_105_nav`, `v2_room_r4_nav`, `v2_store_room_nav`,
  `e3_gap_straight_3`, `e3_gap_turn_3`, `e3_beam_straight_3`, `e3_beam_turn_3`, `v2_worker_crossing_nav`,
  `v2_worker_late_crossing_nav`, `tilt_beam_nav`, `tilt_gap_nav`; F2 at the tag's defaults, perceived, 20 seeds) on
  the Mac (this branch's head: the tag's pipeline, its reference logs EQUAL; under `caffeinate`, nothing else
  running) and on the reference host; `tables.py transfer`. Both hosts write
  `experiment_runs/phase6/probe/probe_f2_perc`: the Mac's directory travels as an archive and is unpacked on the
  reference host under `experiment_runs/phase6/mac/` (`--mac experiment_runs/phase6/mac/probe/probe_f2_perc`). The
  two run sets must come from one tree of `ros2_ws/src` (the table refuses others). A group that differs (Fisher
  two-sided p < 0.05, on the goals reached or on the contact runs; user, 2026-12-11) stops for the user.
- [ ] **Step 6: the switch audit:** every ablation variant ran in the rehearsal at this host's build; the list of
  switches that run goes to `results.md`.

### Task 9: F2's rate and `parallel_seeds`

- [ ] **Step 1: timing of the four candidates** (`timing` stage; the timing set: `v2_open_yard_nav`,
  `v2_door_105_nav`, `e3_gap_straight_3`, `v2_low_beam_123_nav`, `v2_door_then_beam_nav`,
  `v2_worker_crossing_nav`, `v2_unknown_pallet_nav`, `tilt_beam_nav`; given and perceived; seeds 1 to 5; one at a
  time, pinned, one warm-up run first): `timing.py table` and `timing.f2_limit` per candidate.
- [ ] **Step 2: the outcomes:** the `s1` run sets of every candidate that passes its limit, 20 seeds. Watch every 30
  minutes (`run_sets.py status --stage s1`): a cell far from the Mac's known result is a reason to stop and look.
- [ ] **Step 3:** the timing runs' log fingerprints equal the `s1` runs' of the same cell, seed and candidate
  (`medium_diag.py fingerprint LOG LOG`): the timed computation is the tabled one.
- [ ] **Step 4:** `tables.py candidates`, `tables.py tilt` for the four candidates; `results.md`; commit.

**Checkpoint 1 (stop for the user):** the transfer check, the audit, the candidates' tables, the rule's result (the
rule as the user loosened it on 2026-12-11, design 5.3: 5 Hz is taken when it holds its timing limit and is not
worse, in a set and condition (Holm over them for the goals, the contact runs not adjusted) and over all sets of a
condition (not adjusted); four workers also need a gain in a set (not adjusted) and more goals reached than lost
over all pairs; 5 Hz with four workers is judged against the tag too; the table prints every difference). The
user names the main-table profile. Then: a comparability-log row if it is not the tag's; the medium variants
derived again from it (Task 1's `variants`); `run_matrix.json` rebuilt with `"profile"`; commit.

---

## Slice 4: the final run

### Task 10: the baselines' setup

- [ ] **Step 1: stacks side by side.** A probe (`v2_open_yard_nav` B1, `v2_chicane_nav` B2, `v2_door_105_mission`
  B3 and B4; seed 1) alone and with 2, 4 and 6 stacks: the number for the final run is the largest at which every
  run is valid, the achieved factor is 1.0 and the controller loop rates are the single stack's
  (`baseline_runner.py record` counts the loop-rate misses). No in-process run set runs beside the baselines, here
  or in the final run: the runner takes the host's lock. (Sharing the machine, as the design allowed, would need
  this probe again under that load.)
- [ ] **Step 2: faster than real time** (optional; default 1x). Per baseline, three cells and five seeds at 1x and
  at the candidate factor: used only if outcomes, times and clearances cannot be told apart and every run is valid.
- [ ] **Step 3:** both results in `results.md`; commit.

### Task 11: the final run and the main tables

- [ ] **Step 1:** `final/b5_given`, `final/b5_perc`, `final/f2_4joint_*` (F2's rows are the chosen candidate's `s1`
  run sets); then, with no in-process run set running, `final/b1` to `final/b4` on the stacks. Watch every 30
  minutes; the invalid-run counts and the loop-rate misses per baseline go to the tables' notes.
- [ ] **Step 2:** `tables.py main` (six sets, the missions' table, the summary), `tables.py pair` F2 against B5
  alone (given and perceived; RQ2) and F2 perceived against given (RQ3; `--across-conditions`), `tables.py unpaired`
  for B1-B4,
  `tables.py tilt`. On the worker set the caption says that B5 alone has no worker policy.
- [ ] **Step 3:** `results.md` (the tables, what stands out per set, every run that died and why); commit.

**Checkpoint 2 (stop for the user):** the main tables.

---

## Slice 5: the ablations and the timing

### Task 12: the outcome ablations

- [ ] **Step 1:** the `abl` run sets that passed the audit, 20 seeds, perceived. A1 and A2 take Stage 1's run sets;
  A13 the final run's.
- [ ] **Step 2:** one `tables.py pair` per ablation against the default's runs on the same cells, the tables
  collected in `docs/experiments/phase6/ablations.md`; for A5 the F1 row carries its measured solve time against the
  cap. Commit.

### Task 13: the timing tables

- [ ] **Step 1:** the timing protocol for the main-table profile if Stage 1's runs are not it already, and for each
  ablation marked "timing" (three seeds, the timing set's cells that lie in the ablation's sets, plus the open
  yard), and `a03_serial120` (one worker, `--iteration-budget 120`). Its plans are the four-worker runs': on
  `v2_door_then_beam_nav`, seed 1 (a cell where the budget of 30 caps solves; the open yard caps none),
  `medium_diag.py fingerprint --drop lanes` of the two logs says EQUAL (a four-worker run writes its seed lanes
  into every Plans header, so the raw fingerprints differ).
- [ ] **Step 2:** `timing.py table` per configuration into `docs/experiments/phase6/timing.md`: per layer, pooled
  and per regime, the percentiles and the share over the budget; the load. A timing table of record holds every
  run of the matrix's run set, pinned, under the `performance` governor (the tool refuses others). The fingerprint check of Task 9 Step 3
  for the main-table profile.
- [ ] **Step 3 (optional, the user's word):** the same protocol on the Intel as a second host's tables, marked with
  its setup. Commit.

**Checkpoint 3 (stop for the user):** the ablation and timing tables.

---

## Slice 6: the records

### Task 14: records, the data, the close

**Files:** Modify `docs/experiments/phase6/results.md`, `docs/roadmap.md`, `docs/running-the-stack.md`.

- [ ] **Step 1:** `results.md` complete (every checkpoint's outcome, the problems and decisions table). The
  roadmap: the Phase 6 outcome; decision-log entries (the main-table profile, the door missions, each switch cited
  or dropped, the closed deferred items of the design's Section 2); the comparability log (the reference host as
  the tables' host). The CSV tables with their manifests under `docs/experiments/phase6/tables/` for the thesis
  workflow; claims I-20 and I-22 stay for the author.
- [ ] **Step 2: the data.** Each run set of record packed with its manifest (`tar` per run set, a checksum list) and
  copied to the user's backup; the copy's checksums verified. Rehearsal and smoke directories are not kept.
- [ ] **Step 3: the closing whole-branch Opus review** (what changed since Task 7's; the records against the
  tables; it recounts three tables of record from the summaries); fix its findings; the suites green; reference
  logs EQUAL x3 on the reference host.

**Checkpoint 4 (stop for the user):** the review's outcome; merge and push on the user's word. Appended later if
those runs are made: seeds 21 to 50 on the cluster (F2 and B5 first; a 50-seed table replaces its 20-seed table only
when complete).
