# Phase 6: the final run, the ablations, the timing (results)

Design: [the Phase 6 design](../../superpowers/specs/2026-12-10-phase6-final-evaluation-design.md).
Plan: [the Phase 6 plan](../../superpowers/plans/2026-12-11-phase6-final-evaluation.md).
Pipeline: the tag `pipeline-frozen-2026-12-11` (main d25901a7). Corpus:
[corpus_final.json](../campaign-revision/corpus_final.json) (46 cells, six sets).
Run matrix: [run_matrix.json](run_matrix.json) (`tools/phase6/run_matrix.py`); variant configurations:
[configs/](configs/) (`tools/phase6/variants.py`).

## Hosts

| Host | Role | Tables of record |
|---|---|---|
| MacBook Air M4 (fanless), macOS, Docker Desktop | the tools, the door missions' trial, the dry run, the Mac half of the host transfer check | none |
| Ryzen 7 7800X3D, native Linux boot, Docker Engine | the reference host: every run of record (the baselines, the final run, the ablations, the timing) | all |
| the same PC, Windows boot | development, the viewer, the demo | none |

The Intel i5-14600KF is not used (user, 2026-12-11).

## Status

Stage 0 on the Mac (plan Tasks 1 to 7) is done: the tools, the door mission's step, the dry run, the whole-branch
review and its fixes. The phase waits for the reference host (plan Task 8); the runs of record start there.

## The dry run (the Mac, 2026-12-11; its numbers are no results)

`python3 tools/phase6/dry_run.py run`, then `python3 tools/phase6/dry_run.py tables`. One seed of every in-process
run set of the matrix on at most three of its cells (46 run sets, 113 runs; `dry_run.py plan` lists the cells), the
timing run sets on two cells one at a time and unpinned (macOS has no `taskset`), then B1 and B2 on
`v2_open_yard_nav` on one stack. Runs: `experiment_runs/phase6/dryrun/`; tables: `experiment_runs/phase6/dryrun/tables/`.

- **The runs.** Every in-process run set ended with exit 0 and a summary per run. F2 reaches the goal in every cell it
  ran, at each of the four candidates. B5 alone reaches the open yard, the worker crossing and the unknown pallet and
  not the beam, the gap and the tilted beam. The four-joint profile does not pass the tilted beam (it has no tilt
  seeds). B1 reaches the open yard in 36.0 s. B2 ends 0.71 m off its goal there (a valid run, no contact; the smoke
  of Task 4 showed the same on two seeds, one of them aborted).
- **The switches (first pass).** Each variant's open-yard run differs from the main configuration's in its own
  switch: the candidates and the F2 ablations in the medium configuration's checksum (A4 four joints, A5 F1 and F3,
  A7 the contact margin, A14 no tilt seeds), A6, A8 and A9 in B5's configuration's checksum, A10 in the stop check's
  counters (none), B5 alone in the run's kind. A11 (no tracking model) and A12 (no worker policy) change the run and
  leave no checksum; their options are in the manifest. With `parallel_seeds: 4` the open yard's run has the same
  frames, except that every Plans header carries the seed lanes (`lanes`), as it must be. Without tilt seeds (A14) F2 does not pass `tilt_beam_nav`; with them
  it does, with a tilt seed solved in 11 cycles. No switch was found that does not run.
- **The tables.** All twenty table commands render with `--allow-incomplete` (the main tables, the pairs of F2
  against B5 alone, the four-joint profile and the twelve ablations, B1 against B2, the candidates, the transfer
  check's form, the tilt seeds, the timing tables), and the captions name what is short.
- **Timing on the Mac, unpinned (no result).** F2's solve p99 over the two timing cells: 73 ms (2.5 Hz, one worker),
  59 ms (2.5 Hz, four), 53 ms (5 Hz, one), 48 ms (5 Hz, four), against limits of 210 ms and 105 ms. B5's cycle with
  the stop check: p99 4.4 ms of the 20 ms period (`t_f2_25_1_perc`).
- **What broke** is in the table below (2026-12-11, "the dry run"): every baseline run was invalid at first, and the
  pair table failed on two run sets without a common cell.

## The whole-branch review (2026-12-11, before any run of record)

One Opus review of the branch from the tag to the dry run's commit. It found one critical problem (a run that never
started could count as a failed run), four important ones and fourteen minor ones; all are fixed or answered in the
table below (rows "the review"). What it checked and found right:

- **The recount.** Its own scripts over the dry run's summaries give the numbers of `main_core.md` (and all 32 rows
  of the seven main CSV files), of the pair tables of F2 against B5 alone and against the four-joint profile, and of
  the F2 timing table of `t_f2_25_1_perc` (the percentiles, the per-cell rows, B5's cycle, the load, the candidates'
  p99 values).
- **The matrix** matches the corpus and the design; each variant configuration differs from its base in its own
  keys only, and the loaders read every ablated key. The statistics' formulas are right. The timing record counts
  nothing twice.
- **The switch audit.** Shown in effect by a field of the log or the summary: A1 (the period), A2 (the lanes, no
  capped solve where one worker had 38), A4 (two wrist joints never move), A9 (10 and 30 stages), A10, A11, A12
  (off in the log's header), A13 (the run's kind), A14 (no tilt-seed row), both conditions, the stop check.
  Shown only as a changed run (the configuration is loaded, the fingerprint differs, no log field names the
  switch): A5 (F1, F3), A6, A7, A8. No evidence in the dry run: `--movers-no-yield` (no cut-in or walk-in cell
  ran) and the effect of A10 and A12 on behavior (no default run of the same condition on a worker cell to compare
  with). The rehearsal on the reference host runs every cell and closes these.
- **A3's premise, checked on a cell where the budget caps** (`v2_door_then_beam_nav`, seed 1, perceived; the Mac):
  the four-worker run and the one-worker run with `--iteration-budget 120` have one fingerprint once `lanes` is
  left out (`medium_diag.py fingerprint --drop lanes`); both reach in 84.3 s with no capped solve. The one-worker
  run at the budget of 30 is another run (105 of 161 cycles capped, 64.2 s). On the open yard no solve is capped at
  30, so the yard does not test the budget. Runs: `experiment_runs/phase6/a3check/`.

## Decided by the user (2026-12-11, at the pause)

- **The tilt table counts tilt seeds solved, not admitted**, and stays so. The log does not hold the admissions;
  logging them would change the planner's code. The table says so and gives a lower bound.
- **The transfer check flags contact runs at Fisher p < 0.05**, as it flags goals reached, and names every other
  difference in contact runs. Before, any difference was flagged; one contact run more on one host in a group of 40
  is likely by chance (p = 1.0).
- **The rule for F2's rate and `parallel_seeds` is loosened** ("if we can get 5 Hz on the PC then it is better").
  5 Hz, the design rate, is taken when it holds its timing limit and is not worse than 2.5 Hz; four workers must
  also be better in at least one set and condition (p < 0.05, not adjusted). "Worse" in a set and condition:
  significantly fewer goals reached (paired exact McNemar, Holm over the sets and conditions, p < 0.05) or
  significantly more contact runs (exact McNemar on the pairs' contacts, p < 0.05, not adjusted). The first version
  asked for a shown gain for the rate too, and each of the twelve sets and conditions could veto on one more
  contact run or an uncorrected "worse". The candidates' table prints every difference the rule judged. The user
  names the profile at checkpoint 1.
- **Three additions to the loosened rule, made after its review, for the user to check.** (a) "Worse" is also judged
  over all sets of a condition (the same two tests on all the condition's pairs, p < 0.05, not adjusted): four
  runs lost in each of the six sets is significant in no set and is a loss of 24 runs. (b) Four workers must
  reach more goals over all pairs than they lose, besides being better in a set: a gain in one set with a larger
  loss spread over the others is no gain. (c) 5 Hz with four workers differs from the tag in both switches and
  must also be not worse than the tag; each step being "not worse" than the one before does not show that.
- **The baselines run with no in-process run set beside them** (the review's I4, below). The design allowed sharing
  the machine; this costs wall time on the reference host. Sharing would need the stack probe of plan Task 10
  repeated under that load.
- **A baseline run still invalid after two reruns** counts as not reached in its cell's n; the caption names the
  number.

## Problems and decisions

| Date | Problem | Cause | Resolution |
|---|---|---|---|
| 2026-12-11 | A5 names "the f1-f3 record's cells"; that record names groups (door and R4 goal, gap, beam), not cells of the final corpus | the record was made on Phase 5B's corpora | A5 runs on the core's thirteen navigate cells (they hold the door and R4 cells) and the tightness set (the gap and beam cells) |
| 2026-12-11 | F1 and F3 are configurations on branch `f1-f3`, which is not merged | closed without a merge on 2026-12-01 | the two files are derived again from the shipped `medium.yaml`: F1 `bezier.segments: 50`, F3 `bezier.degree: 5` with `bezier.continuity: 4` (no code is needed: the basis is general) |
| 2026-12-11 | The four-joint profile and A4 would run the tilted cells twice (the final run's rows and the ablation's) | both name the same cells in the perceived condition | `a04_4joint` leaves the tilted cells out; its tilted rows are `final/f2_4joint_perc`'s |
| 2026-12-11 | The plan lists `dryrun` and `rehearsal` as stages of the run matrix | the matrix holds the run sets of record only | a dry run or a rehearsal is the same run set under another root with fewer seeds or cells (`run_sets.py --out-root DIR --seeds N --cells A,B`); the runner refuses `--seeds` and `--cells` under the root of the runs of record; the manifest records what ran |
| 2026-12-11 | A run-set name must be unique; the timing run sets would repeat the names of the run sets they time | one directory per condition | the timing run sets are named `t_<name>` (stage `timing`) |
| 2026-12-11 | The manifest cannot compare the commit: the tools and the records change during the phase | the commit covers more than the pipeline | a directory's manifest is compared on the campaign binary's checksum, the build type, the tree of `ros2_ws/src` (and whether it is dirty), the checksums of the configurations and the corpus, the host (CPU, machine, operating system, WSL), and the jobs and the pinning (and the governor) of a timing run set |
| 2026-12-11 | macOS has no `taskset`, so the Mac cannot pin a timing run | the Mac is not the reference host | `--pin none` is accepted and recorded; `timing.py` refuses such a run set as a result unless `--allow-unpinned`, and then marks the table "not pinned: no result" |
| 2026-12-11 | A resumed run set ran a crashed run again until it passed (Task 2's review) | the campaign tool resumes on the summary alone | a run that ended without a summary and was not interrupted is dead: it stays, counts as not reached and is not run again (`exit.json` per run, `--keep-dead`); an interrupted run (Ctrl-C, a kill, out of memory) is run again |
| 2026-12-11 | A4's four-joint profile differs from the shipped one in three keys, not two | `medium_4joint.yaml` also has `passage.tilt_seeds: []`: the mask does not plan wrist_1, so a tilt seed has no joint to tilt | A4 compares six joints with tilt seeds against four joints without; on the tightness set and the low passes its table names `a14_notilt` as the six-joint reference without tilt seeds |
| 2026-12-11 | A9's 10-stage variant also shortens the slack gate's resume check | at `dt_s` 0.1 the plan is 1.0 s long and the controller clamps the gate's resume horizon (2.0 s) to the plan | the configuration stays; the A9 table says that `b5_h10` resumes on a 1.0 s check |
| 2026-12-11 | The 1-minute load average at a run's start (`load.json`) is not zero on a quiet host | timing runs follow each other, so it holds the run before and the warm-up; on the Mac it is macOS's load, not the Docker VM's | the timing tables print the largest value with that caption; a quiet host reads about the binary's busy threads |
| 2026-12-11 | "Goals reached" had two meanings: the baselines' summary tool counts a run as won only without a contact, the in-process summaries count the goal alone | two tools from two phases | in the tables "reached" is the goal reached for every method (a baseline: the task succeeded); the contact runs have their own column (`tables.py`) |
| 2026-12-11 | A baseline's summary has no field for "no plan" | Nav2 reports a refused plan as an aborted task with the planner's error code (the door runs of spec 3: 207, the planner's time limit) | `no_plan` is a drive aborted with one of the planner's codes for "no route for this footprint" (206 goal occupied, 207 the time limit, 208 no valid path) before the robot drove 0.1 m; the planner's other codes (200 to 205: a fault of the stack) and a planner failure after driving are `not_reached` |
| 2026-12-11 | "Expected outcome met" needs a rule for each expected value | the corpus names four outcomes, a run has more ends | `reached`, `no_plan` and `blocked` are met by that outcome alone; `not_reached` is met by any end short of the goal; a baseline run still invalid after its reruns meets nothing and counts as not reached |
| 2026-12-11 | The rule for F2's rate and `parallel_seeds` says "in any set"; the runs have two conditions | the design names sets, not conditions | each set is judged in each condition (given, perceived) on its own; when 5 Hz misses its timing limit with one seed worker the rate is judged at four: against 2.5 Hz at four and against the tag's candidate (2.5 Hz, one worker), and it is taken only when both say so (four workers then stand); else the tag's rate stays. What "worse" and "taken" mean was loosened by the user on 2026-12-11 (above) |
| 2026-12-11 | A B5 cycle's time "with the stop check" also held the stop checks of the ticks before it in which the session held (a route search, a cancel, a back-off) | the stop checks' time was summed since the last B5 cycle, not within the cycle's own tick | the sum starts at the tick (`Session::execute_cycle`); a hold's checks are in the stop check's own layer alone |
| 2026-12-11 | The load of a timing run subtracted the scan's ray casting twice | the scan is cast inside the plant's step, whose time already holds it | the load is the process's CPU time over the wall time less the plant's step alone (`timing.py`) |
| 2026-12-11 | A table of record was checked against its own manifest: a rehearsal's run set (fewer cells, other seeds) passed as complete, and an interrupted run counted as a run that died | the manifest holds what was asked for, not what the matrix needs | a table is complete only when the run set is the committed matrix's (its cells, its seeds) and every run of it is there; a directory without a summary is a dead run only with an exit code on record that is no interrupt, and a dead run meets no expectation; `--allow-incomplete` names what is short in the caption and gives no result of the rule |
| 2026-12-11 | The run log holds the seeds F2 solved in a cycle, not the ones it admitted | with `seeds_per_cycle: 1` the admitted pose seeds are solved in turn | the tilt table counts the runs and cycles with a tilt seed solved and says so; a run with one solved is a run with one admitted, so the count is a lower bound (the user, 2026-12-11: it stays so) |
| 2026-12-11 | The tables put the p-values first | design 5.8 asks for effects and intervals first | the pair tables show the difference of the shares with Bonett and Price's 95 % interval, the unpaired tables with Newcombe's, before the p-values; the contact runs have a Wilson interval; the row over all sets is marked as outside Holm's family |
| 2026-12-11 | Ctrl-C did not stop the baselines' runner: the runs it cut were filed as crashed attempts (one of a run's three), their reruns began, and the rest of the queue ran on | the workers were threads the interrupt does not reach, and every call was filed as an attempt whatever ended it | a run the runner's stop cut is no attempt (the child's exit code, or a stop with no summary); the queue ends; SIGTERM is passed to the runs in flight as one SIGINT; the runner ends with 130 and goes on where it stopped when it is started again. The workers' ends are waited for on events: a `Thread.join` that an interrupt cut takes the thread for ended (Python 3.12), found by a test with a real child process |
| 2026-12-11 | A stack whose container was gone used up all three attempts of a run in seconds and drained the queue into runs "still invalid" | a call that left no run directory counted as an attempt | such a call is no attempt (the method never ran): the stack is left out, its run goes back to the queue, its console output is kept (`<run>.<stack>.not-started.log`); runs no stack made fail the runner (exit 1) and are named |
| 2026-12-11 | Two runners (two run sets, or two roots) could use the same stack; each run begins by stopping the stack's processes | the lock was per run set | a lock per stack (`experiment_runs/.stack-<container>.lock`), held for the runner's life; a stack another runner holds is left out, and the manifest's number of stacks is the number this runner has |
| 2026-12-11 | A run with a rerun owed (the runner stopped between an invalid attempt and its rerun) counted as "unresolved" and entered the tables as a finished run | one count for two states | `pending` (a rerun is owed: the run set is not finished, the tables leave the run out and call the set incomplete) apart from `unresolved` (invalid after the last rerun: not reached, meets nothing) |
| 2026-12-11 | A process of the stack that died under a run (Nav2, MoveIt) left a summary with clean pacing: a valid failure, against design 5.4 | the summary did not record it; Nav2's console output was not kept | the summary counts launch's "process has died" lines of the three logs with an exit code other than the stop's own (-2, -15) as `stack_process_deaths`; above 0 the run is invalid (`crashed`); `nav.log` is kept in the run directory. A goal Nav2 rejected in a mission (it had no robot pose) is invalid too (`goal_rejected`); in a navigate cell it already left no summary |
| 2026-12-11 | The baselines' manifest recorded the development container's build and image | the default container of `manifest.build_facts` | the first stack's; stacks that do not run one image are refused |
| 2026-12-11 | B3 and B4 did not pass the 1.05 m door of `v2_door_105_mission` on the plant: 0 of 6 runs (seeds 1 to 3 each); every run aborted the door drive in the lane at y 5.0 to 5.1 m (the wall is at 5.6 m), with the controller's "failed to make progress" (code 104) and no contact | the first drive ends 5 cm west of the door's centre line and 14 cm short (x 16.22 to 16.23, y 1.36, yaw 1.35 to 1.44 rad: inside Nav2's goal tolerance); the planner's path through the lane starts at that pose and keeps the offset (the robot follows it within 7 mm), which leaves 0.11 m to the lane's barrier, and the controller stalls | one `navigate` step to [16.275, 2.5, 1.5708] between the reconfiguration and the door drive (a 1 m drive in front of the lane): it ends at x 16.265 to 16.272, the door drive keeps 0.16 m to the static map, and 6 of 6 runs reach the goal in 62 to 64 s without a contact. Nothing but the steps changed. `v2_through_building_mission` stays as it is: 6 of 6 runs reach the goal as it stands (226 to 235 s, no contact, minimum clearance 0.147 to 0.150 m); its waypoint [16.275, 8.0] already lies on the centre line 2.4 m before the same door. Runs: `experiment_runs/phase6/door/` (`stock`, `aligned`, `tb_stock`), one stack on the Mac |
| 2026-12-11 | The dry run: every baseline run on the open yard was invalid (`crashed`, `stack_process_deaths` 1), three attempts each | the new count read MoveIt's console log in every run; a navigate cell starts no MoveIt, and the container still held the log of the last mission's, whose `move_group` ends its stop with a segmentation fault (exit code -11) | the count reads the logs of the processes the run started: Nav2's and the plant's, and MoveIt's in a mission alone (`run_nav_scenario.stack_process_deaths`); both runs are valid on the second try (the first tries are kept under `dryrun/first_try`) |
| 2026-12-11 | The dry run: the pair table failed (a division by zero) for F2 against the four-joint profile | the two run sets had no cell in common in the dry run, so the row over all sets had no pair | a row without a pair shows "-" for the difference |
| 2026-12-11 | The review (C1): a run that never started was filed as a dead run, kept, and counted as not reached in a table of record | `docker exec` on a stopped container exits 1, and any exit code that is no interrupt marked a run without a summary as dead; with the container gone every queued run failed in milliseconds | a dead run needs the run's log (the binary opens it when the session starts); a run that fails while its container does not run is no result and keeps no exit code; the queue stops there (`plant_campaign.py` exit code 3), and `run_sets.py` and `dry_run.py` stop with it; a resume with the container down says that the binary cannot be read |
| 2026-12-11 | The review (I1): a table could mix builds; its check of the tag could never fail | the tag is a constant of the tools; the binary's checksum and the source tree were compared on a resume only | a table refuses run sets of two campaign binaries or two trees of `ros2_ws/src` (the transfer check, over two hosts: the tree alone) and a run set made with uncommitted sources; the caption names the commit |
| 2026-12-11 | The review (M2): a run set made under another configuration with the same name, cells and seeds passed as the matrix's | the completeness check compared cells and seeds only | every field of the run set is compared with the matrix's, and the manifest's checksums (the corpus, the configurations) with the files of now; a baseline's options are the runner's (its real-time factor), which the caption names |
| 2026-12-11 | The review (I2): the plan's check of A3 could not pass (the fingerprints of a four-worker run and of the one-worker run at the budget of 120 always differ), and the open yard does not test the budget | a four-worker run writes `lanes` into every Plans header; no solve is capped at 30 on the yard | `medium_diag.py fingerprint --drop lanes` compares the logs without that field; the plan names `v2_door_then_beam_nav`; checked on the Mac (above) |
| 2026-12-11 | The review (I3): the dry run's tool was named as the rehearsal's, with one seed, three cells a run set and B1 and B2 on the yard only | the rehearsal of design 5.2 is every run set on every cell with two seeds and B1 to B4 | `dry_run.py run --seeds 2 --all-cells --baselines b1,b2,b3,b4` is the rehearsal (851 cells in process; the timing run sets keep two cells); the plan's Task 8 gives the commands, and both door missions are tried again there |
| 2026-12-11 | The review (I4): the number of stacks side by side is qualified with nothing else running, but in-process run sets could run beside the final baselines; a controller that misses its rate under load is not seen by the invalid-run rule | the controllers run on wall time; the rule reads the plant's late steps and stalls | the baselines take the host alone: a lock (`experiment_runs/.host.lock`) that the baseline runner and a timing run set hold alone and the other in-process run sets share; the record and the captions count the controller's loop-rate misses in the valid runs (a note, the rule is unchanged) |
| 2026-12-11 | The review (M3): a timing table did not check that its run set was complete, and did not show the frequency governor | the checks were in the candidates' table only | `timing.py table` refuses a run set short of the matrix's (`--allow-incomplete` shows it, marked) and a governor other than `performance`, and names the governor, the energy preference and the boost |
| 2026-12-11 | The review (M5): a baseline's contact and clearance covered the stack's whole life, some 20 s past the task's end (B1 on the yard: the smallest clearance 0.12 s after the end) | the plant records until the stack is stopped; an in-process run ends at its goal | a baseline's contact counts when its first contact is not after the task's end (the first contact's time is the plant's; a mission that ended in a reconfiguration has no end time and keeps its contact); a smallest clearance that fell after the end is kept as a lower bound and counted in the caption |
| 2026-12-11 | The review (M6): a death count the runner could not read passed as zero | `None` was read as no death | such a run is invalid (`deaths_unknown`) |
| 2026-12-11 | The review (M4, M11, M1): the main tables' median time had no interval; a pair of run sets under two conditions was accepted; a test fixed the matrix's profile to 2.5 Hz with one worker | design 5.8 asks for the interval; an ablation against the given runs changes two things; the profile is named at checkpoint 1 | the median time has its bootstrap 95 % interval; `tables.py pair` refuses two conditions without `--across-conditions` (RQ3); the test builds the matrix with the committed profile |
| 2026-12-11 | The loosened rule's review: 5 Hz slightly worse in every set was taken; four workers could be taken with a net loss; the rule could end at 5 Hz with four workers without a comparison with the tag; a candidate without a pair was taken | "worse" was judged in each set alone (four runs lost in every set is significant in none); "better" was one set at an unadjusted p while "worse" was Holm-adjusted; each step was "not worse" than the one before, which does not chain; no pair gave no row and so no veto | "worse" is also judged over all sets of a condition (not adjusted); four workers need more goals reached than lost over all pairs; 5 Hz with four workers is judged against the tag too; a condition without a pair stands against the change; the table prints the rows over all sets and the pairs with a contact on one side only (30 mutants of the rule caught) |
