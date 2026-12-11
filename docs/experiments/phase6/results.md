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

Stage 0 on the Mac (plan Tasks 1 to 7) is in progress. The runs of record start when the reference host is ready.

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
| 2026-12-11 | The rule for F2's rate and `parallel_seeds` says "in any set"; the runs have two conditions | the design names sets, not conditions | each set is judged in each condition (given, perceived) on its own: worse in none, better in at least one, no more contact runs in any; when 5 Hz misses its timing limit with one seed worker the rate is judged at four: against 2.5 Hz at four and against the tag's candidate (2.5 Hz, one worker), and it is taken only when both say so (four workers then stand); else the tag's rate stays |
| 2026-12-11 | A B5 cycle's time "with the stop check" also held the stop checks of the ticks before it in which the session held (a route search, a cancel, a back-off) | the stop checks' time was summed since the last B5 cycle, not within the cycle's own tick | the sum starts at the tick (`Session::execute_cycle`); a hold's checks are in the stop check's own layer alone |
| 2026-12-11 | The load of a timing run subtracted the scan's ray casting twice | the scan is cast inside the plant's step, whose time already holds it | the load is the process's CPU time over the wall time less the plant's step alone (`timing.py`) |
| 2026-12-11 | A table of record was checked against its own manifest: a rehearsal's run set (fewer cells, other seeds) passed as complete, and an interrupted run counted as a run that died | the manifest holds what was asked for, not what the matrix needs | a table is complete only when the run set is the committed matrix's (its cells, its seeds) and every run of it is there; a directory without a summary is a dead run only with an exit code on record that is no interrupt, and a dead run meets no expectation; `--allow-incomplete` names what is short in the caption and gives no result of the rule |
| 2026-12-11 | The run log holds the seeds F2 solved in a cycle, not the ones it admitted | with `seeds_per_cycle: 1` the admitted pose seeds are solved in turn | the tilt table counts the runs and cycles with a tilt seed solved and says so; a run with one solved is a run with one admitted (open for the user: whether the admissions themselves are needed) |
| 2026-12-11 | The tables put the p-values first | design 5.8 asks for effects and intervals first | the pair tables show the difference of the shares with Bonett and Price's 95 % interval, the unpaired tables with Newcombe's, before the p-values; the contact runs have a Wilson interval; the row over all sets is marked as outside Holm's family |
