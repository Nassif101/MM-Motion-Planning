# Perception phase: results

Design: [docs/superpowers/specs/2026-11-28-perception-design.md](../../superpowers/specs/2026-11-28-perception-design.md).
Plan: [docs/superpowers/plans/2026-12-01-perception.md](../../superpowers/plans/2026-12-01-perception.md).
Corpus: [corpus_perception.json](corpus_perception.json); runner: [ensembles.sh](ensembles.sh). Run directories are
git-ignored and local (`experiment_runs/perception/<NAME>/<set>`).

All runs: MuJoCo plant, realistic mode, F2 + B5 at 5B's shipped defaults (`tilt_w200`), the 2.5 Hz profile, seeds 1-20
per cell, `--prediction --seed-detail --diagnostics`. "Reached" is the whole goal script where a cell has one (the
door set), otherwise the goal.

## Task 0: the given baselines (2026-12-01, main 6bc7f2f's code)

`ensembles.sh given base_given`: the planners get every scenario obstacle and mover as ground truth (today's
behaviour). 520 runs, **0 contact runs**.

| Set | Cell | Reached | Median time (s) | Smallest plant clearance (m) | Contact runs | Not reached |
|---|---|---:|---:|---:|---:|---|
| statics | v2_door_then_beam_nav | 18/20 | 54.0 | 0.042 | 0 | 2 stalled |
| statics | v2_gate_right_swing_nav | 20/20 | 37.0 | 0.083 | 0 | |
| statics | v2_low_beam_123_nav | 20/20 | 41.0 | 0.039 | 0 | |
| statics | v2_low_beam_130_nav | 20/20 | 40.7 | 0.141 | 0 | |
| beams | e3_beam_straight_1 | 20/20 | 40.7 | 0.121 | 0 | |
| beams | e3_beam_straight_2 | 20/20 | 40.9 | 0.113 | 0 | |
| beams | e3_beam_straight_3 | 20/20 | 41.4 | 0.042 | 0 | |
| beams | e3_beam_straight_4 | 20/20 | 41.2 | 0.043 | 0 | |
| beams | e3_beam_turn_1 | 20/20 | 35.5 | 0.117 | 0 | |
| beams | e3_beam_turn_2 | 20/20 | 35.5 | 0.112 | 0 | |
| beams | e3_beam_turn_3 | 20/20 | 35.6 | 0.084 | 0 | |
| beams | e3_beam_turn_4 | 20/20 | 36.4 | 0.043 | 0 | |
| gaps | e3_gap_straight_1 | 20/20 | 42.0 | 0.061 | 0 | |
| gaps | e3_gap_straight_2 | 20/20 | 43.1 | 0.041 | 0 | |
| gaps | e3_gap_straight_3 | 19/20 | 44.2 | 0.033 | 0 | 1 timeout |
| gaps | e3_gap_straight_4 | 16/20 | 47.7 | 0.020 | 0 | 4 timeouts |
| gaps | e3_gap_turn_1 | 20/20 | 37.6 | 0.044 | 0 | |
| gaps | e3_gap_turn_2 | 20/20 | 37.5 | 0.045 | 0 | |
| gaps | e3_gap_turn_3 | 20/20 | 38.8 | 0.044 | 0 | |
| gaps | e3_gap_turn_4 | 20/20 | 40.7 | 0.049 | 0 | |
| door | r4_from_c1 | 20/20 | 87.7 | 0.047 | 0 | |
| door | r4_from_east | 14/20 | 140.4 | 0.041 | 0 | 3 script (R4 reached, the hallway goal not), 2 stalled, 1 timeout |
| door | r4_from_west | 20/20 | 120.1 | 0.038 | 0 | |
| workers | v2_worker_crossing_nav | 20/20 | 36.6 | 0.557 | 0 | |
| workers | v2_worker_late_crossing_nav | 20/20 | 38.8 | 0.118 | 0 | |
| workers | v2_worker_stops_in_lane_nav | 12/20 | 57.8 | 0.046 | 0 | 8 timeouts |

Totals: statics 78/80, beams 160/160, gaps 155/160, door 54/60, workers 52/60.

- The gaps (155/160, the four 0.42 m `straight_4` misses and one `straight_3`) and the door (54/60 by the whole script)
  equal Phase 5B's closing `tilt_w200` ensembles run for run in their counts: the baseline is 5B's.
- The three worker cells had never run on the plant. Given the worker's true position, B5 passes both crossings in
  every run; the worker who stops in the lane is passed in 12 of 20 runs and the rest time out behind it (the
  late-crossing and stopped-worker behaviour is 5C's subject, not perception's).
- The statics set's given baseline is rerun after Task 1 for the cells on lattice routes with scenario obstacles in
  the route planner's band (the comparability note below), and `v2_unknown_pallet_nav` is added to it.

### The lidar does not change a run

`e3_gap_turn_2`, seed 3, with and without `--lidar`: every frame but the Scan frames is byte-identical (the non-scan
fingerprint equals the reference log's, 2293 frames); the log grows from 0.7 MB to 44 MB with 366 Scan frames. So the
given runs take no lidar, and the perceived runs log every 100th scan (`--scan-decimation 100`; the perception
consumes every scan). With full Scan frames the phase's ensembles would not fit the host's disk.

### Reference logs

`tools/plant/check_reference_logs.py` reruns the three runs of `docs/experiments/phase5b/reference_logs.json` and
compares their fingerprints: EQUAL on this build (before any change of this phase).

### Problems, causes, resolutions (Task 0)

| Problem | Cause | Resolution |
|---|---|---|
| A lidar run's log is about 44 MB (0.7 MB without); 520 such runs do not fit the 12 GiB free | every scan's 20 000 points are written as a Scan frame | given runs without the lidar (shown not to change a run); `--scan-decimation` for perceived runs (Task 1) |
| No corpus cell has an unknown obstacle the route planner can see | the route map's band is 0.02-0.60 m: the beams are overhead, the right-swing gate's shelf starts at 0.75 m, the gate posts and walls stay known | a new cell `v2_unknown_pallet_nav` (a pallet on the ground on a straight yard route), added in Task 1 |
| A second full build in a git worktree would not fit the disk | the ROS build lives in Docker volumes of the main checkout | the branch `perception` is checked out in the main checkout; the worktree was removed |

## Comparability log

| Date | Change | Affects |
|---|---|---|
| 2026-12-01 (Task 1) | With generated (lattice) routes the route planner's map now includes the scenario's obstacles inside its 0.02-0.60 m band (given: all of them; perceived: the known ones). Before, generated routes saw the static site map only. | Lattice runs of scenarios with obstacles in that band (`v2_gate_right_swing_nav`, `v2_door_then_beam_nav`: the gate's posts and walls). No reference log and no cell without such obstacles changes (R4's door set has none; overhead beams are outside the band). |
| 2026-12-01 (Task 1) | Scenario obstacles may carry `known: false` (the beams, the right-swing gate's shelf, the new pallet). The given condition, the ROS nodes and Unity ignore it. | The perceived condition only. |
