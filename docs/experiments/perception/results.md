# Perception phase: results

Design: [docs/superpowers/specs/2026-11-28-perception-design.md](../../superpowers/specs/2026-11-28-perception-design.md).
Plan: [docs/superpowers/plans/2026-12-01-perception.md](../../superpowers/plans/2026-12-01-perception.md).
Corpus: [corpus_perception.json](corpus_perception.json); runner: [ensembles.sh](ensembles.sh). Run directories are
git-ignored and local (`experiment_runs/perception/<NAME>/<set>`). Kept since 2026-12-07 (disk space): the final sets
`p_final`, `g_stop2`, `g_workers_stop2`, `g_stress2`, the map-error sets `p_maperr`, `p_maperr_nocheck`, `g_maperr`, the
whole-branch review's reruns and controls (`g_workers_stop3`, `g_stress3`, `p_workers7`, `p_stress4`, `p_control`,
`g_control`) and `refcheck_wbr`. The raw logs of the other directories named below were deleted; their numbers are
the ones recorded here.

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
fingerprint equals the reference log's, 2293 frames); the log grows from 0.7 MB to 44 MB with 366 Scan frames. The
same holds for a cell with a mover on lattice routes (`v2_worker_crossing_nav`, seed 2: 2298 equal frames, 366 Scan
frames; Task 0-1 review). So the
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
| 2026-12-01 (Task 1) | With generated (lattice) routes the route planner's map now includes the scenario's obstacles inside its 0.02-0.60 m band (given: all of them; perceived: the known ones). Before, generated routes saw the static site map only. | Lattice runs of scenarios with obstacles in that band (`v2_gate_right_swing_nav`, `v2_door_then_beam_nav`: the gate's posts and walls; `v2_unknown_pallet_nav` given). A scenario whose obstacles are all outside the band (the overhead beams) keeps the map's grid, its revision and its routing fingerprint: no reference log and no such run changes, byte for byte (Task 0-1 review M1). The campaign tool's resume check compares a lattice run's route additions with the scenario's and the condition's (review I1): a run from before this change is stale where the scenario has obstacles in the band. |
| 2026-12-01 (Task 1) | Scenario obstacles may carry `known: false` (the beams, the right-swing gate's shelf, the new pallet). The given condition, the ROS nodes and Unity ignore it. | The perceived condition only. |

## Task 0-1 review (2026-12-02)

Review by a separate reviewer (0 Critical, 2 Important, 9 Minor); every finding checked against the code first.

| Problem | Cause | Resolution |
|---|---|---|
| Half of the map-error cells would have measured nothing | the corpus moved `brace_left` by dy in the four `e3_gap_turn_*` cells too, where the braces lie along x and the route runs north between them: a slide along the route | the turn cells move it +x; `tools/plant/test_perception_corpus.py` checks that every map-error cell narrows its gap by its size |
| A resumed lattice campaign would skip runs made before Task 1 and rerun new ones forever | the resume check compared each run's whole routing record with a fingerprint taken without a scenario, and since Task 1 the record's route additions depend on the scenario and the condition | the additions are compared with the scenario's own (`route_additions`), the rest with the fingerprint |
| A lattice run under an overhead beam got a new grid revision although nothing was added | every passed obstacle counted as an addition, in or out of the band | obstacles outside the band are neither added nor listed |
| A run's header did not record its condition; `--stop-check` was accepted and ignored | not written; the flag was parsed ahead of Task 7 | the Hello's config carries `perception`, `map_error`, `stop_check`; the session refuses the stop check until Task 7 |
| `--map-error a:0.01,-0.03,5` was read as dy = 5 | prefix parsing | the two numbers must be the whole text |

In the perceived condition a run's `min_clearance_m` is measured against the planners' world, which lacks what they
were not told: only `plant_min_clearance_m` compares across conditions (review M6).

## Tasks 2-3: the filters and the voxel layer on the plant's scans (2026-12-02)

Fixtures: `mobile_manipulator_campaign/test/test_perception_frames.cpp` (realistic plant, sweep scans; the points'
ground-truth classes are read by the test only, to judge the filters). About 10 000 returns a scan (20 000 rays).

| Check | Run | Result |
|---|---|---|
| Frames and stamps | the E3 gap's braces while the robot accelerates towards them | every brace return within 0.10 m of its box in the map frame, more than 99 % within 0.06 m |
| Self-filter | the low beam (the arm lowers the panel while the base drives): 469 182 robot and 112 137 panel returns | survivors per tolerance: 0.03 m 2.8 %, 0.06 m 0.02 %, 0.08 m and above none; the filter takes nothing from the site, the beam or the ground up to 0.12 m (15 beam returns at 0.15 m). **Tolerance set to 0.10 m (5 sigma)** |
| Known world | R4 from the spine (1500 cycles): 934 928 site returns | 448 lie beyond the 0.06 m map tolerance (0.05 %); none becomes a confirmed voxel, no box is exported |
| Standing still | 12 s in the hallway beside R4's door; 12 s in the open yard | no robot or panel return survives; no voxel confirmed, no box |
| Unknown obstacle | the pallet of `v2_unknown_pallet_nav` | more than 90 % of its returns survive; the exported boxes lie on the pallet within a voxel and the noise |
| Time | `Perception::update` on these scans | p50 1.7 ms, p99 about 2 ms a scan (budget 30 ms; the gate is taken on the campaigns) |

### Problems, causes, resolutions (Tasks 2-3 and their review)

| Problem | Cause | Resolution |
|---|---|---|
| 2.8 % of the robot's own returns survived the self-filter | the tolerance (0.03 m) was 1.5 sigma of the range noise | 0.10 m, set from the table above |
| A voxel could be confirmed from stray returns of a known wall | the range noise is an unbounded Gaussian: 0.135 % of a wall's returns lie more than 3 sigma in front of it, and close to a wall a voxel sees dozens of rays a scan | a scan hits a voxel only when its returns there are at least a tenth of the rays that reached it; five hit scans within the streak |
| Rays beside a surface could clear the surface's own voxels | at range a voxel gets less than one return a scan, while rays pass through its empty part every scan | clearing needs three pass scans since the last hit AND a last hit one second old; rays clear only up to 0.10 m before their end |
| A confirmed obstacle would be forgotten where the robot cannot see it (under a beam the panel almost touches; the blind zone; a shadow) | decay ran on time alone | decay counts scan time in view without a hit; a voxel no ray reaches is neither cleared nor forgotten |
| Over the box cap the whole layer was coarsened | one global grid factor | the places with the most boxes are coarsened tile by tile; faces elsewhere stay exact |
| The layer's records grew for the whole mission | freed voxels were kept | a freed voxel's record is dropped after decay_s |

## Checkpoint 1: unknown static obstacles through the lidar (2026-12-02)

`ensembles.sh perceived p1` against `ensembles.sh given base_given` (the statics set's given runs redone on this code
for the cells Task 1 changed: the gate, door then beam, the pallet; the campaign tool's resume check kept the 40
low-beam runs and redid 60). Realistic plant, seeds 1-20, 5B's shipped defaults. Perceived: `--perception perceived
--lidar`; the unknown obstacles (`known: false`) reach B5, F2 and the route planner through the lidar only. Stop check
off (slice 2). Tables: `python3 tools/plant/perception_stats.py table --given ... --perceived ... --gate`.

**Gate (anti-goals 1, 2, 3, 5): passed.** 480 perceived runs, **0 contact runs**, **0 phantom boxes**; no cell
significantly worse than given; reference logs EQUAL x3; the perception package links neither the plant nor MuJoCo
(labels cannot reach it). Perception time: p99 at most 16.6 ms a scan in the worst run (budget 30 ms), 0 runs over it.

### Unknown statics (lattice routes)

| Cell | Given | Perceived | p | Contact runs | Not reached | Median time given / perceived (s) | Smallest plant clearance, perceived (m) | Routes blocked | Phantoms | Detection delay (s) | Perception p99 (ms) |
|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|
| v2_door_then_beam_nav | 20/20 | 18/20 | 0.244 | 0 | 2 stalled | 52.8 / 55.5 | 0.036 | 0 | 0 | 2.32 | 7.76 |
| v2_gate_right_swing_nav | 20/20 | 20/20 | 1.000 | 0 | | 36.9 / 37.0 | 0.082 | 0 | 0 | 2.12 | 16.64 |
| v2_low_beam_123_nav | 20/20 | 20/20 | 1.000 | 0 | | 41.0 / 41.3 | 0.085 | 0 | 0 | 2.12 | 3.67 |
| v2_low_beam_130_nav | 20/20 | 20/20 | 1.000 | 0 | | 40.7 / 41.4 | 0.111 | 0 | 0 | 2.12 | 4.28 |
| v2_unknown_pallet_nav | 20/20 | 20/20 | 1.000 | 0 | | 44.4 / 43.7 | 0.297 | 20 | 0 | 2.12 | 6.14 |
| **all** | 100/100 | 98/100 | | 0 | | | | | | | |

- The pallet: in every perceived run the first route ran through it, was found blocked once the lidar had confirmed
  it, and was re-planned (20 of 20 routes invalidated once); all 20 reach the goal.
- Given, door then beam is now 20/20 (18/20 in Task 0): since Task 1 the route planner sees the gate's posts and walls.
- The detection delay (first lidar return to the first box in the planners' world) is the confirmation time plus the
  latency: 2.1-2.3 s.

### E3's beam cells, the beam unknown (their own scenario routes)

| Cell | Given | Perceived | Contact runs | Median time given / perceived (s) | Smallest plant clearance, perceived (m) | Detection delay (s) | Perception p99 (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|
| e3_beam_straight_1 (1.25 m) | 20/20 | 20/20 | 0 | 40.7 / 41.1 | 0.104 | 2.12 | 4.07 |
| e3_beam_straight_2 (1.23 m) | 20/20 | 20/20 | 0 | 40.9 / 41.2 | 0.085 | 2.12 | 3.94 |
| e3_beam_straight_3 (1.21 m) | 20/20 | 20/20 | 0 | 41.4 / 41.7 | 0.115 | 2.12 | 4.27 |
| e3_beam_straight_4 (1.19 m) | 20/20 | 20/20 | 0 | 41.2 / 41.4 | 0.077 | 2.12 | 4.26 |
| e3_beam_turn_1 | 20/20 | 20/20 | 0 | 35.5 / 36.1 | 0.161 | 2.12 | 4.28 |
| e3_beam_turn_2 | 20/20 | 20/20 | 0 | 35.5 / 35.7 | 0.093 | 2.12 | 4.95 |
| e3_beam_turn_3 | 20/20 | 20/20 | 0 | 35.6 / 35.8 | 0.127 | 2.12 | 4.99 |
| e3_beam_turn_4 | 20/20 | 20/20 | 0 | 36.4 / 36.0 | 0.094 | 2.12 | 4.95 |
| **all** | 160/160 | 160/160 | 0 | | | | |

The perceived beam is passed with more room than the given one (smallest plant clearance 0.08-0.16 m against 0.04-0.12
m given): the boxes are conservative to the voxel and, while the layer is over the box cap, to the coarsened export
(corrected 2026-12-04: the export coarsens the tiles with the most boxes, near or far; range plays no part).

### Nothing unknown: the phantom check (gaps: braces known; door: R4 from the hallway)

| Set | Given | Perceived | Contact runs | Boxes exported | Phantoms | Perception p99, worst run (ms) |
|---|---:|---:|---:|---:|---:|---:|
| gaps (8 cells, 160 runs) | 155/160 | 155/160 | 0 | 0 | 0 | 4.90 |
| door (3 cells, 60 runs) | 54/60 | 54/60 | 0 | 0 | 0 | 9.34 |

Cell for cell the perceived runs equal the given ones: the same counts, the same median times, the same smallest
clearances (the gap cells' 0.020-0.061 m, the door's 0.038-0.047 m). In 220 runs the perception exported no box at all:
with nothing unknown in the scene it changes nothing.

### Open at the checkpoint

| Item | What | Proposal |
|---|---|---|
| Door then beam 18/20 | 2 stalled runs in the perceived condition (given 20/20; not significant, p = 0.24) | look at the two runs before slice 2; likely the beams' conservative boxes behind the gate |
| Box cap | 173 of 260 runs with an unknown obstacle reach the 64-box cap at some time (corrected 2026-12-04; first written as every run), where the export coarsens; three turn cells exported 65-70 boxes | the cap check counts per tile, the final merge can differ by a few: fix (keep the per-tile boxes when the joint merge has more); consider the cap's value with B5's 8-pair budget |
| New cell | `v2_unknown_pallet_nav` was added (no existing cell had an unknown obstacle in the route planner's band) | keep in the statics set |
| Voxel rule | reworked after the review (hit share, clearing on sustained evidence, decay in view only), self tolerance 0.10 m from data | recorded above; no ruling needed unless the user objects |

### Problems, causes, resolutions (Tasks 4-5)

| Problem | Cause | Resolution |
|---|---|---|
| Every route-map change would stop the robot to re-plan | the goal manager's environment update always returned an active goal to planning | `update_environment(environment, replan)`: the session re-plans only a route the new map blocks |
| A new goal's executor lost the perceived obstacles | each executor starts from the known world | the feed writes the current boxes to the world every cycle |
| One obstacle needed 24 to 416 boxes and hit the cap | range noise leaves the confirmed voxels ragged | gaps of at most two voxels between confirmed voxels are filled before the merge (6 to 118 boxes) |
| Wall time in a frame would break byte-identical reruns | the plan put the pipeline's milliseconds into the State header | counts in the frames, time in the summary only |

### The two door-then-beam stalls (2026-12-02)

`v2_door_then_beam_nav`, perceived, seeds 7 and 9 (`medium_diag.py seeds`): the cell asks for the panel on edge through
the 1.05 m gate and, 1.3 m behind it, under a 1.23 m beam; given exact boxes its smallest plant clearance is 0.04 m.

| Seed | Where it stalls | F2's plans there |
|---|---|---|
| 7 | at the beam (x 0.14, past the gate) | infeasible in 161 of 235 cycles; the deepest pair is a wrist link or the panel against a `perceived/*` box of the beam, 0.055-0.086 m inside F2's margin |
| 9 | before the gate (x -1.51), turned | infeasible in 141 of 213 cycles; every posture is blocked at a gate post once the lowered pose the beam needs is added (`left+lowered+blocked`) |

Cause: the perceived beam is the true beam plus up to a voxel (its underside at 1.20 m for a true 1.23 m) and the
noise shell; the pose that clears the true beam by a few centimetres no longer fits. This is the perception's cost in
the phase's tightest sequencing cell (2 of 20, p 0.24), as accepted in the design; not tuned. The box cap's
coarsening is not shown as the cause: 17 of the cell's 18 perceived runs that reached the cap reached the goal, and
seed 9 never came near the cap.

Observed beside it: the perceived boxes' names change often (ids above 400 within one run): a box keeps its name only
while it overlaps its predecessor most, and the ragged voxel set is re-merged into different boxes from scan to scan.
The names reach the records (the diagnostics' deepest pair) and B5's depth guard, which keeps its references per
obstacle name but is off by default (`slack_gate_depth_guard_m: -1`; corrected 2026-12-04, first written as if it
were on). So the renaming does not reach the planners in these runs. Naming by region instead of by box is needed only
if a per-name state is switched on.

The box cap's overflow (65-70 boxes in three turn cells) is fixed (commit ae5dbf2).

## Task 6: the stop check qualified on the plant (2026-12-02)

`mobile_manipulator_campaign/test/test_stop_check_qualification.cpp`: a generated-route session on the realistic
plant drives, its goal is cancelled (the same controlled hold a refused command gets), and the plant's travel until it
is at rest is compared with the stop check's own sweep from the state at the cancel. The check's bounds are those
`stop_check_config` derives: the control period (0.02 s) plus the profile's command delay (0.03 s), the envelope's
decelerations (0.5 m/s², 1.0 rad/s²), B5's arm hold.

| Axis | Braking from | Seeds | Result |
|---|---|---:|---|
| Base | 0.15, 0.25 m/s and the cruise (at most 0.26 m/s on these routes) | 10 each | the check's sweep longer by at least 0.015 m; no substep contact |
| Yaw (a turn in place) | 0.2 and 0.4 rad/s (up to 0.43) | 10 each | longer by at least 0.015 rad |
| Arm (the right-swing gate's swing) | 0.10-0.12 rad/s, against the arm reference | 10 | within 2 mrad of the plant (about 3 mm at the panel corner; corrected 2026-12-04, first written as 2 mm) |

| Problem | Cause | Resolution |
|---|---|---|
| The arm's reference travelled about 0.012 rad more than the check assumed (0.027-0.033 rad from 0.1 rad/s against 0.015-0.020) | the check braked each joint at its own limit; B5's hold (`safe_arm_hold`) stops all joints together over at least 0.5 s | the check's arm sweep is the hold's stop: T = max(0.5 s, the largest \|v\|/qdd_max), each joint travelling v T / 2 |
| A contact between two 50 Hz samples would go unnoticed in a qualification | the plant's ground truth is taken at the samples | `Plant::substep_contacts` counts the physics substeps with a robot contact |
| The base brakes from at most 0.26 m/s in these tests | the envelope's top speed is 0.3 m/s and F2 drives the route at 0.8 of it (corrected 2026-12-04; first written as a 0.4 m/s cruise the plant does not reach) | the commanded cruise is covered; Task 6b widens the qualification to the speeds the given ensembles measure (the arm's swing pushes the wheeled base to 0.46 m/s under a 0.2-0.3 m/s command) |

Measured cost of the check: p99 2.1 ms a call at R4's door with the site's 604 boxes (control period 20 ms).

## Task 6b: before the stop check is wired (2026-12-04)

The perception and plant reviews of 2026-12-02 were checked against the code and the run logs; what held is fixed here
(plan, Amendment 1). Steps still open are marked.

### The stop check qualified at the speeds the stack produces

Measured first from the given ensembles' logs (540 runs, 1.4 million cycles): every arm joint's reference reaches its
0.6 rad/s limit at some time (a joint at 0.5 rad/s or more in 0.53 % of the cycles). B5 never commands more than the
envelope's 0.3 m/s, but the measured base speed reaches 0.46 m/s: the realistic plant drives the base through its wheels'
contact, and a fast arm swing pushes it (door then beam seed 5 at 46.3 s: 0.459 m/s while turning at 0.235 rad/s, a
joint at 0.42 rad/s; no contact in those cycles). The stop check sweeps from the executed speed where it exceeds the
command.

The qualification (`test_stop_check_qualification.cpp`, rewritten in step 6b) takes the check's bounds from the session
itself (`Session::stop_check_config`: B5's configuration after the plant's tracking-model substitution, the bench's
limits, 0.02 s plus the profile's 0.03 s command delay) and compares the plant with the check's own sweep of the hold
(`mmm::hold_path`). The plant stops its turn much sooner than the check's yaw braking for the distance it drives, and
brakes its speed harder, so its stop runs straighter than the swept turn. The check therefore sweeps a turning start
twice, with its turn and with its turn stopped at once, and near an obstacle (within the margin plus 1.6 m times half
the turn) three stops between as well (the turn's motion scaled to 1/4, 1/2, 3/4): a stop between two swept ones is not
covered by construction, and against the two alone the plant's stops left them by up to 8 mm. The base is compared by
body points: the corners of the robot's collision boxes (the arm at its pose at the hold), in plan view, against the
same points along any of the five sweeps. The joints are compared at their extremes over the hold: each joint (a moving joint ahead along its reference's direction and
back from where it stood, a joint at rest, below 1 mrad/s, any motion). The plant's travel beyond the sweep, summed at
the robot's farthest point (1.6 m for the yaw and every joint), must stay within 5 mm, half the check's 1 cm margin
(the other half is also the sweep's sampling allowance: it judges distances 2 cm of travel apart). A joint's lever is
the most a panel corner moves per radian of it (from the arm's Jacobian at the hold), the yaw's 1.6 m.

| Case | Braking from | Runs | Travel beyond the check's sweep, worst |
|---|---|---:|---|
| Base, the open yard | 0.15, 0.25 m/s and the cruise (to 0.26 m/s) | 30 | 1.7 mm (the arm's: a wrist joint deflects while the base brakes) |
| Yaw, a turn in place | 0.2 and 0.4 rad/s (to 0.43) | 20 | 3.0 mm (most of it the arm's: joint 2 deflects 1.0 mrad at a 1.01 m lever while the turn brakes) |
| Arm, the right-swing gate | a joint at 0.1 rad/s | 10 | 1.6 mm |
| Arm, door then beam | a joint at 0.3 rad/s (seeds 1-10), 0.5 (seeds 4, 6, 8, 14, 19), 0.6 (seed 14) | 16 | 0.7 mm |
| Base, yaw and arm while the arm pushes the base | door then beam: seeds 1, 6, 7, 17 at a joint of 0.4 rad/s and the base above 0.30 m/s; seed 5 at 46.3 s (0.459 m/s, yaw -0.235); seed 6 at 41.8 s (0.381, 0.190, a joint at 0.50); seed 14 at 31.9 s (0.314, a joint at 0.60); the worker cell's seed 15 at 74.6 s (a joint at 0.60 while turning at 0.16 rad/s, nearly at rest) | 8 | 2.9 mm, the base's (8.0 mm against the two sweeps alone: door then beam seed 6 at 41.8 s) |

No substep contact in any case. What the check does not model takes the most: stops between its swept ones, the base's
drift across its heading against the map's sideslip (1.9 mm left where the map predicts 7 mm right at 0.459 m/s) and
the arm's deflection while the base brakes (the check keeps resting joints still; joint 2 deflects 1.0 mrad). The
tightest case leaves 2 mm of the 5 mm. Cost: about 2.75 ms a call with the two sweeps; at R4's door, where an obstacle
is near and the three between run, p50 7.1 and p99 about 9 ms; an opposing command there (7 sweeps) p50 8.6 ms, and up
to 10 sweeps, about 12 ms, when both of its starts come near (B5's period is 20 ms). The robot's own clearance and the
floor's do not call the stops between. Task 7 measures the cost in the loop. The yaw the check sweeps before and after step 6b's fix (below), against the plant: door
then beam seed 7 (0.079 rad/s) 4.5 and 7.3 mrad against 4.3; seed 5 (-0.235 rad/s) 32.7 and 39.8 against 24.7; a turn
in place at 0.43 rad/s 101 and 115 against 73. The plant brakes its yaw faster than the check's 1 rad/s², so the
qualification passes either way; a unit test pins the fix (`StopCheck.AnExecutedTurnIsTheRobotsMotionNotACommand`).

The e3 straight gap's strongest moment (seed 14 at 97.1 s: 0.399 m/s, yaw 0.207, a joint at 0.6) runs on a recorded
route, which a cancel cannot hold, and the lattice runs have that combination only near rest
(`tools/plant/stack_extremes.py --min-arm 0.55 --min-yaw 0.15`: 3 runs, at most 0.061 m/s): a fast arm while turning
at speed is not qualified. The cases' seeds and moments hold for the closed loop as it is: a change to F2, B5 or the
routing, or another host, can move them (the test then says so; `stack_extremes.py` measures them again).

### The route layer (step 1, four review rounds)

The route planner's map follows the perception's layer (Task 4). Since Task 6b (commits da110bcd, d65b6f50, a485a155,
cff3c27d):

- The robot's own footprint (grown 1.77 cm) at its yaw is left out of the map, so a re-plan never starts inside an
  obstacle confirmed late.
- At a search's start, also the cells its footprint sweeps in the turn in place to the heading Smac starts from (the
  nearest of the lattice's 16, up to 13.3 degrees away) and to the bin its collision checker tests that at (72 bins;
  the bin is taken in double and handed over as a float, so only the 26.57-degree family is truncated: 26.57 is tested
  at 25), once at the robot's place and once at its cell's centre (Smac's position, up to 3.5 cm off). That reaches up
  to about 16.7 cm beyond the hull, 22 cm counting whole cells, against B5's 0.12 m base margin.
- The cells the search found Occupied in that band, and a ring of one voxel around them in the band, stay out of the map
  while the robot is on its route's start part (the leading motions whose sweep touches them; 0.18 m beside a body in
  the tests); when it passes the part's end the map is built without them and the route is checked again.
- A layer that blocks the tracked route re-plans it. A blocked adoption connector is re-planned at most 3 times from one
  place, and for at most 12 s of simulated time per goal (1.84 s of braking from 0.46 m/s at 0.25 m/s², three searches
  of up to 2.2 s, the longest planning hold of checkpoint 1's 240 perceived searches, and 1.5 s of settling).
- Routing: the re-plan around a refused segment raised the blocking cell's free neighbours to lethal; beside the start
  some are cells Smac tests the start's first motions on, and the re-plan ended start_occupied. Marks that leave the
  start no valid first motion are no longer made. 120 probed poses beside a body, run to the goal: 100 reached / 17
  start_occupied / 1 rejected / 2 other before, 117 / 0 / 1 / 2 after (no pose worse). In the given condition it changes
  only re-plans that ended start_occupied: 2 of 15327 recorded summaries, both 5B variant runs, none in the baselines.

Cost on the pallet cell (seed 1): 25 layers, 3.5-5.2 ms p50 a layer (at most about 20 ms on a hot host), one planner
rebuild of about 130 ms for the search after a layer; the start part's computation 1.2 ms beside a body.

Recorded, not fixed (I-C's kind: B5 holds the robot and the goal stalls, no contact):

- A static obstacle confirmed late inside B5's 0.12 m base margin holds the robot, and a route may run through it (the
  search's start cleared those cells): the goal stalls until `stall_s`. Raised for checkpoint 2.
- On the start part the kept cells are hidden from the route check; a robot B5 holds there is not re-planned (a
  re-plan from the held pose would clear the same band). With a body along the flank the part can run the robot's
  length.
- An obstacle that grows by more than one voxel between the search and a layer costs a re-plan; beside a body that
  re-plan can fail the goal.

### Problems, causes, resolutions (Task 6b)

| Problem | Cause | Resolution |
|---|---|---|
| A command reversing an axis was never swept: a reverse into an obstacle behind a robot still creeping forward passed | the sweep started from the executed velocity wherever command and execution had opposite signs | a second sweep takes the command on those axes; both must pass (commit 5170bc2a). B5's per-cycle rate clamp had kept the real gap near a centimetre |
| The panel folded into the upper arm, or a wrist driven into the chassis, counted as no contact | robot geoms collide only through explicit pairs, and only the panel and the base were paired | the generated model pairs the panel with B5's four self links and the distal arm links with the base geoms; the ground truth gains the self-clearance; every qualified pose stays contact-free and the reference logs stay equal (29e12b73) |
| A full disk could leave a short run log beside a summary that marks the run done | the log writer never checked its stream | a refused write, flush or close is an error (29e12b73); the campaign closes the log before it writes the summary, and a rerun removes an earlier summary first (67d3428a, 757e492b) |
| Contacts between two 50 Hz samples were invisible to the summaries and the comparison tools | the summary counted the samples only | the summary carries the substep contact count and the robot's smallest self-clearance; every tool counts both, and a resumed campaign redoes a run without the count (67d3428a, 757e492b) |
| The stop check pushed a measured yaw rate through B5's command-to-motion map again (0.235 rad/s turned as 0.209: its yaw sweep 6.6 mrad short) | the qualification loaded the identity map and re-derived the sweep, so it never saw the plant sessions' map | an executed start is taken back through the inverse turn map; the qualification uses the session's configuration and the check's own hold path (step 6b) |
| While B5 eased a turn, the check swept the command, below the robot's turn (4.4 mrad short at 0.235 rad/s) | the sign rule compared a measured rate with a command, and under the map a command turns slower than its value | the starts are chosen in command space (`sweep_starts`, step 6b) |
| The plant's stop ran straighter than any pose the check swept (about 33 mm at the panel's reach for door then beam seed 6 at 41.8 s), while the qualification compared extents and reported 0.1 mm | the plant stops its turn much sooner than the check's 1 rad/s², for the distance it drives, and brakes its speed harder | the check also sweeps a turning start with its turn stopped at once and, near an obstacle, three stops between (a stop between two swept ones can lie outside both: 8 mm against the two, 2.9 mm against the five); the qualification compares body points with those five (step 6b) |
| A re-plan after a late obstacle beside the robot failed as an invalid start | the robot's own cells were Occupied in the route map, and Smac starts at a lattice heading and tests a bin and a cell centre, not the robot's pose | the route layer leaves out the robot's footprint and, at a search's start, its turn onto Smac's start (da110bcd, d65b6f50) |
| The route was re-planned at every layer while the robot drove off beside a body | the clearing ended as soon as the robot moved | the cells are kept for the route on its start part (a485a155), then only the search's own obstacle and a voxel ring (cff3c27d) |
| 17 of 120 goals beside a body failed after the start's clearing | the refusal re-plan marked cells Smac tests the start's first motions on | routing's re-plan spares those marks (cff3c27d) |
| A coarsened box reaching far into free space was never a phantom (it lay within 0.15 m of an obstacle) | the audit judged boxes only by their distance to an obstacle | per run: the largest reach of a box corner beyond the nearest unknown obstacle, and the boxes' volume outside the obstacles grown by the tolerance (f7a1fed1) |

## Task 7: the stop check on every command (checkpoint 2, 2026-12-05)

With `plant_campaign --stop-check` every command B5 proposes, fallbacks included, goes through `mmm::StopCheck`
(the session's command guard; step 1, d8cee982). A refusal holds the robot. Refusal episodes (refused cycles until 0.5 s
without one) are events and summary counts. With generated routes, an episode that has lasted 1 s and is held by a
static box reaching into the route band (0.02-0.60 m) requests one re-plan. Ensembles: `ensembles.sh given g_stop
--stop-check` and `ensembles.sh perceived p_stop --stop-check` on statics, beams, gaps and door (480 runs each), against
`base_given` (the given baselines, redone for the substep contact count: the runs themselves are unchanged).

**Gate: passed.** 960 runs with the check on, **0 contact runs** (samples and substeps). Given, with the check against
without: reached equal in every cell (statics 100/100, beams 160/160, gaps 155/160, door 54/60), the same median times
(door then beam 52.5 s against 52.8 s); a check that blocked normal driving would show here. Perceived with the check
against given with it: statics 99/100 (door then beam 19/20, one stall, p = 0.50), beams 160/160, gaps 155/160, door
54/60; 0 phantom boxes; perception p99 at most 16.1 ms a scan. No episode requested a re-plan: the long ones are on the
gap cells' recorded routes, where the check requests none.

| Cell | Given: episodes / with an incident (runs) | Perceived: episodes / with an incident (runs) | Reached given / perceived |
|---|---:|---:|---:|
| v2_door_then_beam_nav | 2 / 2 (seeds 2, 14) | 5 / 4 (seeds 1, 7, 12, 17) | 20/20 / 19/20 |
| e3_beam_straight_3 | 0 | 4 / 4 (seeds 1, 4, 13, 15) | 20/20 / 20/20 |
| e3_gap_straight_4 | 3 / 3 (seeds 10, 14) | the same | 16/20 / 16/20 |
| r4_from_east | 3 / 3 (seed 4) | the same | 14/20 / 14/20 |
| r4_from_west | 1 / 1 (seed 10) | the same | 20/20 / 20/20 |
| the other 19 cells | 0 | 0 | |

The gap and door cells export no perceived box, and their perceived runs repeat the given ones, episodes included.
These counts are from the ensembles' runs, which recorded refused cycles only: since the review (below) the check also
records an incident on a cycle it allows (an intrusion while the command retreats) and on the goal manager's holds.
With the check on, 474 of the 480 given logs are byte-identical to `base_given`; the 6 that differ are the runs with an
episode.

### What the check refuses

- **The panel near a frame while the arm moves (both conditions).** The panel passes a gate post, the R4 door frame, a
  partition or a gap brace within the check's 1 cm, at 0.23-0.30 m/s or with the base nearly at rest (r4_from_east
  seed 4, the gap cells). In every episode an arm joint moves at 0.30-0.60 rad/s, and every one becomes an incident
  (no stopping room) within one to three cycles. No contact followed: in these runs the plant's smallest clearance is
  0.032-0.047 m with the check (without it e3_gap_straight_4 seed 14 reached 0.020 m, r4_from_west seed 10 0.038 m and
  door then beam seeds 2 and 14 0.043-0.044 m; corrected at checkpoint 2, first written 0.032-0.041 m).
  They cost nothing measured: door then beam's two and r4_from_west's one hold for 1-4 cycles and reach the goal; the
  three long ones (r4_from_east seed 4: 5 refused cycles over 9 s; e3_gap_straight_4 seeds 10 and 14: 52 and 105) are
  in runs that fail the same way without the check (stalled; holding at 120 s). Why the check finds no room is not yet
  measured (the review's I3; Amendment 1 asked for the measurement first). Three of its modelling choices can each
  give it: the arm swept with the hold's slowest stop (constant deceleration over at least 0.5 s), while near an
  obstacle `safe_arm_hold` stops 2, 4 or 8 times faster or with its 0.1 s emergency stop (stops the plant
  qualification has not covered); the room swept with the command's delay (the control period plus the transport
  delay), though the hold is sent in the same cycle and takes effect after the transport delay alone, so a refusal one
  cycle after an allowance near the margin is an incident by construction (door then beam seed 2: 27.74 then 27.80;
  seed 14: 31.80 then 31.82); and inside the margin the retreat rule, which fails a hold from a base still creeping at
  a few mm/s. Measured at checkpoint 2 (below): the room's delay gives the incidents of the five short episodes, the
  arm's stop the rest and nearly every refusal, the retreat rule none.
- **A perceived beam box overlapping the panel (perceived only).** On e3_beam_straight_3 the box the layer exports for
  the beam already overlaps the panel by 1.1-4.0 cm at the present state (the boxes are conservative to the 5 cm voxel)
  while the real beam is clear: an intrusion. The robot holds for 2-5 cycles, until the box leaves the export (seed 1:
  B5's nearest pair moves to another box 0.13 m away), then drives on; all 20 runs reach the goal at the same median
  time.
- **Door then beam, perceived:** seeds 1, 7 and 17 at the gate posts as above; seed 12 twice against perceived boxes
  behind the gate (20 refused cycles). Seed 9 stalled without a refusal, the kind of checkpoint 1's two stalls.

### The check's cost, and the cull

Wall time per check, four runs at a time on the fanless laptop:

| | Checks | Run p50, median | Worst run's p99 | Largest | Runs with a check over 20 ms |
|---|---:|---:|---:|---:|---:|
| Given | 1,238,432 | 0.67 ms | 10.2 ms | 36 ms | 19 of 480 |
| Perceived | 1,245,851 | 1.73 ms | 61.8 ms | 193 ms | 242 of 480 |

The cost followed the perceived boxes: the cells at the layer's 64-box cap had a median p99 of 12-35 ms, those without a
box cost what the given runs did. The check measured every obstacle within 2.5 m exactly (FCL) at every sample of every
sweep: with 64 boxes, about 30 samples and up to 15 sweeps, some 10,000 exact distances a call. B5's period is 20 ms.

The cull (this step): an obstacle is measured only where its distance can change the result. A lower bound stands in
elsewhere: the gap to the whole robot's bounding box, else each primitive's bounding boxes and separating axes
(`CollisionModel::nearest_each`'s `exact_below`). The threshold lies above every value the result reads: the margin
plus the retreat (an obstacle's pass or fail, a box inside the margin), the between-sweeps trigger (the full turn's,
also for the turn stopped at once) and the smallest distance measured so far in the sweep (the closest pair a clear
sweep reports). The present state is measured exactly. The result is the same, field for field: 400 random cases
against every obstacle measured (`StopCheck.TheCullLeavesEveryResultAsItIs`), and five perceived runs rerun with it
(e3_beam_turn_3 seeds 1-3, e3_beam_straight_3 seed 4, door then beam seed 12) have the same log fingerprints as before.

| Case | Before | After |
|---|---|---|
| 64 perceived boxes in the open (unit timing) | p50 11.4, p99 20.6 ms | p50 1.2, p99 1.3 ms |
| R4's door, 604 known boxes, five sweeps | p50 7.1 ms (Task 6b) | p50 2.8 ms |
| An opposing command there, seven sweeps | p50 8.6 ms | p50 3.2 ms |
| The five perceived reruns: p50 / p99 / largest | 2.1-8.2 / 26.7-44.8 / 45-193 ms | 0.48-1.18 / 4.8-9.2 / 10.7-28.2 ms |

In the five reruns a run's p99 is at most 9.2 ms; single checks still pass 20 ms when the laptop is loaded with three
runs (28 ms at most). Task 10 measures the cost over all perceived runs again.

### Open at checkpoint 2

Ruled by the user on 2026-12-06 (the last column; the measurements and the rerun in "Checkpoint 2" below).

| Item | What | Proposal, then the ruling |
|---|---|---|
| The check in the perceived condition | 0 contact runs, no reach lost, cost now below the period | keep it on from here on (Tasks 9-10). **Ruled: on** |
| Holds the robot did not need | 9 given episodes near a frame, each with an arm joint at 0.3-0.6 rad/s; no contact, no measured cost | decided with the measurement in the row on review I3. **Ruled: see I3** |
| Perceived beam boxes over the panel | voxel-conservative boxes intrude the panel for 2-5 cycles | none: B5 plans against the same boxes. **Ruled: no change** |
| The overhead box in the panel's shadow | a box 0.7-2.5 m high placed ahead of the moving robot is struck: only a few corner voxels are seen behind the carried panel (step 1's test) | the accepted payload-occlusion limit; Task 10 counts it. **Ruled: as proposed** |
| A late static obstacle inside B5's base margin | B5 holds the robot and the goal stalls (Task 6b's I-C kind) | recorded; no change. **Ruled: no change** |
| Door then beam, perceived | 19/20, one stall without a refusal | as at checkpoint 1. **Ruled: as at checkpoint 1** |
| Why the check finds no room (review I3) | the arm's slowest stop, the room's extra control period and the retreat rule each give it (above) | measure first: replay the 9 given episodes through the variants; then decide the room's delay (transport only, which the qualification must then cover) and the retreat rule for a hold. **Ruled: the room swept with the transport delay alone (qualified); the check keeps the arm's qualified stop; the retreat rule unchanged (it caused none)** |
| The check's turn map (review I4) | the check sweeps a commanded turn through B5's map of the run's reset; B5 adapts its turn gain online, and a gain adapted upwards turns faster than swept | follow the adapted map (B5's cycle output has it), or show the qualification covers the adapted range. **Ruled: follow the adapted map** |
| The self-filter's shell | lidar returns within 0.10 m of the robot's model are taken as its own: a box first confirmed with the robot already that close is exported without the part it touches. A late box placed 0.18-0.30 m inside the stopping distance is struck before its confirmation and the check sees nothing of it (66-91 contact samples, no refusal); with a 0.03 m tolerance the same runs are refused and recorded. Static obstacles are confirmed from metres away; this matters for what appears close (a worker stepping in: Tasks 8-9) | a ruling: keep 0.10 m (checkpoint 1's self-return data: 2.8 % of the robot's returns survive at 0.03 m, none from 0.08 m) as a recorded limit, or a smaller tolerance where the self-returns allow it. **Ruled: keep 0.10 m as a recorded limit** (measured: a smaller tolerance records few more of the struck boxes, below); revisit with workers (Tasks 8-9) only if they show it |

### Checkpoint 2 (2026-12-06): the measurements, the rulings and the rerun

**Why the check finds no room (review I3).** A probe build (temporary; not committed) reran the six given runs with
the nine episodes: they repeat exactly (the same times and refused cycles). On every flagged cycle it ran the check
again with one modelling choice changed at a time.

| Variant | No-room cycles with room (of 121) | Episodes left without an incident (of 9) | Refusals the variant allows (of 169) |
|---|---:|---:|---:|
| The check as it was | 0 | 0 | 0 |
| The retreat rule off (inside the margin: never closer, no retreat) | 0 | 0 | 0 |
| The room swept with the transport delay alone (0.03 s, not 0.05) | 36 | 5 | (the room only) |
| The room with margin 0 | 79 | 7 | (the room only) |
| The arm's stop 2 times faster | 119 | 7 | 167 |
| The arm's stop 8 times faster, or at once | 120 | 8 | 167 |

The room's delay gives the incidents of the five short episodes (door then beam seeds 2 and 14, r4_from_east seed 4
twice, r4_from_west seed 10): the allowance one cycle before, the refusal after. The arm's stop gives the rest and
nearly every refusal; the two refusals left with the arm stopped at once are the base's (door then beam seed 2,
r4_from_west seed 10). The retreat rule gives none. What the robot did: `safe_arm_hold`, evaluated at the same cycles
with the measured joint velocities, chose its first stop (the one the check sweeps and the plant's qualification
covers) in 7 of the 169, the 2-times-faster stop in 87, 4 times in 55, 8 times in 17 and its 0.1 s emergency stop in 3.
Near the frames the robot stopped its arm with stops the plant has not been qualified for; no contact followed (the
plant's smallest clearance 3.2-4.7 cm in these runs). A faster stop is not always clearer: at r4_from_west seed 10 the
hold has room with the transport delay and the first stop, not with the 8-times-faster one (the arm's motion was
carrying the panel away from the partition).

**The adapted turn map (review I4).** 54 given runs with the check (the six above and seeds 1 and 3 of every cell of
statics, beams, gaps and door), 155,055 checked commands. B5's adapted `turn_delta_inf` ranged from -0.279 to +0.141
(the reset map's -0.018; g_inf 0.72-1.14). Swept through the adapted map, one verdict changed (r4_from_west seed 10 at
62.44 s: allowed where the reset map refused); none on the unsafe side.

**The self-filter's shell.** The late box placed 0.14-0.30 m inside the stopping distance (`v2_open_yard_nav`, the
perceived condition) is struck at every tolerance, by construction. The check records it:

| Self-filter tolerance | Placements recorded (of 0.14, 0.18, 0.22, 0.26, 0.30 m inside) |
|---|---:|
| 0.10 m (the configuration) | 1 |
| 0.08 m | 2 |
| 0.05 m | 2 |
| 0.03 m | 5 |

The plant's contact count records every strike at any tolerance; only the check's incident record misses one.

**Rulings (the user, 2026-12-06).** The proposals of the open table above. The room is swept with the transport delay
alone (0944d9ca); the check keeps the arm's first, qualified stop, so an incident's "no stopping room" means no room
for it (the hold then relies on its unqualified faster stops); the retreat rule is unchanged. The check follows B5's
adapted map (8b00976e). The self-filter keeps 0.10 m as a recorded limit.

**The fixes.** `StopCheckConfig::hold_delay_s` (the transport delay; at most the command's delay): a refused command's
room, `StopCheck::hold` and `hold_path` are swept with it; the room is now always swept (the start's verdict was reused
when the hold was the start itself). The plant's qualification against the shorter hold path passes (travel beyond the
sweep at most: base 1.8 mm, turn 3.1, arm 1.5, the fastest swings 0.5, combined 2.0; tolerance 5 mm).
`StopCheck::set_tracking`: the session gives the check B5's model of each cycle before checking its command.

**The rerun** (`ensembles.sh given g_stop2 --stop-check` and `perceived p_stop2 --stop-check`, the same four sets,
480 runs each). **Gate: passed.** 0 contact runs in the 960. Given with the check against without: reached equal in
every cell (statics 100/100, beams 160/160, gaps 155/160, door 54/60); 475 of the 480 logs are byte-identical to
`base_given` (frames after the Hello), the five that differ are the runs with an episode. Perceived against given:
statics 99/100 (door then beam seed 9 stalled without a refusal, as at checkpoint 1), beams 160/160, gaps 155/160,
door 54/60; 0 phantom boxes; perception p99 at most 12.7 ms a scan.

| Cell | Given: Task 7 then now (episodes / with an incident) | Perceived: Task 7 then now | Reached given / perceived |
|---|---:|---:|---:|
| v2_door_then_beam_nav | 2 / 2 then 2 / 0 (seeds 2, 14) | 5 / 4 then 5 / 1 (seeds 1, 7, 12, 17; the incident at seed 12, among perceived boxes behind the gate) | 20/20 / 19/20 |
| e3_beam_straight_3 | 0 then 0 | 4 / 4 then 4 / 4 (intrusions of the voxel-conservative beam boxes) | 20/20 / 20/20 |
| e3_gap_straight_4 | 3 / 3 then 3 / 3 (seeds 10, 14) | the same | 16/20 / 16/20 |
| r4_from_east | 3 / 3 then 3 / 1 (seed 4) | the same | 14/20 / 14/20 |
| r4_from_west | 1 / 1 then 0 | the same | 20/20 / 20/20 |
| all | 9 / 9 then 8 / 4 | 16 / 15 then 15 / 9 | |

The incidents left are the arm's (no room for its qualified stop: the gap braces, the R4 frame) and the perceived beam
boxes' intrusions; the gate posts' holds are now plain refusals. Incident cycles now also count allowed cycles and the
goal manager's holds (review I1, I2): e3_beam_straight_3 seed 4 has 2 refused and 32 incident cycles. In the runs with
an episode the plant keeps 3.2-5.0 cm at the frames and 17-21 cm on the beam cells.

The check's cost over all 480 perceived runs (the Task 7 ensembles ran before the cull): a run's p99 has a median of
2.6 ms (11.3 before), 9.0 ms at the 95th percentile of runs (35.1) and 20.2 ms at most (61.8); 2 runs exceed the 20 ms
period (118 before), both on the beam cells (e3_beam_straight_3 seed 20, e3_beam_turn_3 seed 19: 20.1-20.2 ms), where
the perceived beam boxes near the panel are measured exactly (p99 15-20 ms there). Single calls are wall time with four
runs in parallel on the fanless laptop: at most 41 ms perceived; one given call took 147 ms in a run whose p99 is
1.9 ms (the host, not the check).

### Problems, causes, resolutions (Task 7)

| Problem | Cause | Resolution |
|---|---|---|
| The summary's "incidents" counted refused cycles next to episodes (78 incidents in 2 episodes) | one counter per refused cycle | `incident_episodes` and `incident_cycles`; `perception_stats` shows episodes / with an incident and counts the incident episodes of older summaries from their logs' events |
| Among perceived boxes the check took up to 193 ms a call (p99 up to 62 ms against the 20 ms period) | every obstacle in reach measured exactly at every sample of every sweep | the cull (above): the same results, 4-6 times faster in the reruns |
| An intrusion on a command the check allowed (one retreating from it) was never recorded (review I1: B5's nearest pair negative on 14 allowed cycles in 4 perceived runs) | the guard returned on an allowed command before reading the incident | `StopCheckRecord`: a cycle is flagged when refused or with an incident; an episode is a run of flagged cycles |
| The goal manager's holds were never checked (review I2: 40 holding cycles in the same runs) | a hold proposes no command, so nothing reached the guard | `ClosedLoopOptions::hold_observer`: the session checks every held cycle for the record (`StopCheck::hold`, the room a refusal gets); every cycle is now checked |
| An episode survived a gap without checks (review M1), so a later refusal could re-plan on its first cycle | an episode ended only on an allowed check | 0.5 s after its last flagged cycle, checked or not |
| The guard allowed the command when the session had no check (review M2) | it failed open | it holds; an error in the check is held, counted (`errors`) and recorded |
| A late box on the route and the check (step 1's test; review I2: that test passed with the check off) | the route layer invalidates the route in the tick the box is exported; B5 holds while it re-plans | with 0.25 and 0.02 m to spare the check, which now also checks those holds, finds room: no incident, no contact. 0.12 m inside the stopping distance it refuses at the export (no stopping room), the robot strikes the box and the check records the intrusion while it is held against it (`ALateBoxWithoutStoppingRoomIsAnIncident`) |
| A refusal one cycle after an allowance near the margin was an incident by construction (review I3: 36 of the 121 no-room cycles; the incidents of 5 of the 9 given episodes) | the room was swept with the command's delay (the control period plus the transport delay), though the hold is sent in the cycle that refuses | `StopCheckConfig::hold_delay_s`: the room, `StopCheck::hold` and `hold_path` swept with the transport delay alone; the plant's qualification passes with it (0944d9ca) |
| The check swept a commanded turn through B5's map of the run's reset while B5 adapts its turn gain (review I4) | the session built the check once a run | `StopCheck::set_tracking` with B5's model of each cycle (8b00976e); measured first: 1 verdict of 155,055 changed, none on the unsafe side |
| "No stopping room" near the frames read as the check's fault ("false holds") | the check sweeps the arm's first stop, the one the plant's qualification covers; the robot's hold then used its faster, unqualified stops (162 of 169 cycles) | ruled: the check keeps the qualified stop; an incident means no room for it (the measurement above) |
| The given runs' smallest clearance with an episode was written 0.032-0.041 m | the door then beam runs (0.046-0.047 m) were left out | corrected to 0.032-0.047 m |

## Task 8: workers in time, the check against workers and the tracker (2026-12-06)

Amendment 1 put the mover-time fixes before the tracker; the user ruled their design on 2026-12-06 (D1-D4).

### Movers at the right time (step 1, 55b390e0)

- **D1.** F2's speed schedule samples the route every 0.1 m but placed movers 0.16 s apart per sample, as if the robot
  drove 0.625 m/s. A sample's movers are now where they are when the robot reaches it at the nominal speed (0.24 m/s).
- **D2.** The passage logic froze movers where they were (dt 0): a worker on the route looked like a wall. The
  passage's detection, its room, the passage clearance beyond the plan, the wedge check and the passable check now see
  the known and perceived boxes alone; the plan's own samples keep their time-indexed rows.
- **D3.** Constant-velocity extrapolation was unbounded over F2's 8 s (a walking worker 8 m on, through walls). Movers
  are now followed at most 2 s ahead of now (B5's horizon), then held. The stop check's sweeps lie within it.

The reference logs stay byte-identical (no movers in their cells). The given worker cells, the only ones with movers
(`g_workers_d` against `base_given/workers`, 20 seeds each):

| Cell | Reached before / after | Smallest clearance before / after (median) | Median time of the reached runs before / after (s) |
|---|---:|---:|---:|
| v2_worker_crossing_nav | 20/20 / 20/20 | 0.557 / 0.635 m (0.558 / 0.652) | 36.6 / 37.0 |
| v2_worker_late_crossing_nav | 20/20 / 20/20 | 0.118 / 0.056 m (0.119 / 0.120) | 38.8 / 39.8 |
| v2_worker_stops_in_lane_nav | 12/20 / 15/20 | 0.046 / 0.053 m (0.096 / 0.112) | 57.8 / 51.6 |

0 contact runs. The late crossing's 0.056 m is one run (seed 14), above B5's 0.05 m arm margin; the others' median is
unchanged, their spread is not (0.104-0.153 m per seed after, 0.118-0.122 m before). The stopped worker's median time
over all runs is 77.6 s before and 54.2 s after (the timeouts count 120 s); its timeouts are the stopped worker's (5C).

### The stop check against workers (step 2, ef01287f)

- **D4.** A worker walking into the robot fails every command, the hold included. Where a command fails on movers
  alone, it passes when it brings each failing mover into the margin and into contact no sooner than holding does.
  Both are judged over the same window, each robot at rest after its stop until the command's sweep ends while the
  worker walks on.
- Entry times, not distances: the first version compared the smallest distances, and a command driving at an oncoming
  worker passed, because a signed distance stops ordering two sweeps that both overlap the worker. Statics and the
  room keep their rules: holding into a worker's margin stays an incident.
- On the given worker cells with the check (`g_workers_stop`), 59 of 60 logs are byte-identical to the runs without
  it, and the 60th (late crossing seed 14) has one refused cycle without an incident. After the review's fixes the
  summary counts the comparisons (`mover_comparisons`, `mover_passes`): in the same cells (`g_workers_stop2`) the
  comparison ran once in 60 runs, on that refused cycle, and let no command pass. D4 is for a worker that does not
  yield (Task 9's stress case).

### The tracker (step 3, 83021c91)

- **Detections.** The unexplained returns in the layer's band (0.05-2.2 m) are clustered in the horizontal plane
  (5 cm cells linked within 0.30 m). A cluster at most 0.8 m across and at least 0.8 m tall is a worker detection, at
  its returns' mean time: a 0.5 m axis-aligned square at least 1.8 m tall, placed axis by axis (half the side beyond
  the near face where the sensor lies outside the returns' extent, the face's middle where it lies within): exact for
  a square with one face in view or two, so a switch of the visible face injects no velocity. The box handed out also
  covers every return. A detection mostly on voxels the layer has confirmed, and everything else, is static evidence
  for the voxel layer.
- **Candidates and tracks.** A candidate's returns stay out of the layer; their rays still clear. It becomes a track
  at 5 detections within the fit's 0.5 s window that move at least 0.2 m/s, whose centres fit a line within 0.03 m
  RMS, and whose silhouette edges both move with it, each at least half its speed. A track that stops stays a track, its velocity zeroed after 3
  still detections. Without detections it coasts at full velocity for 0.5 s, fading to zero at 1.5 s, when it ends.
- **Static after all.** A candidate that has not moved by confirm_s (2 s), or one missed in two scans running whose
  returns are still within its square (no longer worker-sized up close), is static evidence. It credits the layer
  with its detections, so its first box comes at the same scan as without the tracker.

Found in the runs before the commit:

| What | Measured | Rule it gave |
|---|---|---|
| A static 0.6 m box ahead of the robot was a candidate; up close only its lower part was in view, the candidate was lost and the box's confirmation restarted (struck in `Session.ALateBox*`) | the first box 2 s late | the unseen candidate's credit |
| Door then beam: static shapes the passing robot revealed piece by piece made clusters whose centres jumped for 3-4 scans, born as tracks at 3 detections (2 incident episodes against `track/15`) | fit RMS 0.04-0.10 m, a fitted 0.4-1.5 m/s; a crossing worker's RMS 0.005-0.015 m | birth at 5 detections, RMS at most 0.03 m |
| The gate cell's shelf: a corner revealed smoothly was born at 5 detections (4 of 5 seeds) | 0.24 m/s, RMS 0.01 m; its slower silhouette edge moved 0.0-0.29 of the speed, six real workers' 0.77-1.1 (the probe logs: `probe_births`; the phantoms' RMS above came from a probe whose logs were not kept) | both edges at least 0.5 of the speed |
| Clustering the returns themselves | gate cell perception p99 24 ms against 10 ms without the tracker | 5 cm cells: at most 0.4 ms a scan at 27 000 returns |

Perceived runs with the check against `p_stop2` (`p_tracker3`): the static set (100), the beam cells (5 seeds, 40) and
gap and door controls (6). 0 tracks in all 146 and no event naming one. Reached, contacts, stop episodes, times and
clearances are unchanged in every cell, and 99 logs are byte-identical. The other 47 are the gate shelf, the pallet
(worker-sized from its 0.8 m side) and 7 door-then-beam runs, where candidates were held and credited. The static set
again with the cell clustering (`p_tracker4`): 0 tracks, the same outcomes.

Perception's wall time in that round was inflated by the host: the low-beam cells, where the tracker does nothing, rose
from 4.1 to 6.5 ms (p99 median), and three gate runs had single scans of 69-94 ms. Task 10 measures it over all
perceived runs.

### The review (one Opus review) and its fixes

The review found 1 Critical, 4 Important and 7 Minor items.
- **C1 (Critical).** D4 compared entry times; a worker already inside the margin, or touching, is entered at once by
  every sweep, so any command passed (a command 10 cm deeper into a standing worker was allowed).
- **I1.** The window was the first pass's verdict's stop, shorter than the hold's in some cases.
- **I2.** The footprint was off by up to 5 cm with one face in view, the crossing geometry: the "exact for any viewing
  direction" claim was wrong.
- **I3.** Tracks took the scan's end time and trailed a walking worker by half a scan.
- **I4.** A track's box could leave returns uncovered, and a static shape taken by a coasting track had no way back.
- **The Minors.** Among them: the entries compared on different sample grids (M4), the lost-candidate credit's reach
  (M1), samples in the fit window at birth (M2), the tracker's band against the layer's (M3), and records that the data
  did not show (M6, corrected above).

Fixed: the stop check (93336c70: C1, I1, M4, the comparison counters) and the tracker (fa926381: I2, I3, I4, M1, M2,
M3), each with tests that fail on their mutants (I1 and the interpolation are not pinned by a test). Open: a static
shape coming into view beside a coasting track before the layer confirms it can still be taken (a stopped track stays
a track, the plan's rule): Task 9 counts tracks that match no worker; the near field (a worker closer than about 0.57 m
shows under 0.8 m of height and is not a detection, M7): Task 9 measures it.

After the fixes, the affected cells again:
- **Given worker cells with the check (`g_workers_stop2`).** Reached, clearances and times as without the check; 59 of
  60 logs byte-identical to `g_workers_d`; one comparison, no pass.
- **Perceived (`p_tracker5`, the same 146 runs as `p_tracker3`, the controls now after every change).** 0 tracks, no
  event naming one, outcomes unchanged in every cell, 104 logs byte-identical (door then beam 18 of 20). Perception p99
  in the gate cell 15.0 ms median, 18.5 at most (10.1 and 12.7 without the tracker); the others within 1.4 ms of
  `p_stop2`.

### Open for Task 9

- Tracks already reach B5's world and the stop check in the perceived condition: the perception feed hands them over.
  The ground-truth movers are still given there too; Task 9 takes them out and adds the track errors, the detection
  delay and the ghost counts.
- The stress case: a worker that does not yield (a plant option), where D4 acts.
- The self-filter's 0.10 m shell (checkpoint 2): revisit if workers stepping close show it.

### Problems, causes, resolutions (Task 8)

| Problem | Cause | Resolution |
|---|---|---|
| F2's speed schedule placed movers as if the robot drove 0.625 m/s | per-sample stage time collision_dt for samples 0.1 m apart | movers at the robot's arrival at the nominal speed (D1) |
| A worker standing on the route made the passage look blocked | the passage logic's rows froze movers at now | the passage logic sees the static geometry alone (D2) |
| A walking worker was predicted 8 m on, through walls | unbounded constant-velocity extrapolation | followed at most 2 s ahead, then held (D3) |
| An oncoming worker would make the check refuse every command | every command, the hold included, enters a walking worker's margin | against movers, no sooner into the margin or contact than holding (D4) |
| The first D4 let a command driving at an oncoming worker pass | the penetration depth stops ordering two overlapping sweeps | entry times instead of distances |
| A static box was struck when its candidate was lost up close | its confirmation restarted when its cluster stopped being worker-sized | the unseen candidate's credit |
| Phantom tracks from static shapes revealed by the passing robot | 3 detections, a centre's motion alone | 5 detections, the fit's RMS and both silhouette edges |
| The tracker cost up to 20 ms a scan on dense faces | single linkage over every return | clustering over 5 cm cells |
| D4 let any command pass against a worker already inside the margin (review C1) | every sweep enters its margin at once: the entries tie | no closer than the hold, 2 cm deeper no sooner, contact no sooner |
| The comparison's window could be shorter than the hold's stop (review I1) | it was the first pass's verdict's | the latest of the command's starts' and the hold's stops |
| The footprint was off by up to 5 cm with one face in view (review I2) | the extent's middle across the ray | placed axis by axis |
| Tracks trailed a walking worker by half a scan (review I3) | the scan's end time for returns spread over 0.1 s | the returns' mean time |
| A track's box left returns uncovered; a static shape could become a track's (review I4) | the square alone; association took any detection in the gate | the box covers the returns; detections on confirmed voxels are static |

## Task 9: workers through the lidar (checkpoint 3, 2026-12-06)

The perceived condition has given the planners no ground-truth mover since Task 4: the perception feed's tracks are the
only movers in B5's world and the stop check (Task 8's "Open for Task 9" said otherwise). Task 9 measures those tracks
and adds the stress case.

### The measurements (step 1, 88635864)

- `PerceptionAudit` (the validation side, which may read the plant's truth), per mover: its first lidar return, when it
  set off, the first track the planners had on it (matched within 1 m of its true centre, carried from its stamp by its
  velocity, as B5 does) and the detection delay between them. Every cycle: the matched tracks' position and velocity
  errors. Ghost tracks (matching no mover), ghost boxes (on a mover's swept path but not where it is now) and their
  lifetime, ghost holds (refusals whose closest obstacle is a ghost box), and the time a mover within 1.5 m of the
  robot's base had no track.
- The stress option: movers that do not yield (`plant_campaign --movers-no-yield`): they walk on whatever the robot
  does, with no stand-off.
- `perception_stats` adds a workers table; its gate fails on ghost holds (ruling 2 below).

### The first perceived runs and the rulings

The first perceived runs (`p_workers`, `p_workers2` after the audit's corrections) against the given worker cells with
the stop check (`g_workers_stop2`), 20 seeds each:

| Cell | Given / perceived | Contact runs | Smallest clearance (m) | Track error mean / p95 (m) | Untracked near the robot, longest (s) |
|---|---:|---:|---:|---:|---:|
| v2_worker_crossing_nav | 20/20 / 20/20 | 0 | 0.631 | 0.029 / 0.066 | 0.00 |
| v2_worker_late_crossing_nav | 20/20 / 20/20 | 0 | 0.164 | 0.026 / 0.068 | 0.00 |
| v2_worker_stops_in_lane_nav | 15/20 / 20/20 | **9** | -0.003 | 0.070 / 0.431 | 18.06 |

- **Contacts.** The robot waits beside the worker who stopped in the lane. Half a metre from the sensor, the lidar's
  view (7 degrees down, 52 up) shows about 0.6 m of a worker; a detection needed 0.8 m. The track coasted and ended on
  its 1.5 s timer, the box of the legs' returns came 2 s later and below the panel, and the robot turned the panel into
  the worker. The perceived 20/20 is these runs driving on.
- **The audit's first count.** The 1081-2008 phantoms a cell were the waiting worker's face: its voxels lie a voxel
  and the noise outside its true footprint. The detection delays (5.6-12.0 s median) ran from the first return of a
  worker standing in view, which is perceived static until it walks. Corrected (4ff84d5d): the mover's footprint is
  grown by the tolerance, as an unknown obstacle's; the delay runs from the worker's setting off.
- **The stress case did not stress.** The crossing cell with movers that do not yield (`g_noyield`, `p_noyield2`) ran
  as with yielding movers (20/20, 0.631 m): its worker never came within the stand-off.

The rulings (the user, 2026-12-06):

1. A track without detections keeps its box until its space is seen free: 5 rays of a scan through the box, ending
   beyond it. Without a detection, it is forgotten after 10 s. The 1.5 s timer is gone. Near the sensor, the least height of a
   worker's cluster is 0.8 of what the view shows of a worker at the cluster's range, at most 0.8 m (f2f4f467).
2. The gate is ghost holds = 0. Ghost boxes are reported with their lifetime, not gated (4ff84d5d).
3. A real stress cell: `v2_worker_cuts_in_nav`, a worker that does not yield, set off when the robot is 1.6 m away,
   walking across the route at 0.8 m/s (1b950e08; the corpus's set `stress`; made tighter after the review, below).
4. Raised after the rulings: the first account at the checkpoint (a ghost box lingers about a second) did not hold
   once the lifetime was measured. A worker waiting in view turns static after 2 s, and its spot is credited to the
   layer. The layer forgets the spot only when it sees through it, which nothing did again in three of the four worker
   cells: the spot stayed a box from the worker's setting off to the run's end (no hold, no route blocked). Ruling:
   the track born of a worker that stood still releases the spot's voxels not hit since (fdedfd7f).

### After the rulings

The tracker's changes (f2f4f467, `p_workers3`), the walk-off release (fdedfd7f, `p_workers4`) and the review's fixes
(e455111e, 908a62ca, `p_workers6`, the numbers below), against `g_workers_stop2`:

| Cell | Given | Perceived | p | Contact runs | Smallest clearance given / perceived (median) (m) | Median time given / perceived (s) |
|---|---:|---:|---:|---:|---:|---:|
| v2_worker_crossing_nav | 20/20 | 20/20 | 1.000 | 0 | 0.635 / 0.631 (0.652 / 0.649) | 37.0 / 37.1 |
| v2_worker_late_crossing_nav | 20/20 | 20/20 | 1.000 | 0 | 0.056 / 0.164 (0.120 / 0.190) | 39.8 / 40.9 |
| v2_worker_stops_in_lane_nav | 15/20 | 14/20 | 0.500 | 0 | 0.053 / 0.118 (0.112 / 0.165) | 51.6 / 50.5 |

| Cell | Track error mean / p95 (m) | Velocity error p95 (m/s) | Detection (s, median) | Seen, never tracked | Ghost tracks | Ghost holds | Untracked near the robot, longest (s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| v2_worker_crossing_nav | 0.029 / 0.066 | 0.08 | 1.18 | 0 | 0 | 0 | 0.00 |
| v2_worker_late_crossing_nav | 0.026 / 0.068 | 0.06 | 1.42 | 0 | 0 | 0 | 0.00 |
| v2_worker_stops_in_lane_nav | 0.062 / 0.193 | 0.12 | 1.18 | 0 | 0 | 0 | 0.00 |

- The stopped worker: 0 contact runs (9 before), never untracked near the robot (18 s before), track error p95
  0.193 m in the worst run (0.431; 0.138 before the review's C1 fix kept a track while its worker may still be there,
  median over the runs 0.083 m both times). It is reached in 14 of 20 runs against the given 15: the timeouts end behind the worker standing in
  the lane for good, at about x = -13.1, the given condition's failure (5C, see below).
- Both crossings: 39 of 40 logs byte-identical to `p_workers2` after the tracker's changes; the 40th has the same
  outcome and clearance.
- The perceived condition keeps more room than the given one where the room is tight (the late crossing, the stopped
  worker): a track's box covers every return of the worker, and the given mover is its true 0.5 m square.
- The walk-off release changed no outcome (60 of 60 as `p_workers3`), and each cell's smallest and median clearance
  stayed the same. The ghost boxes' lifetime:

| Cell | Worker sets off (s) | Longest ghost box before the release / after / after the review (s) |
|---|---:|---:|
| v2_worker_crossing_nav | 10.9 | 25.8-26.1 / 0.9 / 1.6 |
| v2_worker_late_crossing_nav | 9.0 | 2.2-2.6 / 1.0 / 2.6 |
| v2_worker_stops_in_lane_nav | 4.5 | 44.1-115.2 / 0.9 / 1.2 |
| v2_worker_cuts_in_nav (first geometry) | 15.5 | 21.1-21.8 / 0.9 / - |

Before the release, the run's end minus the worker's setting off minus the longest lifetime was 0.1-0.8 s in every run
of the crossing, stopped-worker and cut-in cells: the waiting spot, a ghost to the end. The late crossing's spot was
seen free. With the release (`p_workers4`) a ghost box lasted 0.7-1.0 s: from when the worker's grown footprint left
the spot to the release at its track's birth, shorter than the detection delay (1.1-1.4 s), which runs from the
worker's setting off. After the review the release also waits while the walker stands between the sensor and the spot
(1.2-2.6 s); one spot is released in every run. The export carries a box's name to the box that overlaps it most; boxes split or
merged get new names, so the name counts overstate the places.

### The stress cell

The first cut-in (worker 1.5 m from the lane, set off 1.6 m away, 0.8 m/s; `g_stress`, `p_stress`, `p_stress2`: 20/20
in both conditions, 0 contacts, the stop check never refusing) did not stress what it was for: its closest approach
(given 0.132 m, perceived 0.173-0.176 m) stayed above the 0.1 m stand-off, so yielding workers would have given the same
runs (the review's I1). The summary now has each mover's held time (`mover_status`).

Probes with ground-truth workers, 3 seeds each (`probe_stress`): where a yielding worker is held, a worker that walks on
walks into the robot when it sets off 1.0-1.2 m away from 1.0-1.2 m beside the lane (35-2444 contact ticks a run; the
robot nearly stopped at the first contact, then B5 moves with the worker, and in one run is pinned against its end point
and never arrives). No planner avoids that (5C). Ruling (the user 2026-12-06): an avoidable cut-in, tight enough that a
yielding worker is held. `v2_worker_cuts_in_nav` now has the worker 1.1 m from the lane, set off 1.3 m away, at 1.0
m/s (ada9321d); a yielding worker there is held 47-56 s and the run deadlocks (5C).

With workers that do not yield, 20 seeds each, with the stop check:

| Condition | Reached | Contact runs | Smallest clearance (median) (m) | Median time (s) | Stop episodes |
|---|---:|---:|---:|---:|---:|
| given (`g_stress2`) | 20/20 | 0 | 0.059 (0.060) | 38.2 | 0 |
| perceived (`p_stress3`) | 20/20 | **20** | -0.002 (-0.002) | 38.1 | 20 |

- Given, B5 knows the worker's velocity when it sets off and passes 0.06 m from it.
- Perceived, every run touches the worker, at most 2 mm deep, for 48-66 contact ticks. The first contact comes 0.5 s
  after the worker sets off, its track 0.96-0.98 s after: until a track is born, a worker is no obstacle to the
  planners or the stop check (a candidate's returns are held out of the layer, by design). Once the track exists the
  stop check refuses (22-27 commands a run, 517 comparisons against the worker, 14 passes). Track error 0.031 / 0.078
  m (mean / p95), untracked near the robot at most 1.02 s, phantoms and ghost holds 0.
- Ruling (the user 2026-12-06): this is perception's measured latency limit, reported. The stress set is gated in the
  given condition only (`perception_stats table --stress`). No cut-in holds a yielding worker and leaves the perceived
  robot clear while a new worker is invisible for about a second: a worker at 1 m/s covers the distance first.

### The controls and the timing

- The perceived cells without workers after the tracker's changes (`p_tracker6`: statics 100, beams 40,
  `e3_gap_straight_4` and `r4_from_east` 3 each): 0 tracks, every outcome as `p_tracker5`, every log's frames after
  the Hello equal. The walk-off release needs a track's birth and cannot act there; the given condition runs no
  perception. Neither was rerun for it.
- The review's fixes change only what confirmed tracks and spots that workers stood on do: in those cells the
  tracker confirmed no track, so they still hold.
- Perception p99 at most 12.5 ms a scan in the worker cells (budget 30 ms; 7.0 ms after the review). Its median over the
  runs moved from 4.8 to 7.1 ms with the release while p50 stayed (2.8 and 3.0 ms). That is the host: the same binary
  rerun on 15 of those runs (logs equal) gave 9.1 ms, and after the review it was 5.1 ms. The release runs once per
  worker.

### The Task 9 review (one Opus review) and its fixes

The review (on 9845807e..a09417ce) checked the records' tables against the runs (they match) and found 1 Critical, 2
Important and 5 Minor items:

- **C1 (Critical, latent).** A track's space was "seen free" by rays through any part of the box handed out, which runs
  past the worker by the estimate's error: a worker still standing there and missing one detection could lose its
  track at once, the mechanism behind the 9 contacts. Now no unexplained return may lie inside the box, and the rays
  must cross its core (0.05 m about the footprint's centre) and end beyond the box (e455111e). **M1:** a ray may start
  inside the core.
- **I1.** The cut-in did not stress (above).
- **I2.** The walk-off release could forget a real obstacle: a shape beside the spot, one hidden by the walker at its
  birth, anything else in the spot's column. Now a candidate links to a spot only when the spot's occupant was seen
  stepping off it; the release waits while a track hides the spot and is cancelled when anything is seen on it again;
  only voxels within the worker's height whose streak began after it arrived are forgotten (e455111e). **M5:** once.
- **M2.** A box on a worker's path counted as a ghost whatever its history, so a phantom appearing where a worker had
  walked escaped the phantom gate. The reviewer's rule (the same box held the worker before) made 321-2129 false
  phantoms a cell (`p_workers5`): the export renames boxes. A box on the path is a ghost when it overlaps a place
  where a box held the worker (908a62ca).
- **M3.** The first track and the time untracked near the robot now count from the worker's setting off; the workers
  table's last column is the most in a run (908a62ca).
- **M4.** Record wording (corrected above): a track is forgotten after 10 s without a detection, in view or not; the
  export carries names over; a ghost box's lifetime is shorter than the detection delay; a test comment.

The reruns: `p_workers6` (outcomes as `p_workers4`, 60 of 60; 0 contacts, phantoms and ghost holds 0), `g_stress2` and
`p_stress3` (above). Suites and mutants: in the commits.

### Open after checkpoint 3

- **The blind window (a limitation for the thesis, future work).** A new worker is no obstacle until its track is born
  (about 1 s), and a new static shape until the layer confirms it (2 s). A worker cutting in at 1 m/s from about 1 m
  touches the robot through the lidar and not with ground truth (the stress cell). Handing candidates to the stop
  check, or faster mover detection, would shorten it.
- **5C.** The stopped worker's timeouts (6 perceived, 5 given): the robot waits behind a worker standing in the lane
  for good; the route planner plans around static obstacles only, and nothing decides to wait or go around. The
  deadlock with a yielding worker in the cut-in. A worker walking into the robot: B5 moves with it and can be pinned.
  A stopped worker stays a track, so 5C gets the same input in both conditions.
- The stop check refused no command in the perceived worker runs (`p_workers6`) and the given stress runs; the given
  worker cells refused one cycle (Task 8). Against a worker that does not yield it acted only once the track existed
  (the stress cell).
- Checked, no action: the self-filter's 0.10 m shell (workers stepping close showed no untracked time near the robot
  and no contact); a static shape taken by a coasting track (0 ghost tracks).
- Task 10: map error, the occlusion count, the timing and the records.

### Problems, causes, resolutions (Task 9)

| Problem | Cause | Resolution |
|---|---|---|
| The audit counted a waiting worker as 1081-2008 phantoms a cell | its face's voxels lie a voxel and the noise outside its true footprint | the mover's footprint grown by the tolerance |
| Detection delays of 5.6-12 s | measured from the first return of a worker standing in view, perceived static until it walks | from its setting off |
| The panel touched the worker waiting beside the robot (9 of 20 runs) | close up, the view shows about 0.6 m of a worker (a detection needed 0.8 m); the track ended on its 1.5 s timer | the least height follows the view; a track ends when its space is seen free (ruling 1) |
| The non-yielding crossing did not stress | its worker never came within the stand-off | the cut-in cell (ruling 3) |
| The first cut-in did not stress either (review I1) | it too stayed outside the stand-off (0.132 m) | tightened until a yielding worker is held; the held time in the summary |
| A worker still there could be "seen free" (review C1) | rays through the box's edge, past the worker by the estimate's error | rays through its core; nothing inside it |
| The release could forget a real obstacle (review I2) | any candidate near a spot linked to it; the spot's whole column, whatever came before | linked only to a spot seen stepped off; waits while hidden; the worker's height, voxels since it arrived |
| The ghost rule by name made false phantoms | the export renames boxes | ghosts by the places that held the worker |
| Through the lidar the cut-in touches the worker in every run | a new worker is no obstacle until its track is born (about 1 s); it reaches the robot in 0.5 s | reported as the measured limit; the stress set gated with ground truth only (ruling) |
| A waiting worker's spot stayed a box to the run's end | the layer forgets only what it sees through; nothing looked through the spot again | the track born of the worker releases the spot's voxels not hit since (ruling 4) |
| The checkpoint's first account of ghost boxes (about a second) was wrong | given before the lifetime was measured | the lifetime in the audit and the workers table |

## Task 10: map error, the panel's shadow, timing (checkpoint 4, 2026-12-07)

### The panel's shadow (step 1, 08642bd8)

Every drained scan in the perceived condition counts, per worker and unknown obstacle whose centre lies within the
perception range (6 m), whether any of its 8 corners lies in the carried panel's shadow and whether every corner and
its centre do (the true panel from the plant, the sensor where the scan ended). The count is in the summary only; the
given condition and the logs are unchanged.

### The map error (step 2)

The plant moves the known `brace_left` 1, 3, 5, 8 or 12 cm into the gap (-y in the straight cells, +x in the turn
cells) while the planners keep its map position; 8 gap cells, 10 seeds, three conditions (`g_maperr`: given, with the
stop check, no perception; `p_maperr`: perceived, with the check; `p_maperr_nocheck`: perceived, without it). At 0 cm:
the gap set, 20 seeds (`g_stop2`, `p_final`; without the check `p1`, checkpoint 1's runs on an older build without the
substep contact count). Tables: `perception_stats.py maperror`, `occlusion` and `timing` (Task 10 review I4).

| Offset | Given: reached / contact runs | Perceived with the check | Perceived without it | Smallest clearance given / perceived with the check (m) | Moved brace perceived (runs, with the check) |
|---:|---:|---:|---:|---:|---:|
| 0 cm | 155/160 / 0 | 155/160 / 0 | 155/160 / 0 | 0.032 / 0.032 | - |
| 1 cm | 77/80 / 0 | 77/80 / 0 | 77/80 / 0 | 0.033 / 0.033 | 0 |
| 3 cm | 77/80 / 0 | 77/80 / 0 | 77/80 / 0 | 0.017 / 0.017 | 2 |
| 5 cm | 77/80 / 10 | 71/80 / 8 | 70/80 / 8 | -0.002 / -0.001 | 45 |
| 8 cm | 60/80 / **54** | 39/80 / 0 | 38/80 / 0 | -0.007 / 0.020 | 80 |
| 12 cm | 45/80 / **77** | 21/80 / 1 | 20/80 / 0 | -0.056 / -0.000 | 80 |

- **Within the map tolerance (0.06 m) perception sees the error partly and late.** The moved brace's returns lie
  mostly within the tolerance of its mapped box and are subtracted as known geometry. Up to 3 cm the three conditions
  give the same counts and clearances (the brace perceived in 2 of 80 runs at 3 cm, after 48 and 75 s), and the gaps'
  room (0.056-0.086 m in the tightest) absorbs the error. At 5 cm the brace got a box in 45 of 80 runs, late (13 of the
  40 straight runs, median 21.5 s; 32 of the 40 turn runs, median 19.9 s, the earliest 6.1 s). Both conditions touch it
  (at most 2 mm): given 10 runs, perceived 8. In the 5 straight contact runs it was never perceived; in the 3 turn
  ones it was perceived late (about 23 s), and two of them touched only between the 50 Hz samples. Perceived, 6 more
  runs fail to arrive than given (71 against 77): all 9 failures had the brace perceived, so the gap looked narrower.
- **Beyond the tolerance perception corrects the map.** From 8 cm the moved brace is perceived in every run: 1 contact
  run in 160 (12 cm, 0.2 mm) where the given condition touches in 54 of 80 (8 cm) and 77 of 80 (12 cm, up to 5.6 cm
  deep). Fewer runs arrive (39 and 21 of 80 with the check, 38 and 20 without): the gap is narrower than the robot
  needs and the planners stall or time out in front of it (driving on the map, the given condition fails 20 and 35 of
  80 as well).
- **The perceived contact at 12 cm** (`e3_gap_straight_4_me12` seed 7): the upper arm's collision geom touched the
  brace (0.19 mm, at 77.3 s), just after the stop check found no room to stop for the upper arm against the brace. The
  robot had barely moved since about 26 s (F2 infeasible), the check refused 257 cycles (about 5 s) between 63.9 and
  80.1 s, and from about 88 s the robot stood until the timeout. The check's closest obstacle was the known brace at its
  mapped position; the likely contact point is the part of the moved brace still within 0.06 m of its mapped box,
  hidden by the same tolerance (not confirmed: the logs do not keep the perceived boxes' extents).
- **The stop check** changes the curves little (with and without it they match) and does not in general shorten a
  touch: contact samples with / without it in the five straight 5 cm contact runs were 58/29, 52/2260, 0/0 (substeps
  only), 50/15 and 11/10.

The map tolerance is a design value (about 3 sigma of the lidar's range noise, keeping known gaps at their exact room).
The curve shows its price: a known box that is off by less than the tolerance is not corrected, so known geometry near
tight passages must be accurate to within the passage's room. A measurement, not a gate (plan anti-goal 2).

### The panel's shadow over the perceived runs (step 3)

The final perceived sets (`p_final`, 20 seeds, with the check) and the map-error sets:

| Set | Runs | Objects counted | Object-scans in range | Any corner in the shadow | Every corner and the centre |
|---|---:|---:|---:|---:|---:|
| statics | 100 | 120 | 53,336 | 396 (0.7%) | 0 |
| beams | 160 | 160 | 61,984 | 509 (0.8%) | 0 |
| workers | 60 | 60 | 30,046 | 520 (1.7%) | 0 |
| stress (cut-in) | 20 | 20 | 7,618 | 494 (6.5%) | 0 |
| maperror, with the check | 400 | 400 | 244,864 | 49,281 (20.1%) | 119 |
| maperror, without it | 400 | 400 | 243,334 | 49,885 (20.5%) | 119 |

An object-scan is one object in range in one scan. (The gap and door cells have no unknown obstacle and no worker.)
In the level carry pose the shadow lies above the panel's plane: workers and unknown obstacles are rarely in it. An
object standing on the floor cannot be hidden whole while the panel is above the sensor (the lidar sits about 0.39 m
up, so the segments to its bottom corners pass below the panel): "never whole" holds by construction there. The moved gap brace stands at panel
height beside the edge-on panel: one of its corners is in the shadow in a fifth of the scans, and it is hidden whole in
6 of 400 runs per condition (2-95 scans), the 2026-11-03 deferral's case. None of those runs touched the brace, and
no contact run had it hidden whole. Occlusion-aware planning stays deferred.

### Timing and determinism

- Perception p99 over all 1,360 perceived runs of this task: at most 13.7 ms a scan (budget 30 ms); the median of the
  runs' p99 per set 3.3-7.0 ms; no run's p99 over the budget. Single scans: two went over 30 ms (59.7 and 31.8 ms, two
  runs of `e3_gap_turn_2_me12` with the check); the slowest in the final sets was 27.9 ms.
- The final perceived runs repeat the latest earlier runs of the same code paths frame for frame: the worker cells
  (`p_workers6`, 60 of 60), the stress cell (`p_stress3`, 20 of 20) and the controls (`p_tracker6`, 146 of 146). In
  those 146 control runs (of the 480 non-worker runs) the shadow count and the Task 9 review's fixes changed nothing.

### Verification (step 5)

- The full suites of the packages the phase touched (perception, routing, plant, mpc, medium, campaign; the navigation
  package, whose scenario test failed, was left out: the whole-branch review's C1, below) and the tools' tests (468
  passed, 2 skipped): one failure, `StopCheckQualification.CombinedBrakingWhileTheArmPushesTheBase`. Its
  worker case (`v2_worker_stops_in_lane_nav` seed 15 at 74.62 s: a joint at 0.6 rad/s while turning at 0.165 rad/s,
  the base nearly at rest) went stale with Task 8's D1-D3: no given worker run has that combination now
  (`stack_extremes.py` on `g_workers_d`), and the given lattice runs keep it only in two r4 runs, which follow goal
  scripts a cancel cannot hold. The case is dropped; that combination is not qualified now. The qualification keeps 7
  cases, the plant's travel beyond the check's sweep at most 2.0 mm (tolerance 5 mm; Task 6b's table above lists the 8
  measured then, 2.9 mm at most). The task-level suite runs since Task 8 had not included the
  qualification binary.
- The reference logs (the given condition): EQUAL x3 (`refcheck_t10`).

### Problems, causes, resolutions (Task 10)

| Problem | Cause | Resolution |
|---|---|---|
| The table tool failed on the host | a nested-quote f-string, which needs Python 3.12 (the host's python3 is 3.9) | f862e050 |
| The map-error, shadow and timing tables came from a script outside the repository (review I4) | the analysis was written for the session | `perception_stats.py maperror`, `occlusion`, `timing` |
| The records called perception as blind as the map at 5 cm and claimed 0 contacts from 8 cm (review I1, I2) | written before the per-run boxes and the 12 cm run were counted | corrected with the counts above |
| The stop check was credited with shorter touches (review I3) | one pair of runs | all five pairs reported |
| Two single scans over 30 ms went unreported (review M7) | only the runs' p99 was reported | the slowest scan in `timing` |
| A stop-check qualification case failed in the full suites | Task 8's D1-D3 removed its moment from the worker cell; the task-level runs since did not include the qualification | the case dropped, the combination recorded as not qualified now |

## Phase summary: RQ3 on the plant (2026-12-07)

What the pipeline loses when the obstacles it was not told about come through the lidar. The given condition gets
every scenario obstacle and mover as ground truth; the perceived condition gets the known map and the lidar
([ADR 0022](../adr/0022-perceived-space-as-merged-voxel-boxes.md)). Both with the stop check, 20 seeds, realistic plant,
5B's shipped defaults; perceived `p_final`, given `g_stop2`, `g_workers_stop2`, `g_stress2`.

| Set | Given reached | Perceived reached | Contact runs given / perceived | Phantom boxes | Perception p99, worst (ms) |
|---|---:|---:|---:|---:|---:|
| statics (unknown static obstacles) | 100/100 | 99/100 | 0 / 0 | 0 | 13.7 |
| beams (unknown overhead beams) | 160/160 | 160/160 | 0 / 0 | 0 | 5.2 |
| gaps (nothing unknown) | 155/160 | 155/160 | 0 / 0 | 0 | 4.8 |
| door (nothing unknown) | 54/60 | 54/60 | 0 / 0 | 0 | 7.6 |
| workers (through the lidar) | 55/60 | 54/60 | 0 / 0 | 0 | 3.7 |
| stress cut-in (reported) | 20/20 | 20/20 | 0 / **20** | 0 | 4.6 |

- **The gates hold** (anti-goals 1-5): 0 contact runs in every gated set in both conditions, 0 phantom boxes, no set
  significantly worse than given (Fisher's exact, one-sided), no ghost hold, the given condition's reference logs
  EQUAL, perception's p99 within its budget.
- **What perception costs:** one statics run (door then beam seed 9, a stall), one stopped-worker run (a timeout behind the
  worker, the given condition's failure), and in the stress cell contact in every run: a worker cutting in at 1 m/s from
  about 1 m reaches the robot before its track is born (the blind window: about 1 s for a new worker, 2 s for a new
  static shape; checkpoint 3 ruling: reported as the measured limit).
- **What perception gives:** obstacles the planners were not told about are avoided as if they had been (statics,
  beams); a map that is wrong by more than its tolerance is corrected (map error from 8 cm: 1 contact run in 160, 0.2
  mm, where the map alone touches in 54 and 77 of 80 runs); within the tolerance only partly and late.
- **Open, for 5C:** the stopped worker's timeouts, the yielding worker's deadlock in the cut-in, a worker walking into
  the robot. **Future work:** the blind window (candidates to the stop check, faster mover detection), occlusion-aware
  planning, an ESDF from the same layer.
- Thesis claim I-18 ("onboard lidar perception feeds whole-body collision avoidance in a known site with perceived
  obstacles") is built and validated here on the plant; its status in `thesis/evidence/claims.csv` stays PLANNED for
  the author to move.

## The whole-branch review (2026-12-07)

An independent review of the whole branch (`6bc7f2f7..53b81264`) found 2 Critical, 8 Important and 10 Minor items and
checked the records' numbers against the runs (they match). Re-graded by effect and fixed test-first (each fix's test
fails on its mutant unless said):

| Item | Finding | Resolution |
|---|---|---|
| C1 | The navigation suite failed (24 V2 scenarios, the test expected 23); `plan-expectations.yaml` missed the two new scenarios; Task 10's verification had left the navigation package out | 2655631c |
| C2 (re-graded Important, latent) | The stop check's cull skipped a mover's samples, so D4's entry times were interpolated across the skipped span and its last distance was a bound | movers measured at every sample (a25d8a70); not reproduced in about 20,000 targeted D4 comparisons, so the new test guards the invariance without catching the old mechanism |
| I1 | The stop check never swept the panel against the base; one trace for every self link | the panel-base pair and a trace per pair (0c29d002); the arm links against the base deferred (not in B5's model; the smallest self clearance in every run 4.9 cm) |
| I2 | A static record's overlap could take a confirmed track's detection; a passer-by could link to a post's spot and hand it back | claims before the records; the link needs a first offset below 0.2 m; records kept while referred to (0ee63a2f) |
| I3 | Seen free in one scan, over a short object's top; the near-field height fell to 0; a candidate hidden 0.6 s lost its confirmation; the window's rounding | two scans, the core to the highest return, a 0.35 m floor, candidates kept 1.0 s, the tolerance (0ee63a2f) |
| I4 | Settings that are not finite passed the checks | refused; the yaw travel summed per sample (a25d8a70); the hold's early exit documented as conservative |
| I5 | A goal ending on its route's start part left the search's cells cleared in a still scene | given back when the goal ends (8522028a) |
| I6 | The campaign package did not export its perception dependency | b8341c70 |
| I7 | Default-path changes missing from the comparability log; the stop check's time not reported | the rows added (roadmap); the time below |
| I8 | Three tools missed contacts between the samples; the stats tool's legacy and script edges; the demo server's refused-log handling | 41583bd6 (tools), f3e0b26d (the demo server; untested: its logs are numbered, so a refusing path cannot be named) |
| M1 | With a perception feed the plant could still write the movers' ground truth | 2ec3a8fe |
| M2-M10 | The self-filter's corner shape (not changed: it would change the 0.10 m ruling's geometry), edges unreachable from the session, the Hello's condition keys, stale tests and comments, dead code | recorded with the reasons; stale comments corrected (9ff1b968); dead code and the corner shape: left as they are (user, 2026-12-11) |

**The reruns** (the cells the fixes can change, and a control):

| Set | Runs | Logs equal to before the fixes | Outcome changes |
|---|---:|---:|---:|
| Given worker cells and the stress cell, with the check (`g_workers_stop3`, `g_stress3`) | 80 | 80 | 0 |
| Perceived worker cells and the stress cell (`p_workers7`, `p_stress4`) | 80 | 54 | 0 |
| Perceived control: statics 100, beams 40, gaps 3, door 3 (`p_control`, against `p_final`) | 146 | 146 | 0 |
| Given control with the check: statics 25, beams 24, gaps 6, door 6 (`g_control`, against `g_stop2`) | 61 | 61 | 0 |

- The stop check's fixes change no given run; the tracker's change 26 perceived runs with workers in their details, no
  outcome. The controls repeat frame for frame, so the other sets' runs and the phase summary stand.
- The rerun worker and stress cells: the same reached counts, clearances and gates as the phase summary; the stopped
  worker's track error p95 is 0.333 m in one run (seed 17; 0.193 before, its mean 0.069 m unchanged), the median over
  the runs 0.087 m (0.083).
- The reference logs: EQUAL x3 (`refcheck_wbr`). The full suites of the packages the phase touched, navigation included:
  perception 95 (1 skipped), routing 7, plant 142, mpc 589 (6 skipped), medium 306, campaign 346 (18 skipped),
  navigation 207, the tools 471 (2 skipped); no failure.
- **The stop check's time** (the review's I7; not reported before): its p99 a run in the final perceived sets is at
  most 20.05 ms (the beam cells; median 1.7-5.3 ms per set), its slowest single call 38.35 ms; in the given beam cells
  (`g_stop2`) the slowest call was 67 ms. B5's control period is 20 ms: the check's worst calls exceed it on this
  laptop. Phase 6 measures timing; the cull and a cheaper sweep are the levers.
