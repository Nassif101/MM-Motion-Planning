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
