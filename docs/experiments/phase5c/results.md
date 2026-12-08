# Phase 5C (workers in the robot's way): results

Design: [docs/superpowers/specs/2026-12-07-phase5c-workers-design.md](../../superpowers/specs/2026-12-07-phase5c-workers-design.md).
Plan: [docs/superpowers/plans/2026-12-07-phase5c-workers.md](../../superpowers/plans/2026-12-07-phase5c-workers.md).
Corpus: [corpus_phase5c.json](corpus_phase5c.json); runner: [ensembles.sh](ensembles.sh); tables:
`tools/plant/phase5c_stats.py table --base DIR --new DIR [--gate]`. Run directories are git-ignored and local
(`experiment_runs/phase5c/<NAME>/<set>`).

All runs: MuJoCo plant, realistic mode, lattice routes, F2 + B5 at 5B's shipped defaults, the 2.5 Hz profile, the stop
check on, seeds 1-20 per cell, `--prediction --seed-detail --diagnostics`. "Given": the planners get every scenario
mover as ground truth. "Perceived": movers reach them through the lidar only.

Terms used in the tables:
- **Held:** the time the plant's stand-off kept a yielding worker waiting for the robot (the most held worker of a
  run). A run with a worker held over 20 s counts as a **deadlock**.
- **Contact while moving / stopped:** a run with a robot-worker contact while the robot moved, or one whose contacts
  all came while it stood still (base speed under 0.02 m/s and yaw rate under 0.05 rad/s).
- **Robot / panel distance:** the true smallest distance between the worker's box and the robot's geoms (or the
  panel's), from the plant. The median is over the ticks with the worker within 3 m.

## Task 1: the cells, the measurements and the policy-off baselines (2026-12-08)

### What was added

- A mover can stand between crossings (`dwell_s` in a scenario's mover, 0 to 600 s). Standing is neither walking nor
  held time. Without a dwell a mover's motion is computed exactly as before. Unity's movers do not pause:
  `tools/run_nav_scenario.py` ignores the key.
- The run summary's `worker_stats`: per mover the smallest robot and panel distance, the median robot distance, the
  contact ticks split by moving and stopped, and the time the robot stood within 1.5 m. Summary only: no frame changed
  (reference logs EQUAL x3).
- Three cells (27 V2 scenarios now):
  - `v2_worker_walks_in_nav`: the cut-in with the worker starting at (-12.25, 1.0) and setting off when the robot is
    1.1 m from its lane's midpoint. Run with movers that do not yield, it walks into the robot.
  - `v2_worker_hallway_leaves_nav` and `v2_worker_hallway_stays_nav`: room R4's route. A worker walks west along
    hallway H and stands at x 7.0, between the C1 junction and R4's door, where the 2.0 m hallway leaves 0.75 m on
    each side of it. "Leaves": it stands 30 s, then walks back east. "Stays": it stands for good.
- `phase5c_stats.py` (the tables below) and the runner with the sets `workers`, `cutin`, `stress`, `walkin`, `indoor`,
  `controls`.

### Smokes (seed 1, given, policy off)

- Walk-in: the worker touches the robot (54 contact ticks: 47 with the robot moving, 7 stopped). The 1.1 m trigger
  stays.
- Hallway: the worker stands at x 7.0 from t 41 s; the robot reaches the C1/H junction at about 62 s. With a 20 s
  dwell the worker had left before the robot arrived (reached at 88.5 s, no wait), so the dwell is 30 s: the worker
  leaves at about 71 s, the robot waits behind it and reaches at 98.3 s.
- Stays: the robot creeps up behind the worker (0.05 m) and never arrives; the stall detector or the 480 s deadline
  ends the run.

### Baselines, policy off (`b_given`, `b_perc`; 80 runs each)

| Cell | Condition | Reached | Not reached | Contact runs (moving / stopped) | Deadlock runs | Held median / max (s) | Smallest robot / panel distance (m) | Median robot distance (m) | Median time (s) |
|---|---|---:|---|---:|---:|---:|---:|---:|---:|
| v2_worker_cuts_in_nav (the worker yields) | given | 0/20 | 19 stalled, 1 deadline | 0 (0 / 0) | 20 | 56.6 / 71.7 | 0.038 / 0.038 | 0.10 | - |
| v2_worker_cuts_in_nav (the worker yields) | perceived | 20/20 | | 0 (0 / 0) | 0 | 6.5 / 7.6 | 0.034 / 0.034 | 1.52 | 36.7 |
| v2_worker_walks_in_nav (no yield) | given | 20/20 | | 20 (20 / 0) | 0 | 0 / 0 | -0.050 / -0.039 | 1.86 | 40.9 |
| v2_worker_walks_in_nav (no yield) | perceived | 20/20 | | 20 (20 / 0) | 0 | 0 / 0 | -0.039 / -0.039 | 1.76 | 41.2 |
| v2_worker_hallway_leaves_nav | given | 20/20 | | 0 (0 / 0) | 0 | 0 / 0 | 0.135 / 0.135 | 1.58 | 96.5 |
| v2_worker_hallway_leaves_nav | perceived | 1/20 | 19 failed (no route) | 0 (0 / 0) | 0 | 0 / 0 | 2.139 / 2.139 | 2.33 | 107.4 |
| v2_worker_hallway_stays_nav | given | 0/20 | 11 stalled, 9 deadline | 0 (0 / 0) | 0 | 0 / 0 | 0.043 / 0.043 | 0.12 | - |
| v2_worker_hallway_stays_nav | perceived | 2/20 | 18 failed (no route) | 0 (0 / 0) | 0 | 0 / 0 | 0.248 / 0.266 | 2.33 | 220.2 |

What the baselines show:

- **Cut-in, given:** every run deadlocks. The robot comes within the worker's 0.1 m stand-off, the worker waits for the
  robot and the robot waits for the worker (held about a minute, until the stall detector ends the run).
- **Cut-in, perceived:** no deadlock (held 6.5 s at the median). The robot learns of the worker about a second late,
  is farther along when it reacts, and the two do not lock. This is the cell the design gates in the given condition
  only (G8).
- **Walk-in:** a contact in every run of both conditions, all while the robot moves. No planner avoids a worker who
  sets off this close.
- **Hallway, given:** the robot waits behind the worker. When the worker leaves it goes on (20/20); when the worker
  stays it creeps to 0.04 m and never arrives (0/20), with no decision to wait, re-route or report.
- **Hallway, perceived:** the robot sees the worker standing from corridor C1 at about 43 s. The standing worker
  becomes a static obstacle in the route map and the route is invalidated. In most runs the search for another route
  runs out of its budget and the goal fails at about 51 s (19/20 and 18/20), also in the cell where the worker leaves
  20 s later. The three runs that reached found a route. In "leaves" (seed 20) the search succeeded at 73.7 s, after
  the worker had left. In "stays" (seeds 5 and 17) it found the long way within 4 s: 38 m through door B and the
  hallway's east end against 7 m left on the blocked route, reached at 220 s, passing the worker at 0.25 m. So another
  way to R4 exists, and the search finds it only sometimes.

The other worker cells use the perception phase's last runs on main's code as their baselines (no `worker_stats`: the
contact split and distances are not recorded there):

| Cell | Condition (set) | Reached | Contact runs | Deadlock runs | Held max (s) | Median time (s) |
|---|---|---:|---:|---:|---:|---:|
| v2_worker_crossing_nav | given (`g_workers_stop3`) | 20/20 | 0 | 0 | 0 | 37.0 |
| v2_worker_crossing_nav | perceived (`p_workers7`) | 20/20 | 0 | 0 | 0 | 37.1 |
| v2_worker_late_crossing_nav | given | 20/20 | 0 | 0 | 0.9 | 39.8 |
| v2_worker_late_crossing_nav | perceived | 20/20 | 0 | 0 | 0 | 40.9 |
| v2_worker_stops_in_lane_nav | given | 15/20 | 0 | 0 | 0 | 51.6 |
| v2_worker_stops_in_lane_nav | perceived | 14/20 | 0 | 0 | 0 | 50.5 |
| v2_worker_cuts_in_nav (no yield: stress) | given (`g_stress3`) | 20/20 | 0 | 0 | 0 | 38.2 |
| v2_worker_cuts_in_nav (no yield: stress) | perceived (`p_stress4`) | 20/20 | 20 | 0 | 0 | 38.1 |

### Problems and decisions

| Problem | Cause | Resolution |
|---|---|---|
| With a 20 s dwell the "leaves" worker left before the robot arrived | The robot takes about 62 s to reach the hallway; the worker stands from 41 s | `dwell_s` 30 s (measured on the policy-off smoke) |
| A hold while a mover stands would count as held time | The plant holds a mover whose next position is within the stand-off | A hold during a dwell consumes the dwell and is not held time (`MoverMotion.HoldWhileStandingIsDwellNotBlocked`) |
| A dwelling mover could be parked on the goal | The validator checked only the waiting and the final position | The end a dwelling mover stands at is checked against the start and goal footprints too |
| The plan names `g_workers_stop2`, `g_stress2`, `p_final` as the workers and stress baselines | Main's code is the whole-branch review's fixes, run in `g_workers_stop3`, `g_stress3`, `p_workers7`, `p_stress4` | Those later sets are the baselines (given: frame-equal to the earlier ones; perceived: no outcome changed) |
| Perceived hallway runs fail at about 51 s | The standing worker enters the route map as a static obstacle (43 s) and the search for another route runs out of budget in 37 of 40 runs | Today's behaviour, recorded as the baseline; Tasks 2 and 5 treat the standing worker as a worker (G7) and keep the goal alive |

### Verification

- Tests first for each piece (the dwell, the validator key, the pass-through, the clearances, `worker_stats`, the
  stats tool), each seen failing before its code.
- Reference logs EQUAL x3 (`experiment_runs/phase5c/refcheck_t1`): no existing run's frames changed.
- Suites of the packages changed: plant 146, navigation 209, campaign 348 (18 skipped, as before), and the tools'
  `test_phase5c_stats.py`, `test_perception_stats.py`, `test_plant_campaign.py` (70 passed); no failure. Unchanged
  since the perception phase's last full run and not rerun: perception 95 (1 skipped), routing 7, mpc 589 (6
  skipped), medium 306. These are the phase's starting counts.
