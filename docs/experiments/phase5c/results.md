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
  contact ticks split by moving and stopped, and the time the robot stood within 1.5 m. A contact tick counts as
  stopped when its contact began with the robot measured at rest and the command in effect is still a stop; a contact
  that began while the robot drove is moving to its end (a worker who does not yield shoves a braked robot along, so
  the measured speed at the tick cannot say). Summary only: no frame changed (reference logs EQUAL x3; 12 runs of the
  earlier worker cells frame-equal to the perception phase's logs).
- Three cells (27 V2 scenarios now):
  - `v2_worker_walks_in_nav`: the cut-in with the worker starting at (-12.25, 1.0) and setting off when the robot is
    1.1 m from its lane's midpoint. Run with movers that do not yield, it walks into the robot.
  - `v2_worker_hallway_leaves_nav` and `v2_worker_hallway_stays_nav`: room R4's route. A worker walks west along
    hallway H and stands at x 7.0, between the C1 junction and R4's door, where the 2.0 m hallway leaves 0.75 m on
    each side of it. "Stays": it sets off early (trigger 6.0 m), stands from 41 s, before the robot can see it, and
    stays for good. "Leaves": it sets off late (trigger 4.0 m), stands at 54.6 s just as the robot arrives, and walks
    back east after 8 s: within the policy's 10 s wait, so the cell tests waiting and resuming, not the detour.
- `phase5c_stats.py` (the tables below) and the runner with the sets `workers`, `cutin`, `stress`, `walkin`, `indoor`,
  `controls`.

### Smokes (seed 1, given, policy off)

- Walk-in: the worker touches the robot (54 contact ticks, the contact begun while the robot drove). The 1.1 m
  trigger stays.
- Stays: the worker stands at x 7.0 from t 41 s; the robot reaches the C1/H junction at about 62 s, creeps up behind
  the worker (0.05 m) and never arrives; the stall detector or the 480 s deadline ends the run.
- Leaves: the worker sets off at 49.6 s, stands at 54.6 s and leaves at 62.6 s; the robot slows behind it and reaches
  at 94.8 s (88.5 s with the way free). The first version of this cell (trigger 6.0 m, dwell 30 s) had the worker
  standing from 41 s to 71 s: the policy's 10 s wait would have ended long before it left, and the cell would have
  tested the detour (the Task 1 review's finding).

### Baselines, policy off (`b_given`, `b_perc`; 80 runs each)

| Cell | Condition | Reached | Not reached | Contact runs (moving / stopped) | Deadlock runs | Held median / max (s) | Smallest robot / panel distance (m) | Median robot distance (m) | Median time (s) |
|---|---|---:|---|---:|---:|---:|---:|---:|---:|
| v2_worker_cuts_in_nav (the worker yields) | given | 0/20 | 19 stalled, 1 deadline | 0 (0 / 0) | 20 | 56.6 / 71.7 | 0.038 / 0.038 | 0.10 | - |
| v2_worker_cuts_in_nav (the worker yields) | perceived | 20/20 | | 0 (0 / 0) | 0 | 6.5 / 7.6 | 0.034 / 0.034 | 1.52 | 36.7 |
| v2_worker_walks_in_nav (no yield) | given | 20/20 | | 20 (20 / 0) | 0 | 0 / 0 | -0.050 / -0.039 | 1.86 | 40.9 |
| v2_worker_walks_in_nav (no yield) | perceived | 20/20 | | 20 (20 / 0) | 0 | 0 / 0 | -0.039 / -0.039 | 1.76 | 41.2 |
| v2_worker_hallway_leaves_nav | given | 19/20 | 1 stalled | 0 (0 / 0) | 0 | 0 / 0 | 0.219 / 0.219 | 2.42 | 88.6 |
| v2_worker_hallway_leaves_nav | perceived | 19/20 | 1 stalled | 0 (0 / 0) | 0 | 0 / 0 | 0.244 / 0.244 | 2.43 | 90.1 |
| v2_worker_hallway_stays_nav | given | 0/20 | 11 stalled, 9 deadline | 0 (0 / 0) | 0 | 0 / 0 | 0.043 / 0.043 | 0.12 | - |
| v2_worker_hallway_stays_nav | perceived | 2/20 | 18 failed (no route) | 0 (0 / 0) | 0 | 0 / 0 | 0.248 / 0.266 | 2.33 | 220.2 |

What the baselines show:

- **Cut-in, given:** every run deadlocks. The robot comes within the worker's 0.1 m stand-off, the worker waits for the
  robot and the robot waits for the worker (held about a minute, until the stall detector ends the run).
- **Cut-in, perceived:** no deadlock (held 6.5 s at the median). The robot learns of the worker about a second late,
  is farther along when it reacts, and the two do not lock. This is the cell the design gates in the given condition
  only (G8).
- **Walk-in:** a contact in every run of both conditions, begun while the robot drives (in 5 given and 3 perceived
  runs a later touch also finds the robot braked and at rest). No planner avoids a worker who sets off this close.
- **Hallway, leaves:** the robot slows behind the worker and goes on when it leaves, in both conditions (19/20; the
  worker costs 0 to 6 s). In the perceived condition the worker is first seen walking, so it is a track that stops,
  not a static obstacle. The one run not reached in each condition (given seed 11, perceived seed 8) stalled in R4's
  door mouth, at (7.9, 13.4), after the worker had left: the door's known stall (Phase 5B), not the worker.
- **Hallway, stays, given:** the robot creeps to 0.04 m behind the worker and never arrives (0/20), with no decision to
  wait, re-route or report.
- **Hallway, stays, perceived:** the robot sees the worker standing from corridor C1 at about 43 s. The standing
  worker becomes a static obstacle in the route map and the route is invalidated. In 18 of 20 runs the search for
  another route runs out of its budget and the goal fails (between 50.5 and 68.2 s; seed 20 at 97.1 s). In seeds 5
  and 17 the search found the long way within 4 s: 38 m through door B and the hallway's east end against 7 m left on
  the blocked route, reached at 220 s, passing the worker at 0.25 m. So another way to R4 exists, and the search finds
  it only sometimes.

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
| The first "leaves" cell (trigger 6.0 m, dwell 30 s) would have tested the detour, not waiting (Task 1 review) | The worker stood from 41 s to 71 s; the policy's 10 s wait starts when the standing worker blocks the route (about 43 s) and ends long before it leaves | The worker sets off late (trigger 4.0 m), stands as the robot arrives and leaves after 8 s; baselines rerun |
| A hold while a mover stands would count as held time | The plant holds a mover whose next position is within the stand-off | A hold during a dwell consumes the dwell and is not held time (`MoverMotion.HoldWhileStandingIsDwellNotBlocked`) |
| A dwelling mover could be parked on the goal | The validator checked only the waiting and the final position | The end a dwelling mover stands at is checked against the start and goal footprints too |
| The plan names `g_workers_stop2`, `g_stress2`, `p_final` as the workers and stress baselines | Main's code is the whole-branch review's fixes, run in `g_workers_stop3`, `g_stress3`, `p_workers7`, `p_stress4` | Those later sets are the baselines (given: frame-equal to the earlier ones; perceived: no outcome changed) |
| Perceived "stays" runs fail from 50.5 s on | The standing worker enters the route map as a static obstacle (43 s) and the search for another route runs out of budget in 18 of 20 runs | Today's behaviour, recorded as the baseline; Tasks 2 and 5 treat the standing worker as a worker (G7) and keep the goal alive |

| A braked robot shoved by a worker counted as "moving" (Task 1 review) | The split used the measured speed at the tick; a worker who does not yield pushes the robot along | The split goes by how the contact began and the command in effect (`ContactSplit`); walk-in baselines rerun |
| A contact between two 50 Hz samples would pass the gate (Task 1 review) | `worker_stats` samples contacts once a cycle; the run's contact count includes physics substeps | The gate fails a contact run with no moving and no stopped tick; `--report-contacts` reports contacts without gating (the perceived stress and walk-in sets) |
| A walk ending within rounding of an end skipped the dwell there and doubled the next (Task 1 review) | Two different tolerances for "the end is reached" | One test (`MoverMotion.AStepEndingJustShortOfAnEndStillDwellsThere`) |
| The reference logs have no movers, so they did not show that runs with movers are unchanged (Task 1 review) | The three reference runs are static cells | Control `ctl_t12`: the three worker cells and the stress cell, given, seeds 1-3, 12 of 12 frame-equal to `g_workers_stop3` and `g_stress3` |
| Resuming a partly finished lattice set failed on the host | `plant_campaign.py`'s resume check imports `yaml`, which the host's Python lacks | The remaining cells were run by name (`--cells`); the runner's "a rerun skips finished runs" needs PyYAML on the host |

### The Task 1 review

An independent review of the task (no Critical, four Important, minors). All four Important findings were fixed, each
with a test first: the contact split, the "leaves" cell's timing, the gate's blind spot between samples, and the
missing frame check for runs with movers (the rows above). It recomputed every cell of both tables
from the run summaries: all matched. The minors fixed: the dwell's tolerance, a clearance test that passed without the
panel filter (a low box nearer the base added), the distance shortcut widened from 5 to 6 m, and three statements of
this record (the walk-in's stopped ticks, the perceived failure times, the two perceived "leaves" runs that took the
long way and failed at 176-177 s in the first version of the cell).

### Verification

- Tests first for each piece (the dwell, the validator key, the pass-through, the clearances, `worker_stats`, the
  stats tool, and each review fix), each seen failing before its code.
- Reference logs EQUAL x3 (`experiment_runs/phase5c/refcheck_t1`, and `refcheck_t23` after the review fixes): no
  existing run's frames changed. Runs with movers: control `ctl_t12`, 12 of 12 frame-equal.
- Suites at the task's commit: plant 146, navigation 209, campaign 348 (18 skipped, as before), the tools' three
  changed files 70 passed. Unchanged since the perception phase's last full run and not rerun then: perception 95 (1
  skipped), routing 7, mpc 589 (6 skipped), medium 306. These are the phase's starting counts.
- After the review fixes (run together with Tasks 2 and 3, below): every suite green.

## Task 2: who is a worker (2026-12-08)

No run behaves differently yet: nothing reads the worker view, and `workers.policy` is off.

- **The planners' world** (`World`) now says what each mover is: a scenario mover, a perceived track, or a box with a
  full pose (the demo's dragged obstacles, F2's own reserved boxes). `mover_states(now)` lists them with their
  velocity. Standing workers are kept as annotations (`set_standing_workers`): never obstacles, never in `at()`.
  `with_extra_movers` gives a copy of the world with extra zero-velocity boxes (F2's planning world in Task 4).
- **Perception** exports the workers it found standing (`PerceptionUpdate::standing`): a worker-sized detection that
  stood still for `confirm_s`, for as long as it stands there. The feed writes them into the world at the latency.
- **The worker view** (`workers_of`): scenario movers and tracks, then the standing workers. A dragged box is never a
  worker, whatever its size (`Workers.DemoBoxesAreNotWorkers`).
- **The `workers:` block** of `medium.yaml` and `medium_5hz.yaml`: the switch (off) and the policy's values; an unknown
  key is rejected.

| Problem | Cause | Resolution |
|---|---|---|
| A standing worker hidden for a few scans (the panel's shadow, someone passing in front) would drop out of the export and come back | The plan's rule was "still holds returns this scan" | Exported while its occupant was on the spot within `track_coast_s` (1.5 s) and nobody has stepped off it (`Tracker.AStandingWorkerHiddenForAMomentStaysStanding`); a worker who leaves unseen stays "standing" up to 1.5 s longer |
| Any worker-sized shape that never moves is exported as standing (a post, a bollard) | The tracker cannot tell a person standing from a post of the same size | Accepted by the design (G7): such a shape gets the person's 0.4 m. A cell where it changes the outcome is named in the results |

The task's review (no Critical, two Important, both fixed):

| Problem | Cause | Resolution |
|---|---|---|
| A standing worker who settles more than 0.1 m from where its record was made (a step sideways, a partial first view) dropped out of the export for good | The export used the walk-off's 0.1 m "on the spot" radius | The export has its own clock: someone within half a footprint (0.25 m) of the record's centre (`Tracker.AStandingWorkerWhoShiftsALittleStaysStanding`) |
| The export's three guards (stood records only, nobody stepped off, the cutoff) were not exercised by the tests | The pallet is never a detection; no assertion between the step-off and the track's birth; the record was forgotten on the cutoff's scan | Three tests (`ALostCandidatesRecordIsNotAStandingWorker`, the step-off assertion, `AStandingRecordWithoutItsOccupantStopsBeingExported`), each shown to fail with its guard removed |

Limits recorded from the review: a worker hidden for longer than 1.5 s is forgotten and, seen again, comes back under
a new name after another 2 s (a new block and a new wait for the policy); a worker who steps off unseen can be listed
twice for up to 1.5 s (as a track and as the standing record); a worker-sized shape whose candidate was dropped
before it had stood 2 s (seen only partly for a few scans) is never exported: it stays an ordinary obstacle.

Verification: tests first (`World.*` 3 new, `Tracker.*` 3 new, `PerceptionFeed.AppliesStandingAtLatency`,
`Workers.*` 3, `MediumConfig.*` 2 new). Reference logs EQUAL x3 (`refcheck_t23`); control `ctl_t12` 12 of 12
frame-equal. Suites: mpc 592 (6 skipped), perception 98 (1 skipped), medium 312, plant 147, navigation 209, campaign
365 (18 skipped), the tools 477 (2 skipped); no failure.

## Task 3: the worker policy (2026-12-08)

Pure logic (`WorkerPolicy`), not yet called by a run. Once per medium cycle it takes the workers and the route ahead
and says:

- **Who stands still:** slower than 0.15 m/s for 2 s, or found standing by perception. A standing worker counts as
  walking again only above 0.3 m/s for 0.5 s, or 0.3 m from where it stood, so a speed that flickers does not make
  the block come and go.
- **Who is in the way:** a standing worker whose box grown by 0.4 m meets the route's band (0.385 m to each side)
  within 6 m ahead. It blocks the route for as long as it stands there, whatever route the robot takes meanwhile;
  otherwise the next re-plan would choose the blocked way again. A worker no longer reported loses its block at once.
- **The wait:** while blocked, a route at most 25 % and 5 m longer than what was left may be taken at once; a longer
  way round only 10 s after the block began. A search that finds nothing gives one "blocked" event at 10 s.
- **A new goal** makes the blocks anew and restarts the wait; a reset forgets everything.

| Problem | Cause | Resolution |
|---|---|---|
| A worker standing just behind the robot would have blocked the route | A band rounded at the robot's end reaches 0.385 m behind it | The band ends flat at the robot and where the 6 m reach cuts it; it is rounded at the route's own corners |
| The tests and the code were written together (the build tree was busy with the baseline runs), so no test was seen failing first | | Three mutants run against the tests, all caught: no hysteresis (2 tests fail), a vanished worker keeps its block (2), the block follows the current route (1) |

The task's review (no Critical, four Important, all fixed with tests first):

| Problem | Cause | Resolution |
|---|---|---|
| After the robot had passed beside one standing worker, a second worker blocking the way later got no 10 s wait | The wait counted from the goal's first block, and that block stays in the map while its worker stands | A blocked episode runs only while a block is in the way of the route the robot is on (`ALaterWorkerGetsItsOwnWait`) |
| After a new goal a block could stay in the session's map with no worker in the way | The policy forgot which blocks it had reported, so it reported no change | It remembers them across the new goal and reports the dropped block (`NewGoalDropsABlockTheNewRouteDoesNotMeet`) |
| A "blocked" event could fire while the robot drove a route found by a later search | Nothing withdrew an earlier failed search | `route_found()`; the header says what the session does on each signal and defines the blocked remainder |
| A worker who stops beside the robot would have blocked the robot's own place | The band's flat end only excluded workers behind the robot | A worker counts as in the way only when it stands ahead of the robot (`AWorkerBesideTheRobotDoesNotBlockItsOwnPlace`) |
| One cycle without a block restarted the wait and allowed a second "blocked" (a standing detection that drops out and returns) | The episode ended at the first empty cycle | A gap of up to 2 s does not end the episode (`AShortGapDoesNotRestartTheWait`) |

Not changed (recorded): the block stays where the worker came to stand while the worker shuffles less than 0.3 m, so
it can sit up to 0.3 m from the worker's present place. F2 plans against the worker's present place.

Verification: `test_worker_policy` 21 tests (the plan's eleven, the route band and its degenerate routes, a worker
found standing, a block that stays whatever the route, the review's seven); campaign suite 365 (18 skipped) at the
task's commit, no failure.

## Task 4: F2 keeps people first; checkpoint 1 (2026-12-08)

### What was built

- **Reserved boxes.** For a walking worker F2 keeps three boxes clear: the strip the worker sweeps in the next 3 s if
  it walks on, the worker's box where it is (it stops), and the strip 1 s behind it (it turns back). For a standing
  worker: its box. Each is grown so that F2's arm and panel rows keep 0.4 m from the worker and the base 0.47 m.
- **F2's own world.** F2 plans in a copy of the world with these boxes added. B5, the stop check and the arm hold keep
  the real world and their margins.
- **Too late to stop short.** While the robot is inside a walking worker's strip, the stepper refuses B5's commands
  and brakes at the limits, as for a refusal of the stop check. The strip is left out of F2's world, so no plan turns
  infeasible because of it.
- **Close to a standing worker.** A robot a few centimetres inside a standing worker's clearance (tracking error
  while passing) plans on; deeper, with the worker ahead, it holds; with the worker behind, it drives on.
- **Slow pass.** The planner's seeds drive at half speed within 1 m of a standing worker.
- **The switch.** `plant_campaign --worker-policy` (or `workers.policy` in the medium config). The policy runs every
  control cycle. Off: nothing is called.

### Checkpoint 1 (`c1b_given`, `c1b_perc`; policy on; 120 runs each)

Baselines: the policy-off runs of Task 1 (`b_given`, `b_perc`) for the cut-in and the walk-in, the perception phase's
last runs for the others. "Stopped" and "moving" contacts as defined at the top.

| Cell | Condition | Reached, before / now | Contact runs now (moving / stopped) | Deadlock runs, before / now | Smallest robot / panel distance now (m) | Median time, before / now (s) |
|---|---|---:|---:|---:|---:|---:|
| Crossing | given | 20/20 / 20/20 | 0 | 0 / 0 | 0.964 / 0.964 | 37.0 / 40.1 |
| Crossing | perceived | 20/20 / 20/20 | 0 | 0 / 0 | 0.832 / 0.832 | 37.1 / 40.1 |
| Late crossing | given | 20/20 / 20/20 | 0 | 0 / 0 | 0.392 / 0.392 | 39.8 / 44.2 |
| Late crossing | perceived | 20/20 / 20/20 | 0 | 0 / 0 | 0.555 / 0.555 | 40.9 / 43.9 |
| Stopped worker in the lane | given | 15/20 / 0/20 | 0 | 0 / 0 | 0.434 / 0.434 | 51.6 / - |
| Stopped worker in the lane | perceived | 14/20 / 0/20 | 0 | 0 / 0 | 0.436 / 0.436 | 50.5 / - |
| Cut-in, the worker yields | given | 0/20 / 20/20 | 0 | 20 / 0 | 0.177 / 0.363 | - / 40.8 |
| Cut-in, the worker yields | perceived | 20/20 / 14/20 | 0 | 0 / 6 | 0.099 / 0.099 | 36.7 / 40.7 |
| Cut-in, the worker does not yield (stress) | given | 20/20 / 20/20 | 0 | 0 / 0 | 0.177 / 0.363 | 38.2 / 40.8 |
| Cut-in, the worker does not yield (stress) | perceived | 20/20 / 20/20 | 6 (6 / 0); before 20 | 0 / 0 | -0.038 / -0.038 | 38.1 / 40.8 |
| Walk-in (no yield) | given | 20/20 / 20/20 | 20 (0 / 20); before 20 (20 / 0) | 0 / 0 | -0.038 / 0.231 | 40.9 / 42.1 |
| Walk-in (no yield) | perceived | 20/20 / 20/20 | 20 (20 / 0); before 20 (20 / 0) | 0 / 0 | -0.039 / -0.035 | 41.2 / 42.8 |

Against the design's "done when" lines for this checkpoint:

- **Cut-in, the worker gives way, given: met.** No deadlock in 20 of 20 (before: 20 of 20). The robot stops short, the
  worker walks on and is never held, the run reaches.
- **Cut-in, the worker does not give way, given: met.** Still no contact run.
- **Walk-in: met in the given condition.** No contact while the robot moves (before: every run). In all 20 runs the
  worker walks into the robot after it has stopped; these are counted and reported. In the perceived condition the
  robot learns of the worker later and is still braking when it is touched (20 runs, as before): reported.
- **Crossing and late crossing: success as today** (20 of 20 in both conditions). The people-first wait and the slow
  pass cost 2.9 to 4.4 s of the run's median time. In the crossing the panel stays 0.83 to 0.96 m from the worker; in
  the late crossing the robot's smallest distance is 0.39 m (given) and 0.56 m (perceived), and in 4 of the 20 given
  runs the robot held for about 6 s.
- **Stopped worker in the lane: not met yet, as expected.** The robot waits 0.43 m from the worker and never passes:
  the route is re-planned around a standing worker only in Task 5. Before, 14 to 15 of 20 runs squeezed past at B5's
  margins. The loss is significant in both conditions (Fisher p < 0.001); 18 of the 20 given runs end by the stall
  detector, 2 by the deadline.
- **Perceived cut-in with a worker who gives way: reported, not gated** (design G8). No contact, but 6 of 20 runs end
  in a standstill (a significant loss against the 20 of 20 without the policy, Fisher p = 0.010): the worker stopped
  0.1 m in front of the robot, the robot does not creep past (G8), and neither moves until the run ends. In these
  runs the robot stands in the path of a worker who gave way, which anti-goal 3 forbids in a gated cell; G8 accepts
  it here. Without the policy all 20 reached, by creeping past the worker at 0.03 m. Task 5 turns the standstill into
  a "blocked" report.
- **Perceived cut-in with a worker who does not give way:** contact runs fall from 20 of 20 to 6 of 20.

Controls, policy off: 12 runs of the earlier worker cells in each condition (`ctl_t4b`, `ctl_t4b_perc`), 12 of 12
frame-equal to the perception phase's logs in both.

### Problems and decisions

| Problem | Cause | Resolution |
|---|---|---|
| A short F2 stop plan did not stop a moving robot (it rolled 1.3 m in 5 s while F2 planned a stop every cycle) | B5 reads the end of a medium plan as "continue on the route at cruise" | "Stop as soon as it can" is a hold in the stepper (the command refused, the braking hold sent), not an F2 plan |
| First checkpoint run: the robot crept to 0.05 m of a worker standing in its lane | The same reading of a plan's end: inching past the end of a plan that stops at a reserved box, B5 drove on into the box, which only F2 knows; and a box shrunk to wherever the robot was gave way every cycle | The stepper holds when the robot reaches the end of a followed plan that ends at a reserved box; a stop box gives way by at most 5 cm; deeper, with the worker ahead, the robot holds. Now 0.43 m |
| First checkpoint run: the perceived cut-in fell from 20/20 to 3/20, with 12 contact runs | A worker known standing who steps off was unknown to the planners until its track was born (about 1 s), or for 2 s if it stopped again; the robot, passing more slowly and shifted aside, scraped it with the panel | Perception keeps exporting that worker at the place it is seen until its track is born. Now 14/20 and no contact |
| The seeds' speed share is the only place the slow pass acts (the plan's cost reference does not use it) | By design of the speed schedule | Kept; its effect is not measured apart from the people-first wait. Tuning is left to checkpoint 2 |

The first checkpoint run (`c1_given`, `c1_perc`) is superseded by the rerun above; its numbers are in the two rows
that describe it.

### After the task's review

The review (no Critical, one Important, minors) found that the hold for a robot deep inside a standing worker's
clearance had no way out: it refused every command, a turn away included, and counted a worker level with the
robot's side as "ahead". No re-route could have released it.

| Problem | Cause | Resolution |
|---|---|---|
| The hold near a standing worker could never be released (review) | Every command was refused while the robot was more than 5 cm inside the worker's clearance with the worker's centre ahead of its own | Only two kinds of command are refused: one that brings the robot closer to the worker, and driving forward while the worker is still to be passed (one robot length straight on does not take the robot away from it). A turn away, and driving on from a worker level with the robot's side or behind it, pass |
| The review's fix as first written made the perceived cut-in worse again: 2/20 reached, 6 contact runs; the perceived stress cell 15 contact runs (`c1c_perc`) | It refused only commands that come closer. Sliding along a worker who stopped 0.1 m beside the robot's front comes no closer, so the robot drove on past it | The second kind of refusal above. Smoke, 4 seeds, perceived: cut-in 4/4 reached without contact, stress 3/4 without contact |
| A second, narrow review of this one rule (before any further ensemble) found three more faults | (1) "Less deep after a robot length" counted as leaving, though the depth is the smallest overlap and falls while the robot is still sliding past: a worker 0.1 m beside the panel, up to 0.27 m ahead of the robot's centre, was passed. (2) A box not deep for one cycle released B5 at full command (a contact in the smoke). (3) The hold's arm stop was checked against B5's world, without the worker: in two traced runs the stopping arm swung the panel into the worker with the base at rest | (1) Leaving means: never deeper on the way and out of the deep range after a robot length (1.4 m). (2) A deep box counts for 0.5 s after it was last deep. (3) For a worker hold the world the arm stop is checked in carries the workers' boxes; B5's world is as before afterwards. Driving forward is any forward speed on a curve wider than 0.3 m (a speed threshold let the robot creep in bursts). Tests: four straight-on geometries, a turn that comes closer and one that does not, a flickering box, the hold's world; the "closer" check shown necessary by a mutant. Smoke, 4 seeds, perceived: cut-in 4/4 reached without contact |
| The plan-end hold could drop after a same-goal route change (review) | The followed plan's record was erased at its first delivery; a route change delivers the same plan again | The record stays while that plan is followed |
| A crossing test could not fail (review) | It asked 0.3 m of the panel; without the policy the panel already keeps 0.66 m | It asks 0.85 m (0.96 m with the policy) |
| Three checkpoint runs of about 1.5 h each | The ensembles ran before the task's review, and again after each fix | From here the order is: code, smokes of a few seeds, the task's review and its fixes, then the ensembles, once (user, 2026-12-08). The cut-in, stress and walk-in cells are measured again in checkpoint 2's run, not rerun now |

Recorded limit: next to a worker who stopped straight in front of the robot, a turn on the spot is refused in both
directions (a front corner of the panel swings towards the worker either way). A re-route cannot start there; the
robot waits until the worker moves, and Task 5 reports it "blocked".

The given cells of the third run (`c1c_given`: cut-in 20/20 without deadlock, stress without contact, the walk-in's
contacts all into a stopped robot) equal the table above. The perceived rows of the table for the cut-in, the stress
cell and the walk-in are from before the review's fix; checkpoint 2 replaces them.

**The policy on in cells without workers** (`ctl_on_given`, `ctl_on_perc`: the statics cells and the door corpus,
seeds 1-2, against the perception phase's control logs):

- Given: 14 of 14 runs frame-equal.
- Perceived: 10 of 12 frame-equal. The two that differ are `v2_unknown_pallet_nav` (seeds 1 and 2), the exception the
  design names (G7): part of the unknown pallet is seen as a worker-sized shape standing still, so it gets a person's
  0.4 m. Both runs reach without contact, in 43.0 and 43.2 s (without the policy 43.5 and 42.7 s).

### Verification

Tests first for each piece; the two stepper tests found the plan-end behaviour. Reference logs EQUAL x3
(`refcheck_t4`, `refcheck_t4b` after the checkpoint's fixes, `refcheck_t4c` and `refcheck_t4d` after the review's).
Suites: perception 102 (1 skipped), medium 321, campaign 375 (18 skipped), the tools 478 (2 skipped); no failure.

## Task 5: around a standing worker, wait, another route, "blocked", resume; checkpoint 2 (2026-12-08)

### What was built

- **The worker layer.** A standing worker in the robot's way becomes a block in the route map: its box grown by
  0.4 m, marked occupied. The map is the perception's layer (or the plain map without one) plus these blocks. It goes
  through the same path as a perceived obstacle: the robot's own cells are cleared, a route the block cuts is planned
  again, the robot holds meanwhile.
- **The ladder.** A new route that is at most 25 % and 5 m longer than what was left passes beside the worker and is
  taken at once. A longer way round is held back until the worker has blocked the way for 10 s. A search that finds
  no route does not fail the goal: the search runs again when the map changes or every 10 s, and after 10 s the goal
  reports "blocked".
- **"Blocked" is a report, not an end** (`GoalEventKind::Blocked`). The goal keeps its state and its deadline. A
  robot held in front of a worker for 10 s with a route still tracked reports it too.
- **Resume.** When the worker walks on (or is no longer reported) the block lifts, the map changes, and the route is
  planned again from where the robot stands.
- **Waiting is not a stall.** The stall detector does not count the time the robot waits for a worker; a goal that
  waits for good ends by its deadline.
- **A new goal** starts the wait again; a reset clears the blocks. A destination asked for inside a worker's block is
  refused, like one inside any obstacle.
- The summary's `worker_policy` gains: blocks made, routes they invalidated, routes taken beside a worker, long ways
  round, searches without a route, "blocked" reports, and the time each first happened.

### Smoke (seeds 1-2, both conditions, policy on), before the task's review

| Cell | Given | Perceived |
|---|---|---|
| Stopped worker in the lane | reached in 41.7 and 42.5 s, passes beside at 0.72 and 0.79 m | reached in 42.3 and 43.2 s, beside at 0.75 and 0.76 m |
| Hallway, the worker leaves | reached in 92.6 and 95.2 s; one block, no long way, no "blocked"; 0.65 m | reached in 93.7 and 93.3 s; the same; 0.67 m |
| Hallway, the worker stays | "blocked" 10 s after the block (53 s); 30 searches without a route; the goal ends by its 480 s deadline; the robot waits 2.3 m away | the same |
| Cut-in, the worker yields | reached in 40.8 s, the worker never held | reached in 40.5 s, the worker never held |
| Crossing, late crossing | as at checkpoint 1 | as at checkpoint 1 |

In the "stays" cell the long way through door B (38 m) exists, but the route search runs out of its iteration budget
in these seeds, as it did in 18 of 20 baseline runs. "Blocked" is the outcome the design accepts for that case.

### Checkpoint 2 (`c2_given`, `c2_perc`; policy on; 160 runs each; run once, after the task's review)

Baselines as at checkpoint 1; the two hallway cells against Task 1's policy-off runs. These rows also replace
checkpoint 1's perceived rows for the cut-in, the stress cell and the walk-in (measured there before a review fix).

| Cell | Condition | Reached, before / now | Contact runs, before / now | Deadlock runs, before / now | Runs beside / long way / "blocked" | Smallest robot distance now (m) | Median time, before / now (s) |
|---|---|---:|---:|---:|---:|---:|---:|
| Stopped worker in the lane | given | 15/20 / 20/20 | 0 / 0 | 0 / 0 | 20 / 0 / 0 | 0.704 | 51.6 / 42.6 |
| Stopped worker in the lane | perceived | 14/20 / 20/20 | 0 / 0 | 0 / 0 | 20 / 0 / 0 | 0.716 | 50.5 / 43.0 |
| Hallway, the worker leaves | given | 19/20 / 20/20 | 0 / 0 | 0 / 0 | 0 / 0 / 0 | 0.638 | 88.6 / 93.5 |
| Hallway, the worker leaves | perceived | 19/20 / 20/20 | 0 / 0 | 0 / 0 | 0 / 0 / 0 | 0.665 | 90.1 / 93.6 |
| Hallway, the worker stays | given | 0/20 / 0/20 | 0 / 0 | 0 / 0 | 0 / 0 / 20 | 2.316 | - / - |
| Hallway, the worker stays | perceived | 2/20 / 0/20 | 0 / 0 | 0 / 0 | 0 / 0 / 20 | 2.276 | 220.2 / - |
| Cut-in, the worker yields | given | 0/20 / 20/20 | 0 / 0 | 20 / 0 | 0 / 0 / 0 | 0.177 | - / 40.8 |
| Cut-in, the worker yields | perceived | 20/20 / 14/20 | 0 / 0 | 0 / 6 | 0 / 0 / 6 | 0.098 | 36.7 / 40.7 |
| Cut-in, the worker does not yield (stress) | given | 20/20 / 20/20 | 0 / 0 | 0 / 0 | 0 / 0 / 0 | 0.177 | 38.2 / 40.8 |
| Cut-in, the worker does not yield (stress) | perceived | 20/20 / 20/20 | 20 / 6 (all while moving) | 0 / 0 | 0 / 0 / 0 | -0.038 | 38.1 / 40.8 |
| Walk-in (no yield) | given | 20/20 / 20/20 | 20 / 0 | 0 / 0 | 20 / 0 / 0 | 0.115 | 40.9 / 41.9 |
| Walk-in (no yield) | perceived | 20/20 / 20/20 | 20 / 0 | 0 / 0 | 20 / 0 / 0 | 0.043 | 41.2 / 41.6 |
| Crossing | given | 20/20 / 20/20 | 0 / 0 | 0 / 0 | 0 / 0 / 0 | 0.964 | 37.0 / 40.1 |
| Crossing | perceived | 20/20 / 20/20 | 0 / 0 | 0 / 0 | 0 / 0 / 0 | 0.832 | 37.1 / 40.1 |
| Late crossing | given | 20/20 / 20/20 | 0 / 0 | 0 / 0 | 0 / 0 / 0 | 0.392 | 39.8 / 44.2 |
| Late crossing | perceived | 20/20 / 20/20 | 0 / 0 | 0 / 0 | 0 / 0 / 0 | 0.555 | 40.9 / 43.9 |

Against the design's "done when" lines:

- **Stopped worker on the spine: met.** No run waits behind the worker (before: 5 given and 6 perceived runs did not
  reach). All 40 runs take a route beside the worker at once and pass 0.70 m or more from it, 7 to 9 s sooner than the
  runs that reached before.
- **Indoor, the worker leaves: met.** 20 of 20 in both conditions: the robot waits, the block lifts, and it reaches R4
  by the short way, with no long way and no "blocked". It keeps 0.64 m or more from the worker (before: 0.22 m) and
  takes about 4 s longer.
- **Indoor, the worker stays: met as "blocked"** (a departure from the design's D5; see "Task 7"). In all 40 runs the goal reports "blocked" 10 s after the block
  began, is not failed, and the robot waits 2.3 m from the worker without contact until the goal's 480 s deadline.
  The long way is never taken: with the 0.4 m clearance the worker also closes R4's door to it (above). Before, the
  robot crept to 0.04 m (given) or the goal failed at once (perceived, 18 of 20).
- **Cut-in, the worker gives way, given: met** (20 of 20, no deadlock). **Perceived: reported** (design G8): 14 of
  20 reach; 6 end in a standstill without contact (the worker stopped 0.1 m in front of the robot, the robot does not
  pass it), each reported "blocked" (how these six runs come to a stand is corrected under "Task 7"). The loss against the 20 of 20 without the policy is significant (Fisher
  p = 0.010); without the policy the robot crept past the worker at 0.03 m.
- **Cut-in, the worker does not give way: given met** (no contact). **Perceived:** contact runs fall from 20 to 6 of
  20 (the lidar's blind window; reported).
- **Walk-in: met, and beyond.** No contact at all in either condition (before: every run). The worker waiting 1.0 m
  beside the lane is in the way by the policy's measure, so the route is planned 0.4 m clear of it before it sets
  off, and the robot is out of its path when it walks.
- **Crossing and late crossing: no worse** in success; 2.9 to 4.4 s slower by the people-first wait and the slow pass
  (as at checkpoint 1).

**Cells without workers, policy on** (`ctl2_on_given`, `ctl2_on_perc`: the statics cells and the door corpus, seeds
1-3, 24 runs each, against the perception phase's control logs; 21 given and 18 perceived runs have such a log, the
door corpus' other runs have none and were not compared): given 21 of 21 frame-equal. Perceived 14 of 18 frame-equal; the
four that differ are `v2_unknown_pallet_nav` (seeds 1-3) and `v2_gate_right_swing_nav` (seed 3), where part of the
unknown obstacle is seen as a worker-sized shape standing still (the design's named exception, G7): all four reach
without contact, within 0.5 s of their times without the policy, with no route block made.

**Worker cells, policy off** (`ctl2_off_given`, `ctl2_off_perc`: the three worker cells and the stress cell, seeds
1-3): 12 of 12 frame-equal to the perception phase's logs in each condition.

### Problems and decisions

| Problem | Cause | Resolution |
|---|---|---|
| A goal submitted where a worker stands was rejected, not queued behind the worker | The goal's validator reads the route map, which holds the block | Kept: a destination inside a worker's clearance is refused like one inside any obstacle; the goal already waiting goes on waiting |
| A robot waiting behind a worker would have been ended as "stalled" after 45 s | The stall detector saw no progress | Waiting for a worker (a hold for one, or a blocked route) counts as no stall; the goal's deadline ends it |
| A robot held in front of a worker with a route still tracked would never report "blocked" | The policy reports only when the search finds no route | A hold for a worker that lasts 10 s is reported too, once |

### The task's review (before any ensemble)

No Critical, four Important, all fixed with a test first:

| Problem | Cause | Resolution |
|---|---|---|
| Perceived: a worker walking away from where it stood became a route block again and again (two blocks, two re-plans in each perceived cut-in smoke run) | Perception goes on reporting a worker it knew standing at the place it is seen until its track is born; the policy took every such report as "standing" at once | Found standing, a worker is still at once only when first reported; once it has walked, it is still again only after keeping to one place for 2 s (`WorkerPolicy.AStandingDetectionThatWalksIsNotStillAgainAtOnce`) |
| A failed search kept the goal alive whenever any block existed, also one the robot had passed long before: no "blocked" report, no stall, silent retries to the deadline | The test was "a block is in the map" | The goal is kept only while a worker blocks the way of the route the robot is on |
| The long-way branch had no test: deleting the hold-back passed every test | The hallway cell's seed reports "blocked" (with the 0.4 m clearance the worker also closes R4's door to the long way) | `Session.TheLongWayIsHeldBackUntilTheWaitEnds`: a destination farther along the hallway; the 34.9 m way through door B is found, held back and taken 10.0 s after the block; shown to fail without the hold-back. The search's statistics are counted once per search, not on every tick a route is held |
| The policy-on controls predated the task | They ran before it | Rerun with the checkpoint's ensembles (below) |

Also: what is left of the blocked route is taken from the route the robot is on, each cycle (it could be stale or
infinite); "replans" counts the routes a worker's block cut, in both conditions alike; the test of the stopped worker
asks that the route beside is taken within a second.

In the "stays" cell the worker's 0.4 m clearance also covers the approach to R4's 1.05 m door from the east (the door
spans x 7.30 to 8.35; the clearance reaches x 7.65; the robot is 0.77 m wide), so no route to R4 exists while the
worker stands there, and "blocked" is the cell's outcome in the given condition by construction.

## Task 6: the panel kept away from workers: cut (2026-12-08)

Not built. The user cut it at checkpoint 2 (the design's D4: "cutting it is the user's call"). G5 and D4 are not
met: F2 has no cost term for the panel's distance to workers and no preference for the side pose away from a worker.

Reasons:

- No "done when" line of the design's D6 depends on it.
- Where the planner has a choice, the robot and the panel already stay well clear with Tasks 4 and 5: in the crossing
  the panel stays 0.83 to 0.96 m from the worker (0.66 m without the policy); the robot passes the stopped worker at
  0.70 m or more and waits 0.64 m or more from the hallway's worker.
- The close cases are the too-late ones (the robot's smallest distance in the cut-in: 0.18 m given, 0.10 m
  perceived; in the late crossing: 0.39 m).
  There the worker comes to a robot that is already held, so a preference among arm poses has nothing to act on.
- The cost: the term, its review and one more round of ensembles, and a new cost term in F2 could disturb cells that
  now pass.

What follows from the cut:

| Item | Change |
|---|---|
| `workers.panel_range_m`, `workers.panel_weight` (named in `medium.yaml` since Task 2, never read by a planner) | Removed from `WorkerConfig`, the loader and both profiles; either key is now refused as unknown (`MediumConfig.LoadsTheWorkersBlock`) |
| The thesis introduction, contribution 3 ("including a preference for payload configurations that keep the object away from the predicted path of a worker") | To be reworded to what is built: the planner keeps the robot and the carried object clear of a worker's predicted path and 0.4 m from a standing worker. Done with the pending edits of the introduction (branch `thesis-introduction`) |
| The roadmap's "worker-aware panel positioning" item under 5C | Marked not built; future work |
| The closing ensembles (Task 8) | Run without a panel term; no `c3_*` sets exist |

## Task 7: the whole-branch review (2026-12-08)

One review of the whole branch (ee65ed95 to a8b72d04) by a separate agent, before the closing ensembles. It
reproduced every row of checkpoint 2's table, the baselines, the Fisher test and the controls from the run logs, and
found the anti-goals kept in the gated cells: no contact while the robot moves, and no run in which the robot waits
0.1 s or longer in a walking worker's path. F2's longest solve in the 368 runs is 225 ms (limit 400 ms). It reported
4 Critical and 7 Important findings. Each was checked against the code and the logs before anything was changed, and
graded again by what it does to a run. No ensemble ran during the fixes; smokes only.

### Findings and what was done

| Finding | Checked | Resolution |
|---|---|---|
| C1. The stop at the end of a followed plan (in front of a worker's reserved box) was lost when the route changed for the same goal | Real, smaller than graded: the planner carries the plan on under a new plan number, the stop was kept by plan number, so each such route change let the robot creep about 2 mm | The stop is carried to the new plan number at both places a same-goal route is set. `ClosedLoop.ASameGoalRouteChangeKeepsThePlanEndHold` (three route changes while held: the robot moves less than 0.1 mm) |
| C2. The margin check against a worker's box reads only the 8 closest pairs of a stage and could miss a link | Not reproduced: over 13608 placements of a box around the robot (3 arm poses, 72 directions, 7 distances, 3 box sizes, 3 turns of the box), wherever the box is within 0.1 m of a margin the result with 8 pairs equals the result with all of them | No change. `Problem.MarginViolationCountsEveryLinkAgainstTheBox` stays as a guard |
| C3. The six perceived cut-in runs that stand still are not only "too late" cases (below) | Real as a description; the outcome is the design's (G1, G8) | Record corrected (below). No code change; a ruling asked of the user |
| C4. Making the policy the default would have left no way to switch it off, the 4-joint profile behind, and the site plan check broken | Real | `SessionConfig::worker_policy` is unset / on / off; `plant_campaign --no-worker-policy`; the Python runner passes either flag or none. `medium_4joint.yaml` names the workers block. `plan-expectations.yaml` names every scenario again (three worker cells were missing and `check_site_plans.py` exited); a test keeps the two files in step. The tests that need the policy off are pinned at the flip (Task 8) |
| I1. Blocks and waits outlived their goal | Real: a canceled goal left its worker's block in the route map; a new goal was judged against what was left of the old goal's route | The policy and the report restart at every goal's end, not only at a new goal; only the route of the goal being driven makes blocks. `Session.AGoalThatEndsLeavesNoWorkerBlockBehind` (seen failing); `Session.ANewGoalAwayFromTheWorkerIsNotHeldBack` (a guard: it passed before too) |
| I2. Two timers could report "blocked" twice for one wait, or not at all when a hold flickered | Real | One report per wait (`BlockedReport`): a hold counts through gaps of up to 2 s, and the policy's report and the hold's are one. Four tests |
| I3. A worker leaving while the robot is on the long way re-planned nothing (design G2) | Real | When the workers a long way was taken for are seen clear of the place they stood, the route is planned again. In the given condition only (below) |
| I4. Thresholds of the policy, F2 and the hold that disagree | (a), (c): by design (the hysteresis keeps a jittering track from flickering; the "closer" check covers tight arcs). (b): a plan that ends where it starts has no stop of its own; never seen in a run | No change. A stop for (b) was written and taken out again by the review of the fixes: F2's plan for a turn in place is such a plan, and the stop would have refused the turn. (d) deferred |
| I5. The arm stop of a worker hold did not always know the worker's box; the command guard ran before the hold | Real | A box that was deep in the last 0.5 s stays in the arm stop's world; the hold is decided before the command guard (no stop-check refusal is logged for a command the hold replaces). `ClosedLoop.ALatchedDeepBoxStaysInTheArmStopsWorld`, `ClosedLoop.AWorkerHoldIsDecidedBeforeTheCommandGuard` |
| I6. Perception: a worker known standing who steps aside and is then seen only partly lost its status and became an ordinary obstacle (0.05 m, no clearance) | Real | The record made from such a lost candidate is a standing worker's too. `Tracker.AStandingWorkerWhoStepsAsideAndIsSeenPartlyStaysAWorker` |
| I7. The long way was never driven to its end; with recorded routes "blocked" was never sent | Real: the "stays" cell's worker closes R4's door, against the design's D5 | A third indoor cell (below). With recorded routes the report is sent as an event. Keeping a held-back search over map changes that do not concern it: deferred |

Minor findings fixed on the way: a field left from the cut Task 6 (`WorkerPlanInputs::workers`) removed; two lines of
the plan no longer name files outside the repository's tracked files.

### Corrections to the records above

- **The perceived cut-in's six standstills** (seeds 4, 5, 13, 14, 15, 20; checkpoint 2). They were described as the
  worker stopping 0.1 m in front of a robot that then does not pass. The logs show more: at 20.22 s a 4 m route beside
  the worker is found and accepted. At 20.24 s the worker's block (its box with the 0.4 m clearance, about 740 cells)
  enters the route map and covers the robot's own first motion. Every later search then ends with "no valid first
  motion from the start", the robot stands, reports "blocked" at 30.2 s, and the goal runs to its deadline. So the
  robot is not only too late; it also has no route out of a clearance it is already inside. The result (a standstill
  without contact, reported) is unchanged.
- **The "stays" cell** closes R4's door with the worker's clearance. The design's D5 asked for a worker that does not.
  The cell stays as the evidence for "blocked"; the long way has its own cell now.
- **The policy-on controls** ran 24 runs per condition; 21 (given) and 18 (perceived) have a reference log.

### The third indoor cell: `v2_worker_hallway_detour_nav`

The worker walks west along hallway H and stands for good at the C1 junction (x 6.2), clear of R4's door. Smokes,
seeds 1 and 2, policy on:

| Condition | Outcome |
|---|---|
| Given | 2 of 2 reach R4 by the long way (door B, the east bay, hallway H from the east) at 229.5 and 231.0 s: the block at 42.9 s, the long way taken 10.0 s later, no contact, 0.65 m or more from the worker |
| Perceived, first version of I3 | 0 of 2: 3 long ways and 3 turns back in 50 s, then a search from the middle of a turn failed the goal |
| Perceived, final | 2 of 2 at 234.2 and 231.0 s, one long way, no turning back, no contact, 0.71 m or more |

`Session.HallwayWorkerClearOfTheDoorIsPassedTheLongWay` (given) and
`Session.OnTheLongWayAPerceivedWorkerBehindTheRobotIsNoReasonToTurnBack` (perceived) drive the cell to its end.

### Problems and decisions

| Problem | Cause | Resolution |
|---|---|---|
| Perceived: on the long way the robot turned back to the worker, again and again | Once the robot has turned away, perception reports a standing worker no more (out of view), or its track shifts by 0.3 to 0.8 m while half hidden behind the robot. The first version of I3 took a lifted block for "the worker left" | The re-plan needs the worker seen clear of the place it stood (outside its block's box), and is acted on in the given condition only. With perception the long way is kept once taken. `WorkerPolicy.ADetoursWorkerOutOfSightAsksForNothing`, `WorkerPolicy.ADetoursWorkerWhoOnlyShiftsAsksForNothing` |
| Perceived: the track of a worker standing for good wandered 1.4 m (from x 6.2 to 7.6) while half hidden, and stood there as a second "worker" for 8 s | The tracker fits a velocity to the centres of partial views | Not fixed (a change to the tracker needs its own ensembles). Recorded as a limit of the perceived condition |
| The session test of the long way ended at the first turn | The test's loop stopped at the first tick in which the plant does not step; that tick also occurs when one leg of a route ends and the next begins | The loop stops after three such ticks running |

### The review of the fixes (before the closing ensembles)

One Opus review of the fix diff, read-only. No Critical, one Important, five Minor:

| Problem | Cause | Resolution |
|---|---|---|
| A turn in place next to a worker's box would never have been driven (Important; reached by no test or smoke) | The stop written for I4 (b) also fell on F2's plan for a turn in place, at the robot's own place: every command refused, the turn included | That stop is taken out again; I4 (b) stays as it was |
| A worker seen partly aside (I6), then whole, then walking off, handed back only the part of its spot below 0.6 m; what it left above stayed in the map at the panel's height | The new record took its height from the partial view's returns | The record has the height and size the worker was known to have. `Tracker.AWorkerSeenPartlyAsideHandsBackItsWholeHeightWhenItWalksOff` (seen failing: top 0.58 m) |
| A long way was recorded for every standing worker with a block, also one passed beside earlier: when the worker in the way left, no plan followed while the other still stood | The record took all blocks | Only the workers in the way at that moment. `WorkerPolicy.ALongWayIsTakenForTheWorkersInTheWayNotForOnePassedBefore` |
| One test of the policy passed without the code it names | Its step had no worker, so another rule cleared the record | The step shows the worker walking clear |

Two notes on comparability, no code change:

- **The tracker fix (I6) is not behind the policy switch.** Perceived runs with the policy off can differ from the
  perception phase's logs where a worker known standing steps aside and is seen partly. A difference in the perceived
  policy-off controls is therefore not by itself the policy leaking; each differing run is looked at.
- **Cycles held for a worker are decided before the stop check's guard** (I5). The stop check's refusal and
  ghost-hold counts in worker cells are not comparable with checkpoint 2's. The tables of this phase read neither.

### Limits recorded, not fixed

- A worker who stops within the robot's clearance leaves the robot standing until the worker moves (the cut-in,
  perceived; C3). A ruling is asked of the user.
- G2's re-plan on the long way is not acted on with perception, and no run exercises it in the given condition
  (unit tests of the policy only; no cell has a worker who leaves during the long way).
- Deferred minor findings: the hold latch and the followed stop are not cleared at every change of goal or leg (no
  effect found); a worker beyond a sharp turn of the route is not "ahead" (I4 d); the arm stop is not checked again
  in the cycle after a guard's refusal (I5 b); a held-back search is restarted by every perceived map change (I7 b);
  constants in code that could be configuration, and the three places that read the reserved boxes' names (M3); the
  gate of `phase5c_stats.py` does not separate a wall contact from a stopped worker's contact in one run (M5).
- The ROS 2 medium node and Unity do not have the worker policy or a mover's dwell; the cells of this phase are the
  plant's.

### Verification

On the fixes and the new default together (commits 829eac6e, 8e52db78, 3b2f1352, 2fbccaa0, db7c7e24):

| Check | Result |
|---|---|
| Perception suite | 104 tests, 1 skipped, no failure |
| Navigation suite | 209 tests, no failure |
| Medium suite | 328 tests, no failure |
| Campaign suite | 397 tests, 18 skipped, no failure |
| Tools (pytest) | 642 passed, 2 skipped |
| Reference logs (`refcheck_wbr2`, the policy on by default) | EQUAL in all three repetitions of the three runs |
| The switch, one run each (`smoke_final_on`, `smoke_final_off`) | No flag: the policy on. `--no-worker-policy`: off |

No ensemble ran between checkpoint 2 and the closing runs.

## Task 8: the closing runs (2026-12-09)

Run once, on the reviewed code with the policy as the shipped default (commit db7c7e24), after the whole-branch
review and the review of its fixes. 472 runs, every one with a summary:

- `final_given`, `final_perc`: the sets `workers`, `cutin`, `stress`, `walkin`, `indoor` (9 cells, 20 seeds, 180 runs
  per condition), no flag (the policy on by default).
- `final_off_given`, `final_off_perc`: the new long-way cell with `--no-worker-policy` (20 seeds each), its baseline.
- `final_ctl_on_given`, `final_ctl_on_perc`: the cells without workers and the door corpus, the policy on (seeds 1-3,
  24 runs each).
- `final_ctl_off_given`, `final_ctl_off_perc`: the three worker cells and the stress cell with `--no-worker-policy`
  (seeds 1-3, 12 runs each).

Baselines as at the checkpoints: the perception phase's last runs (`g_workers_stop3`, `g_stress3`, `p_workers7`,
`p_stress4`) for the three spine cells and the stress cell, Task 1's policy-off runs (`b_given`, `b_perc`) for the
cut-in, the walk-in and the first two hallway cells, `final_off_*` for the long-way cell.

| Cell | Condition | Reached, before / now | Contact runs, before / now | Deadlock runs, before / now | Runs beside / long way / "blocked" | Smallest robot distance now (m) | Median time, before / now (s) |
|---|---|---:|---:|---:|---:|---:|---:|
| Stopped worker in the lane | given | 15/20 / 20/20 | 0 / 0 | 0 / 0 | 20 / 0 / 0 | 0.704 | 51.6 / 42.6 |
| Stopped worker in the lane | perceived | 14/20 / 20/20 | 0 / 0 | 0 / 0 | 20 / 0 / 0 | 0.716 | 50.5 / 43.0 |
| Hallway, the worker leaves | given | 19/20 / 20/20 | 0 / 0 | 0 / 0 | 0 / 0 / 0 | 0.638 | 88.6 / 93.5 |
| Hallway, the worker leaves | perceived | 19/20 / 20/20 | 0 / 0 | 0 / 0 | 0 / 0 / 0 | 0.665 | 90.1 / 93.6 |
| Hallway, the worker stays in the door | given | 0/20 / 0/20 | 0 / 0 | 0 / 0 | 0 / 0 / 20 | 2.316 | - / - |
| Hallway, the worker stays in the door | perceived | 2/20 / 0/20 | 0 / 0 | 0 / 0 | 0 / 0 / 20 | 2.276 | 220.2 / - |
| Hallway, the worker stays clear of the door (the long way) | given | 0/20 / 19/20 | 0 / 0 | 0 / 0 | 0 / 20 / 0 | 0.556 | - / 231.5 |
| Hallway, the worker stays clear of the door (the long way) | perceived | 7/20 / 19/20 | 0 / 0 | 0 / 0 | 0 / 20 / 0 | 0.584 | 235.6 / 231.0 |
| Cut-in, the worker yields | given | 0/20 / 20/20 | 0 / 0 | 20 / 0 | 0 / 0 / 0 | 0.177 | - / 40.8 |
| Cut-in, the worker yields | perceived | 20/20 / 14/20 | 0 / 0 | 0 / 6 | 0 / 0 / 6 | 0.098 | 36.7 / 40.7 |
| Cut-in, the worker does not yield (stress) | given | 20/20 / 20/20 | 0 / 0 | 0 / 0 | 0 / 0 / 0 | 0.177 | 38.2 / 40.8 |
| Cut-in, the worker does not yield (stress) | perceived | 20/20 / 20/20 | 20 / 6 (all while moving) | 0 / 0 | 0 / 0 / 0 | -0.038 | 38.1 / 40.8 |
| Walk-in (no yield) | given | 20/20 / 20/20 | 20 / 0 | 0 / 0 | 20 / 0 / 0 | 0.115 | 40.9 / 41.9 |
| Walk-in (no yield) | perceived | 20/20 / 20/20 | 20 / 0 | 0 / 0 | 20 / 0 / 0 | 0.043 | 41.2 / 41.6 |
| Crossing | given | 20/20 / 20/20 | 0 / 0 | 0 / 0 | 0 / 0 / 0 | 0.964 | 37.0 / 40.1 |
| Crossing | perceived | 20/20 / 20/20 | 0 / 0 | 0 / 0 | 0 / 0 / 0 | 0.832 | 37.1 / 40.1 |
| Late crossing | given | 20/20 / 20/20 | 0 / 0 | 0 / 0 | 0 / 0 / 0 | 0.392 | 39.8 / 44.2 |
| Late crossing | perceived | 20/20 / 20/20 | 0 / 0 | 0 / 0 | 0 / 0 / 0 | 0.555 | 40.9 / 43.9 |

The 16 rows shared with checkpoint 2 equal it in every column: the whole-branch review's fixes changed no outcome in
these cells. The policy is on in all 360 `final_given` and `final_perc` runs and off in all 40 `final_off_*` runs.
F2's longest solve over all 472 runs is 208 ms (limit: the 400 ms period).

### The design's "done when" table (D6)

| Cell | Done when | Result |
|---|---|---|
| Stopped worker on the spine | No timeout behind the worker; the robot passes at least 0.4 m from them | **Met.** 20 of 20 in both conditions (before 15 and 14). Every run takes a route beside the worker and passes 0.70 m or more from them |
| Cut-in, worker gives way | Given: no deadlock, the run reaches. Perceived: reported | **Given: met** (20 of 20, no deadlock; before 0 of 20, all deadlocks). **Perceived: reported.** 14 of 20 reach; 6 stand in front of the worker, report "blocked" and end at the deadline without contact. A significant loss against 20 of 20 without the policy (Fisher p = 0.010), where the robot crept past at 0.03 m |
| Cut-in, worker does not give way | Given: still 0 contact runs. Perceived: contacts reported | **Given: met** (0 contact runs). **Perceived:** contact runs fall from 20 to 6 of 20, all in the lidar's blind window |
| Walk-in | No contact while the robot moves; contacts into a stopped robot reported | **Met.** No contact at all in either condition (before: every run) |
| Indoor, worker leaves | The robot waits, resumes on the short way and reaches R4 | **Met.** 20 of 20 in both conditions, no long way, no "blocked" |
| Indoor, worker stays | The long way through door B, or "blocked" within the 10 s; no contact | **Met, in two cells.** Worker in R4's door: "blocked" after 10 s in 40 of 40 runs, no contact, the robot waits 2.3 m away. Worker clear of the door: the long way in 40 of 40 runs, 19 of 20 reach in each condition, no contact |
| Crossing, late crossing | No worse than today | **Met.** 20 of 20 in every row; 2.9 to 4.4 s slower by the people-first wait and the slow pass |
| Cells without workers | Run-for-run equal to main; perceived G7 cells named | **Met.** Below |

**The long-way cell.** Without the policy the given robot never arrives: 19 of 20 runs stall beside the worker at the
C1 junction (closest 0.04 m) and one ends at the deadline. With perception and no policy the worker becomes a static
obstacle in the route map and 7 of 20 runs find the long way by that; the others stall, end at the deadline or fail in
the route search. With the policy all 40 runs wait 10 s, take the long way once and never turn back; 19 of 20 arrive in
each condition (Fisher, the gain: p < 0.001 given and perceived), about 231 s after the start.

The two runs that do not arrive (given seed 15, perceived seed 4) end the same way: the long way is driven, and the
robot stalls in R4's door mouth, turning in from the east, 0.044 m from the frame and 0.6 to 0.8 m from the worker.
The door corpus shows this stall without any worker at about this rate (5B's close: R4 57 of 60). Whether the worker's
clearance beside the door adds to it was not separated; one run in 20 does not show it.

**Cells without workers, policy on** (`final_ctl_on_*` against the perception phase's control logs; 21 given and 18
perceived runs have such a log): given 21 of 21 frame-equal. Perceived 14 of 18 frame-equal; the four that differ are
the four of checkpoint 2 (`v2_unknown_pallet_nav` seeds 1-3, `v2_gate_right_swing_nav` seed 3: a worker-sized part of
the unknown obstacle, the design's G7). All four reach without contact and make no route block.

**Worker cells, policy off** (`final_ctl_off_*` against the perception phase's logs): 12 of 12 frame-equal in each
condition. The switch gives back the behavior before this phase, and the tracker fix that is not behind the switch
(Task 7, I6) changes none of these runs.

### Problems and decisions

| Problem | Cause | Resolution |
|---|---|---|
| The 20-seed pass did not start after the 3-seed pass | The runner's check for finished runs imports `yaml` once a set directory holds finished lattice runs; the host's Python has none (known since Task 1) | Seeds 4-20 were run by name (`--seed-list`), which never reaches the check. No run was lost or repeated. PyYAML is installed for the host's Python since (the user, 2026-12-09): a partly finished lattice set resumes again |
| One long-way run in 20 does not arrive, in each condition | A stall in R4's door mouth at the end of the long way (above) | Recorded; the door turn is 5B's known limit, not this phase's |

### Verification

The closing runs are on the code the suites and the reference logs were verified on (Task 7 "Verification"); no code
changed after them. The runs were watched while they ran (per cell, every 30 minutes).

## Phase summary (2026-12-09)

The three failures this phase began with, 20 seeds each, before against now:

| Failure | Given, before / now | Perceived, before / now |
|---|---|---|
| A worker stops in the robot's lane: the robot waits to the deadline or squeezes past | 15/20 / 20/20 reached | 14/20 / 20/20 reached |
| A worker cuts in and gives way: both wait | 0/20 / 20/20 reached (20 / 0 deadlocks) | 20/20 / 14/20 reached (crept past at 0.03 m before; now 6 standstills, reported) |
| A worker walks into the robot's path | 20 / 0 contact runs | 20 / 0 contact runs |

- **What was built:** one switch (`workers.policy`, on by default). People first at crossings: F2 keeps clear of
  where a walking worker may be and waits short of it. A 0.4 m clearance to workers in F2 and the route planner. A
  standing worker in the way becomes a block in the route map: a short way round at once, a long way after 10 s, and
  "blocked" as a report when there is no way, with the goal kept. Standing people are workers with perception too.
  B5 and the stop check are unchanged ([ADR 0023](../../adr/0023-workers-in-the-medium-and-route-layers.md)).
- **No contact in the given condition** in any of the 180 closing runs. With perception the only contacts left are
  the stress cell's 6 of 20 (a worker who does not give way, inside the lidar's blind window; before: 20 of 20).
- **What it costs:** 2.9 to 4.4 s at a crossing. With perception, 6 of 20 runs of the yielding cut-in end standing in
  front of the worker: the worker stops inside the robot's clearance before the lidar has it, and the robot does not
  back up. Whether it should turn away there is asked of the user. (Answered and built the same day: the amendment
  below. With the back-off the perceived yielding cut-in reaches in 20 of 20.)
- **Not built:** the panel-distance preference (Task 6, cut by the user). **Limits:** the re-plan when a worker
  leaves during a long way is acted on with ground truth only and exercised by no run; a worker-sized static shape is
  treated as a person (two control cells, no outcome changed); the ROS 2 medium node and Unity do not have the policy.
- **Run retention** (`experiment_runs/phase5c`, local, 2.3 GB). Kept, as the tables above need them: `final_given`,
  `final_perc`, `final_off_given`, `final_off_perc`, the four `final_ctl_*` sets, `b_given`, `b_perc`, and the
  perception phase's `g_workers_stop3`, `g_stress3`, `p_workers7`, `p_stress4`, `g_control`, `p_control`. Deleted on
  the user's word (2026-12-09): the checkpoints' sets (`c1*`, `c2_*`, `ctl*`), the smokes and the reference checks;
  their console logs stay. Checkpoint 2's table is repeated by the closing runs; checkpoint 1's rows (Task 4) can no
  longer be recomputed from runs.

## Amendment: backing off from a worker inside the clearance (2026-12-09)

Design note: [the back-off amendment](../../superpowers/specs/2026-12-09-phase5c-back-off-amendment.md). Branch
`phase5c-turn-away`.

### The case and the rulings

With perception, 6 of 20 runs of the yielding cut-in ended with the robot standing 0.10 m from a worker until the
deadline (the phase summary above). The worker stops inside the robot's 0.4 m clearance before the lidar has them. The
robot had no way to regain the distance: it does not back up, and the route search could not start from inside the
worker's block. The user ruled twice on 2026-12-09: first a slow straight back-off after the 10 s wait, then, when
that resolved 2 of the 6, a swing of the arm before it ("Try the swing then").

### What was built

- **The back-off.** At the moment "blocked" would be reported, a robot without the room to turn on the spot beside a
  worker's block backs straight off at 0.15 m/s until it has that room, at most `workers.backoff_m` (0.6 m). The
  route is then searched again at once. `backoff_m: 0` is Phase 5C as merged.
- **The swing.** When the back-off's command is refused because the panel, held askew, would pass too near the
  worker, the arm's first joint turns the panel away first (0.2 rad/s, at most `workers.backoff_swing_rad`, 0.3 rad).
  The base stands while the arm swings, and the arm stands while the base backs.
- **The checks, on every command held for 0.5 s.** The robot is in no walking worker's path. It comes no nearer to a
  worker, as it knows them, than it stood when the back-off began. It comes no nearer to anything that is then closer
  than 0.10 m. The stop check is asked. A refusal brakes the robot and ends the back-off.
- **Records.** Events `worker_backoff_start` and `worker_backoff` (distance, swing, why it ended, which check
  refused); the summary's `worker_policy` has `backoffs`, `backoff_m` and `backoff_swing_rad`.

### Results (`bo_perc`, `bo_given`, `bo_ctl_perc`; run once, after the review and its fixes)

180 runs. The base is Phase 5C's closing runs (`final_*`).

| Cell | Seeds | Reached, closing / now | Runs equal to the closing run, frame for frame |
|---|---|---|---|
| Yielding cut-in, perceived | 20 | 14/20 / **20/20** | 14 of 20 (the other 6 are the 6 standstills) |
| Yielding cut-in, given | 20 | 20/20 / 20/20 | 20 of 20 |
| Stress cut-in (the worker does not give way), both conditions | 20 each | 20/20 / 20/20 | 40 of 40 |
| Walk-in, both conditions | 20 each | 20/20 / 20/20 | 40 of 40 |
| Crossings and the stopped worker, both conditions | 3 each | unchanged | 18 of 18 |
| The three hallway cells, both conditions | 3 each | unchanged | 18 of 18 |
| Controls without workers, perceived | 3 each | unchanged | 24 of 24 |

- **The six standstills are resolved.** Each of the six runs makes one back-off and reaches the goal. No "blocked"
  report, no contact, and no worker is held longer than 20 s (6 runs before, 0 now; the longest hold is 17.3 s). The
  one-sided Fisher test of 14/20 against 20/20 gives p = 0.010: the loss the closing runs recorded is taken back.
- **The robot never comes nearer to the worker than it stood.** In each of the six runs the smallest true distance
  to the worker over the whole run equals the standing run's (0.098 to 0.100 m). The smallest distance between the
  panel and the robot's own body is 0.152 m or more (standing runs: 0.152 to 0.153 m).
- **Nothing else changed.** A back-off happens in no other run. All 174 other runs are equal to the closing runs frame
  for frame.

| Seed | Swing (as the joint turned) | Back-off | Goal reached after |
|---|---|---|---|
| 13 | none | 0.53 m | 59.4 s |
| 20 | none | 0.56 m | 59.3 s |
| 4 | 0.046 rad | 0.53 m | 59.6 s |
| 15 | 0.064 rad | 0.51 m | 59.5 s |
| 14 | 0.081 rad | 0.54 m | 62.6 s |
| 5 | 0.095 rad | 0.53 m | 61.3 s |

The 14 runs without a standstill take 40.7 s at the median, as before. A run with a back-off takes about 20 s longer:
the 10 s wait, the back-off, and the way round the worker.

### Problems and decisions

| Problem | Cause | Resolution |
|---|---|---|
| After 0.3 m (the ruled distance) the route search still found no path. | The search is forward-only and its first motion is a turn. The footprint's corners sweep a circle of 0.60 m, 0.14 m more than the front face. | The back-off ends when the robot has the room to turn on the spot beside the block. The cap is 0.6 m. This differs from the first ruling; the user confirmed it on 2026-12-09, after the runs. |
| The first check, "no deeper into any reserved box", refused a back-off that moved away from the worker, and passed one that took the panel toward the worker's lidar cells. | A box's depth is its shortest way out. A sideways drift of 4 mm counted as "deeper". | The check is the distance to the worker as the robot knows them: their own box and what stands in their reserved box. |
| The straight back-off resolved only 2 of the 6 standstills. | In the other 4 the arm holds the panel askew beside the worker. Backing straight would take the panel past a lidar cell of the worker at 0.06 to 0.08 m. The refusal was correct. | The swing (the user's second ruling). The worker rule became "never nearer than the robot stood when the back-off began", because the swing gains room and the backing uses part of it. |
| The first swing never moved the arm in the realistic plant, while the record said 0.3 rad. | The realistic arm follows a streamed joint trajectory only. The swing was sent as joint velocities. | The swing is sent as a hold marked to stream a short arm plan (`CycleOutput::stream_arm_plan`). |
| My first "never nearer" table for the user was wrong. | It measured the base outline only and left out the panel. | Corrected to the user and in the design note. All distances here are the true clearance of the whole robot. |

### The review (one, before the runs)

The review found nothing that leads to a contact. It found two things that change what the robot does, and smaller
ones. Each was fixed with a test that failed first.

| Problem | Cause | Resolution |
|---|---|---|
| The robot backed inside a walking worker's path (0.27 m in 2 s in the test). | The back-off never asked the path rule (people first: in a walking worker's path the robot stops). The distance rule cannot see it from inside a strip. | A walking worker's path refuses the back-off and the swing. |
| On the realistic arm the base began to back 0.17 s before the arm had stopped. The swing on record was short by up to 0.02 rad (seed 5: 0.080 rad on record, 0.095 rad turned). | The stepper judged "at rest" and the swing's total on its own commands. The realistic arm follows its own stop of 0.5 s. | Rest is what the plant's arm does. The limit and the record count the joint's travel, the stop included. |
| The panel was swung past a lidar reading at 0.060 m that it stood 0.071 m from. | Only the end of the 0.5 s look was checked. A corner swung past something is nearest on the way. | The checks look at four states along the way. |
| "Refused" could be reported with the base still moving. A base moving forward when the back-off began ended it. | The refusal was reported at once. | The hold brakes first. "Refused" is reported at rest. |
| A base that did not answer the backward command was commanded back until the goal's deadline. | Nothing checked the way made. | The back-off ends after 1 s without a centimeter of way (`stalled`). |
| A back-off cut off by its goal's end left no record. Nothing marked a back-off's start. | The record was written at the normal ends only. | The start event, and the end `goal`. |
| Lidar readings beside a walking worker's strip counted as the worker. Readings along it did not. | "In the reserved box" was judged by the world's axes, and a strip is aligned with the walk. | The box's own frame. |
| After a back-off the medium planner planned on every tick until its schedule caught up (5 plans after 2 s). | The schedule stood still during the back-off. | It moves with the back-off. |

No second review was made after the fixes (one review per task). The six standstill seeds were run again on the fixed
code before the ensembles, with the same outcome as in the table above.

### Limits recorded, not fixed

- The swing checks the panel against the base and every part of the robot against the world. It does not check the
  arm's other links against the base (B5 has no such row either). The swings are 0.1 rad or less here; the limit is
  0.3 rad.
- A refused attempt counts for the rule "no second back-off within 1 m". After a refusal the robot reports "blocked"
  and does not try again on that spot.
- "Blocked" follows any back-off that ended before the robot moved a centimeter, also one whose block lifted at once.
- No run exercises a second back-off, a back-off refused for a walking worker's path, or a stalled one. Tests cover
  the last two.
- The back-off exists in the plant's framework only, as the worker policy does.

### Verification

- Suites: medium 350, campaign 405 (18 skipped). `mobile_manipulator_mpc` was changed by one field
  (`CycleOutput::stream_arm_plan`) before the review: 592 (6 skipped) then, not run again after it.
- The given condition's reference logs: EQUAL, 9 of 9 (3 logs, 3 repetitions), before the review and after its fixes.
- Runs kept: `bo_perc`, `bo_given`, `bo_ctl_perc`, and the smoke `smoke_rv` (the six seeds on the fixed code).
  Deleted on the user's word (2026-12-09): the smokes before the review's fixes (`smoke_bo5`, `smoke_sw2`) and the
  two reference checks (`refcheck_bo`, `refcheck_rv`).
