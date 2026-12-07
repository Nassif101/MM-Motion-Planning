# Phase 5C: workers in the robot's way (design)

Date: 2026-12-07. Branch `phase5c` (off main ee65ed95, perception merged). Status: brainstormed 2026-12-07; a builder
check's two open questions answered by the user the same day (G7, G8); awaiting the user's approval.

## Intent

Roadmap step 5. The thesis asks (RQ3) "How can onboard lidar perception feed whole-body collision avoidance, including
moving workers, within the same hierarchy?", and contribution 3 (introduction draft, branch `thesis-introduction`)
reads "onboard lidar perception and predicted worker motion within the hierarchy, including a preference for payload
configurations that keep the object away from the predicted path of a worker". Perception built the first half. Its
results end with three failures that happen in both conditions (ground-truth workers and workers through the lidar),
because a stopped worker stays a track and the planners get the same input:

1. **A worker stops in the lane for good** (`v2_worker_stops_in_lane_nav`): 5 timeouts given, 6 perceived, of 20. The
   robot waits about 0.85 m short of the worker (x about -13.1) until the timeout. The runs that reach do so late
   (median 51.6 s against 37 s for the crossing worker).
2. **A worker who gives way, in the cut-in** (`v2_worker_cuts_in_nav` with yielding workers): the robot ends up within
   the worker's 0.1 m stand-off, inside the worker's path. The worker waits for the robot, the robot for the worker:
   the worker is held 47-56 s and the run deadlocks. (The stress set runs with `--movers-no-yield` for this reason.)
3. **A worker walks into the robot** (the `probe_stress` geometry: the worker sets off 1.0-1.2 m away, 1.0-1.2 m beside
   the lane, and does not give way): contact even with ground truth; B5 is carried along with the worker and in one
   run pinned against the worker's end point for good.

The roadmap's 5C list maps onto them: stop and reverse prediction (the 1.1 mm touch of Phase 4B-B campaign 2, the
0.025 m stopping worker of 5A); the late-crossing deadlock (the late crossing now reaches 20/20 in both conditions; its
mechanism, the robot standing inside a waiting worker's path, is failure 2); the approach/hold policy moved here from
Phase 6 (5B already slows before tight passages; what is missing is the hold: how long to wait, then go around or
report "blocked", which is failure 1); worker-aware panel positioning (user decision 2026-11-03). Conditional
triggers enter only as far as these need them.

After this phase the robot handles a worker in its way by the rules below, in both conditions, and contribution 3 is
built as written.

## What happens today (main ee65ed95)

- **Prediction.** `World` predicts every mover or track at constant velocity, at most `kMoverPredictS` = 2 s ahead,
  held from there (`World::movers_at`). B5's collision rows and F2's (`CollisionModel::rows_at`, time-indexed) both use
  it. F2's speed schedule (`MediumProblem::schedule_speed`) places a mover where it is when the robot reaches each
  route sample at the nominal speed (perception Task 8, D1). Nothing reserves a worker's path: the robot may drive into
  it as long as the worker will not be there at the same moment.
- **Margins.** A worker is a 0.5 m box (perceived: the track's box, covering every return) with the same margins as a
  wall: base 0.12 m, arm and panel 0.05 m.
- **The route layer** (spec 2, Smac lattice port, ADR 0019) plans on the known map plus perceived static boxes. A
  command the stop check refuses for 1 s re-plans the route only when the obstacle is a static box reaching into the
  route band (`StopCheckRecord::replan`, `blocks_the_route_band`); movers and tracks are excluded.
- **The base drives forward only** (B5's control box; F2's `speed_bounds` [0, v_max]). It turns on the spot; the route
  search allows a turn on the spot at a route's start and end (`turns_in_place`).
- **The plant's workers** (`MoverMotion`) walk start to end when the robot comes within the trigger distance and hold
  while the robot is within `kMoverStandOffM` = 0.1 m of their next box (unless `--movers-no-yield`). They cannot pause
  and walk on.
- **Goals** end Reached, Failed, TimedOut, Superseded or Canceled (`GoalState`); there is no "blocked" report.

## Goals (user decisions 2026-12-07 unless marked)

**G1. A worker standing in the robot's way: pass, wait, another route, or "blocked".** When a worker has stood still
for 2 s (my call) and blocks the robot's route ahead:
1. **Pass beside them** if a route exists that keeps 0.4 m from the worker (user) at the robot's footprint.
2. **Otherwise wait**; they may step aside or leave.
3. **Still blocked after 10 s of waiting** (my call): take another route, if one exists and the robot can turn there.
4. **Otherwise keep holding and report "blocked"** (my call: after the same 10 s when no other route exists). The goal
   stays alive.

The 0.4 m rule decides where passing is possible; there is no special rule for hallways (user). Expected: the 5 m
spine has room to pass in both poses; in the 2.0 m hallway H and corridor C1 a worker in the middle blocks the way,
one at a wall can be passed in vertical carry only (0.77 m wide); the 2.6 m services corridor is passable only with
the worker at a wall. Turning on the spot sweeps about 2.1 m (carry) or 1.85 m (vertical carry) with the base margin,
so in a 2.0 m hallway only vertical carry can turn around.

**G2. Resume.** When the worker moves off or leaves, their block lifts and the robot re-plans from where it stands; if
the short way is open again it takes it (user).

**G3. People first at crossings** (user). A walking worker's upcoming path is off-limits to the robot, with the 0.4 m
clearance: the robot stops short of it and waits until they have crossed. It never stands in a worker's path, so a
worker who gives way is never held. If it is too late to stop short, the robot stops as soon as it can, as B5 does
today (my call; driving on to clear the path does not help, a worker at 1 m/s arrives before a 1.24 m robot is across).

**G4. Stop and turn-back prediction.** The robot plans clear of three outcomes for each walking worker: walks on,
stops where they are, turns back. A worker who stops in the robot's way becomes G1's case.

**G5. Worker-aware panel positioning** (scope B, user 2026-12-07: the last step, optional). Once the planner knows
where workers are heading, it prefers the arm pose that keeps the panel farther from them than the 0.4 m minimum (the
panel swung to the far side when passing a standing worker; vertical carry to pass someone at a hallway wall). It is a
preference, never a reason to fail: if it costs success or much time, it gives way.

**G6. Two indoor cells** (user). A worker stands in hallway H while the robot heads from the spine into room R4:
- **leaves**: the worker leaves after a while: tests waiting and resuming (G1 step 2, G2);
- **stays**: the worker stays: the robot takes the long way through door B (vertical carry; door B is 1.05 m) or
  reports "blocked" (G1 steps 3-4).

**G7. Both conditions**, given and perceived, on every worker cell. **A person standing still is a worker in both**
(user, 2026-12-07, after the builder check): in the given condition every scenario mover, also one still waiting at
its start; in the perceived condition every track and every worker-sized detection the tracker found standing still
(`Tracker`'s `Static::stood`, today handed to the voxel layer only). Without this, a worker first seen standing would
be an ordinary box through the lidar: no 0.4 m, no waiting, and the two conditions would not be comparable.

**G8. The too-late case** (user, 2026-12-07, after the builder check). The cut-in is tight by construction: when its
worker sets off (the robot's base within 1.3 m of the walk's midpoint), the robot's front is about 0.1 m from the
worker's path. People first cannot stop short of a path the robot is already at, and the robot cannot back up, so the
fix is caution before the worker walks: a standing worker beside the route gets the 0.4 m and a slow pass (D3). With
the route shifted for 0.4 m the front is about 0.25 m from the path when the worker sets off (estimate; the runs
decide). When the robot still ends close to a worker who has stopped for it (expected through the lidar's blind
window), it reports "blocked" and does not creep past: the cut-in with a yielding worker is gated in the given
condition only and reported in the perceived one, as perception's stress cell was.

## Non-goals

- **Backing up** (user 2026-12-07): the base stays forward-only. Contacts where a worker walks into a robot that has
  already stopped are counted separately and reported as a limitation; backing up is future work.
- **Changing B5 or the stop check.** Both keep their margins from where the worker actually is, as the safety net. The
  B5-alone baseline gets none of 5C (that is RQ2's comparison).
- **The blind window** (a new worker is no obstacle for about 1 s through the lidar): perception's measured limit;
  the perceived stress contacts stay reported as now.
- **Robot first at crossings** (user chose people first).
- **Conditional triggers as a general mechanism**; social navigation beyond the 0.4 m clearance.
- **The viewer's active-margins overlay and F2's losing candidates' paths** (user 2026-12-07: not important).
- **Payload occlusion**: stays the documented limitation (perception Task 10: no floor object hidden whole; the gap
  brace hidden whole in 6 of 400 runs, none touched).
- **Unity parity** for the new worker motion (pause, then walk on): the plant is the test bed and need not match Unity one to
  one (user, MuJoCo plant checkpoint 3, 2026-11-06); the difference is documented.

## Anti-goals (a failure even if the rest works)

1. Contact while the robot moves toward a worker, in any gated cell, in either condition.
2. Any change in a cell without workers: those runs must stay run-for-run equal (the logs frame-equal) to main
   (the one named exception: G7's worker-sized unknown obstacles in the perceived condition).
3. The robot standing inside a walking worker's path and waiting there.
4. A worker's block that never lifts after the worker has gone (a stale block in the route map or F2): the robot must
   not stay stuck behind empty floor.
5. The crossing cells worse than today (success, or time beyond the people-first wait).

## Constraints

- Runtime code in C++ inside the ROS-free framework (`mobile_manipulator_medium`, `mobile_manipulator_routing`,
  `mobile_manipulator_campaign`, `mobile_manipulator_plant`, and the tracker's export in
  `mobile_manipulator_perception`); tools stay Python.
- B5's code and configuration unchanged. Everything new sits behind one switch (my call: `workers.policy`, off = today,
  logs byte-identical), turned on by default only after the closing ensembles.
- F2 runs at 2.5 Hz on the Mac (rate profile); reaction to a new worker can lag by up to 0.4 s plus a solve. If that
  costs contact in the ground-truth cut-in, the fallback is the existing 5 Hz profile, not a B5 change.
- Judged on 20-seed ensembles, never single runs; rerun only the cells a change can affect; one timed run at a time
  with `caffeinate -i` (fanless host). Comparisons by Fisher's exact test (one-sided), as in perception.
- Records as the project keeps them: a problem/cause/resolution table per task, the roadmap's decision log and
  comparability rows, an ADR for the worker policy (next number 0023).

## Approaches

1. **Workers in the medium and route layers (picked, user 2026-12-07).** F2 plans against each worker's reserved path
   and the stop and turn-back outcomes, with 0.4 m; its speed plan stops short. The route layer takes a still worker as
   a temporary obstacle and re-plans around it. A small worker policy in the session owns the timers, "blocked" and
   resuming. Panel positioning lives in F2's seeds and cost. B5 and the stop check are unchanged. Keeps the frozen
   baseline, leaves cells without workers untouched, matches the roadmap (worker prediction in the medium layer's
   triggers), and is the only option that carries panel positioning. Cost: F2's re-plan rate bounds the reaction.
2. **In B5 (50 Hz).** Reserved paths and outcomes in B5's collision rows. Fastest reaction, but it changes the frozen
   B5 (every baseline moves), adds rows to a 20 ms cycle already tight (the stop check's slowest calls 38-67 ms), and B5
   sees too little to choose between stopping short and going around (it is the layer that got pinned). Rejected.
3. **A rule-based "traffic light" above both planners.** Simple, but stop-and-go is not planning (the thesis argues
   for planning), it is jerky, it cannot position the panel, and passing beside still needs F2. Rejected.

## Design

### D1. The worker policy (session)

Per worker (G7: a scenario mover in the given condition; a track or a standing worker-sized detection in the
perceived one), from the same `World` input plus, in the perceived condition, the tracker's standing detections:
- **still**: speed below a threshold for 2 s (hysteresis so a track's jitter does not flicker the state; values to
  the builder);
- **in the way**: its box grown by 0.4 m reaches the robot's route ahead (within the reach the builder fixes, at
  least F2's planning reach);
- **walking**: otherwise, with its velocity.

A still worker in the way starts G1's ladder: a route re-plan with the worker as a temporary obstacle (D2). A route
that passes beside is adopted at once. A route that goes another way is adopted only after 10 s of waiting (my call
for the line between the two: a route longer than the blocked route's remainder by more than 25 % or 5 m is
"another way"; the builder may refine it with the measurements). No route: hold, and after 10 s emit "blocked".
A worker who walks again (or a track that ends) lifts its block at once and triggers a re-plan (G2).

"Blocked" is a goal event, not a terminal state (my call): the goal stays alive until its deadline, so a worker who
leaves later still lets the robot finish. It is logged, counted in the summary, and passed on the demo server's
stream like the other goal events; no viewer UI work. Today a route search that finds nothing fails the goal
(`fail_search`); with a worker's block in the map it must leave the goal alive instead.

**Perception's part** (G7). The tracker hands its standing worker-sized detections (position, size) to the policy each
scan. They stay static evidence in the voxel layer and boxes in `World`, so B5 and the stop check see them as now; the
policy adds the 0.4 m, the ladder and "blocked". When such a worker walks off it becomes a track (perception's
walk-off release), and its block lifts. Anything worker-sized that is not a person also gets this treatment: slower,
not less safe (user, 2026-12-07).

### D2. The route layer

The temporary obstacle is the worker's box grown by 0.4 m, written into the route map's obstacles (like a perceived
box) for as long as the block holds, and removed when it lifts. The given condition has no runtime layer in the route
map today (only the perceived condition's `apply_route_layer`); it needs one for these blocks. The re-plan reuses the existing re-plan path (today
reserved for static boxes after a refused second, Amendment 1); it is triggered by the policy, not by the stop check.
The search's footprint and lattice are today's; whether it finds a turn on the spot in a 2.0 m hallway decides
whether the "stays" cell ends on the long way or "blocked" (both are accepted outcomes, recorded).

### D3. F2: reserved paths and the three outcomes

For each walking worker, F2's world for its next plan gains:
- **walks on**: the strip the worker sweeps from now over a reservation time (my call: 3 s, at least F2's reach at the
  approach speed; the builder may tune it on the crossing cells), widened by 0.4 m;
- **stops**: the worker's present box grown by 0.4 m, held over the horizon;
- **turns back**: the strip behind the worker over a short time (my call: 1 s), widened by 0.4 m, so the robot can still
  pass behind a worker who has crossed.

The robot's base, arm and panel keep out of all of them in F2's collision rows and in the speed schedule (so the
seeds slow before the strip, as they slow before a tight passage). A still worker gets the 0.4 m around its box, and
the speed schedule slows the robot while it passes a standing worker within reach of the route (G8: a worker beside
the lane may step in; the slow speed and its reach are the builder's, tuned on the cut-in).
B5 keeps its margins from the worker's true box; it follows F2's references and stays the safety net.

When the robot already stands inside a reservation (a worker appears late), F2 must not become infeasible because of
it: it plans to stop as soon as it can (G3). How (dropping the rows the start state violates, a stop seed, or a
softened row) is the builder's, with a test that F2 then returns a stopping plan.

### D4. Worker-aware panel positioning (last step, optional)

A cost term in F2 that rewards the panel's (and arm's) distance to the workers' predicted positions out to a range
(my call: 1.0 m), and a seed preference for the side poses on the far side from a worker beside the route (as 5B's
`inside_side_seed` prefers the inside of a turn). Behind its own switch. It is built and measured with and without it
on the worker cells before the whole-branch review (my call); it ships on only if those cells keep their success and
median time; measured by the panel's smallest and median distance to workers. If the earlier steps run long, cutting
it is the user's call; the introduction's wording of contribution 3 then changes with the pending thesis edits.

### D5. The plant and the cells

- **A worker who pauses and walks on**: an optional mover field (my call: a dwell at the end point, then the walk back
  or on to a second end point). Off when absent, so every existing cell is unchanged. The navigation package's scenario
  check (`scenario_spec.cpp`) accepts only today's mover fields and must accept the new one.
- **The two indoor cells** (G6): the robot from the spine through door A and C1 into room R4 (as the existing R4
  cell); the worker walks into hallway H from the east and stands in the middle between C1 and R4's door (x 7.825), so
  the way is blocked in both poses. **leaves**: the worker walks on after a dwell timed so the robot has waited about
  5 s (inside the 10 s, so the cell tests waiting and resuming, not the detour). **stays**: no dwell end. The long way
  is out through door A, east along the spine, in at door B, up the east bay and west along H to R4's door, which the
  worker does not block. Timeouts long enough for the long way (the builder measures the unobstructed long route).
- **The cut-in with yielding workers** (failure 2) joins the measured sets beside the existing non-yielding stress
  cell; **the walk-in** (failure 3, `probe_stress` geometry, non-yielding) becomes a reported cell.

### D6. Measurements and what counts as done

Given and perceived, 20 seeds, realistic plant, 5B's defaults, with the stop check; against the kept perception sets
(`g_workers_stop2`, `g_stress2`, `p_final`) and, for the new cells, the same cells with the policy off:

| Cell | Done when |
|---|---|
| Stopped worker on the spine | No timeout behind the worker (today 5 given, 6 perceived); the robot passes at least 0.4 m from them |
| Cut-in, worker gives way | Given: no deadlock: the robot stops short, the worker walks on, the run reaches. Perceived: reported (G8: the too-late case ends "blocked") |
| Cut-in, worker does not give way | Given: still 0 contact runs. Perceived: the blind window's contacts reported, as now |
| Walk-in (failure 3's geometry) | No contact while the robot moves; contacts into a stopped robot counted and reported |
| Indoor, worker leaves | The robot waits, resumes on the short way and reaches R4 |
| Indoor, worker stays | The long way through door B, or "blocked" within the 10 s; no contact |
| Crossing, late crossing | No worse than today (success; time beyond the people-first wait reported) |
| Cells without workers | Run-for-run equal to main (controls, not a full rerun); in the perceived condition, a cell whose unknown obstacle is worker-sized may change (G7), and each such cell is named and reported |

New summary fields: contact while the robot moves or stands (robot speed threshold to the builder), each worker's
held time, the robot's time stopped for workers, passes beside, re-routes, "blocked" events, the smallest and median
robot and panel distance to each worker.

## Process

Brainstorm (done), this design, then a compact staged plan (superpowers:writing-plans). TDD on `phase5c`, one commit
per fix, implemented inline, one Opus review per task. The whole-branch review goes before the closing ensembles. Push
and merge on the user's word.

## Left to the builder

The still-speed threshold and hysteresis; the "in the way" reach; the robot speed below which a contact counts as
"into a stopped robot"; the slow pass's speed and reach (G8); the reservation geometry within D3's rules; the
infeasible-start handling of D3; the cost weight and range of D4; the dwell field's exact form; the indoor cells'
coordinates and timeouts; the task order; the test design.

## Risks

- F2's 0.4 s re-plan period lets a fast late cut-in get closer than planned (fallback: 5 Hz).
- The reservation may make the crossing cells slower than today (anti-goal 5 bounds it; tune the reservation time).
- The route lattice may find no turn on the spot in the 2.0 m hallway: the "stays" cell then ends "blocked".
- A track's jitter or a coasting track can hold a block after the worker left (anti-goal 4; the walk-off release from
  perception and D1's hysteresis cover it).
