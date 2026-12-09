# Phase 5C amendment: backing off from a worker inside the robot's clearance

Date: 2026-12-09. Amends the [Phase 5C design](2026-12-07-phase5c-workers-design.md) (G8, "no backing up") and
[ADR 0023](../../adr/0023-workers-in-the-medium-and-route-layers.md). Ruling: the user, 2026-12-09. Branch
`phase5c-turn-away` off main `6c4c2f01`.

## The case

Phase 5C's one loss: with perception, 6 of 20 runs of the yielding cut-in end standing. The worker stops 0.10 m off the
robot's front corner before the lidar has them. Their 0.4 m block in the route map then covers the robot's own
footprint, every route search fails at its start, and the robot stands to the deadline and reports "blocked". The
worker waits for the robot; the robot waits for the worker.

## What was considered

Measured on the six runs' final poses, with the base outline the route planner uses:

| Motion | Closest the robot comes to the worker | Clearance after it |
|---|---|---|
| Standing (now) | 0.11 to 0.14 m (the plant measures 0.10 m) | unchanged |
| A turn in place, either way | 0.07 to 0.10 m, nearer than now | never 0.4 m by the turn alone |
| Straight back by 0.3 m | never nearer | 0.41 to 0.44 m |

- **Turn away** (the user's first choice): rejected. A corner swings past the worker nearer than the robot stands
  now, at about B5's 0.05 m margin once the plant's larger geometry is counted, and the turn alone does not leave
  the clearance.
- **A short straight back-off** (chosen): every part of the robot moves away from the worker the whole time.
- **Leave as is:** rejected by the user.

## Decision

After the wait, a robot that stands inside a standing worker's clearance backs straight off until the route search
can start again, then goes on by the normal ladder. A narrow exception to "no backing up": the route planner stays
forward-only, and nothing else reverses.

- **B1. When.** The policy is on, routes are generated, and the moment has come at which "blocked" would be reported
  (the wait's end, 10 s). The robot's routing footprint is inside a worker's block of the route map. The robot has not
  backed off since it last moved on by 1 m (it does not back down a lane step by step). Then the back-off is made in
  place of the report.
- **B2. The motion.** Straight back at `workers.backoff_speed_mps` (0.15 m/s), no turning, the arm held as in any
  hold. It ends when the footprint is clear of every worker block by one map cell, or after `workers.backoff_m`, or
  when a check refuses the next command. `backoff_m: 0` switches it off (Phase 5C as merged).
- **B3. Checks, every cycle, before the command is sent.** The command, held for 0.5 s, must not take the robot
  deeper into any reserved box (a walking worker's strip behind the robot included), and must not bring it nearer to
  any obstacle that is then closer than 0.10 m. The stop check, when it is on, is asked as for every command. A
  refusal is a hold.
- **B4. Afterwards.** The route is searched again at once. A route found is taken (the wait is over). With no route,
  or a back-off that was refused before it moved, "blocked" is reported as before.
- **B5. Records.** The summary's `worker_policy` gains `backoffs` and `backoff_m`; an event `worker_backoff` with the
  distance and why it ended.

## The bound

The ruling named 0.3 m, the distance that restored 0.4 m in the six runs by the base outline. The search needs a
little more: the block is drawn on a 0.05 m grid and the plant's geometry is 2 to 4 cm larger than the outline, so
from 0.10 m the robot needs up to about 0.40 m. `backoff_m` is therefore **0.5 m as a cap**; the motion stops as soon
as the search can start. The distances driven are reported, and the cap is the user's to change.

## Done when

- The perceived yielding cut-in (20 seeds): fewer than 6 standstills, no contact while the robot moves, no contact
  from the back-off.
- Guards at 20 seeds, no worse than Phase 5C's closing runs: the given cut-in, the stress cut-in and the walk-in in
  both conditions.
- Frame for frame equal to the closing runs at 3 seeds: the crossings, the stopped worker, the three hallway cells in
  both conditions, and the perceived controls. A cell that is not equal gets its 20 seeds.
- With `backoff_m: 0`: equal to the closing runs. The given condition's reference logs EQUAL.

One review before the runs. Merge and push on the user's word.
