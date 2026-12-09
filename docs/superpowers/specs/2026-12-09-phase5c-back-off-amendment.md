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

After the wait, a robot that stands inside a standing worker's clearance backs straight off until it has the room to
turn where it stands, then goes on by the normal ladder. A narrow exception to "no backing up": the route planner stays
forward-only, and nothing else reverses.

- **B1. When.** The policy is on, routes are generated, and the moment has come at which "blocked" would be reported
  (the wait's end, 10 s). The robot does not have the room to turn on the spot beside a worker's block of the route
  map: the circle its routing footprint sweeps in a turn (0.60 m, its farthest corner) is within two map cells
  (0.10 m) of the block. The robot has not backed off since it last moved on by 1 m (it does not back down a lane
  step by step). Then the back-off is made in
  place of the report.
- **B2. The motion.** Straight back at `workers.backoff_speed_mps` (0.15 m/s), no turning, the arm held as in any
  hold. It ends when the robot has that room to turn beside every worker block, or after `workers.backoff_m`, or
  when a check refuses the next command. `backoff_m: 0` switches it off (Phase 5C as merged).
- **B3. Checks, every cycle, before the command is sent.** The command is looked at as held for 0.5 s.
  - *No nearer to a worker than the robot stood.* The worker as the robot knows them is the box their reserved box
    was grown from (their own box, or a walking worker's strip) together with everything that stands in the
    reserved box (with the lidar: their cells). Within the reserved box's reach, the robot's distance to that, the
    least over all its parts, the arm and the panel included, must not fall below what it was when the back-off
    began. (Built first as "must not shrink at any time"; with the swing the rule is the standing distance: the
    swing gains room, and the backing may use part of it.)
  - *No nearer to anything else* that is then closer than 0.10 m.
  - The stop check, when it is on, is asked as for every command.

  A refusal is a hold. (First built as "no deeper into any reserved box". That measure is the box's shortest way
  out: it called a sideways drift of 4 mm "deeper" while the robot backed away from the worker, and "less deep"
  while the panel neared the worker's cells. Found on the six standstills, replaced by the distance.)
- **B4. Afterwards.** The route is searched again at once. A route found is taken (the wait is over). With no route,
  or a back-off that was refused before it moved, "blocked" is reported as before.
- **B5. Records.** The summary's `worker_policy` gains `backoffs` and `backoff_m`; an event `worker_backoff` with the
  distance, why it ended (`clear`, `limit`, `refused`) and, when refused, by which check against what (`by`).

## The bound

The ruling named 0.3 m, the distance that restored 0.4 m in the six runs by the base outline. That is not enough for
the route search. Clear of the block by the outline (0.43 m driven, seed 13), the forward-only search still found no
path: its first motion is a turn, and the footprint's corners sweep a circle of 0.60 m, 0.14 m more than the front
face. The back-off therefore ends when the robot has the room to turn (B1, B2), which took 0.53 and 0.56 m in the two
runs that made it. `backoff_m` is **0.6 m as a cap**, twice the ruling's figure. The cap and the criterion are the
user's to confirm.

## What the six standstills show (smokes, 2026-12-09)

The six seeds of the closing runs that stood (4, 5, 13, 14, 15, 20), rerun with the back-off as built:

| Seeds | What happens |
|---|---|
| 13, 20 | Back-off of 0.53 and 0.56 m, a route round the worker, the goal reached. No contact; the robot is never nearer to the worker than where it stood (0.10 m). |
| 4, 5, 15 | Refused before the robot moves; "blocked" as in Phase 5C. |
| 14 | Refused after 0.04 m; "blocked". |

All four refusals are the same check against the same thing: the panel and a lidar cell of the worker. By the time
the worker stopped, the arm had the panel swung to the far side (the shoulder 0.4 to 0.5 rad from its carry
position), and the panel stands askew beside them. Against the worker's real box, backing straight is away the whole time (0.10 m to 0.32 m over
0.6 m, measured with the collision model on seeds 5, 14, 15). But the lidar marks a 0.1 m cell just outside that
box at the panel's height, and the askew panel passes this cell at 0.06 to 0.08 m before it clears it (the same
three seeds). The robot
cannot know the cell is empty, so the refusal stands.

The table under "What was considered" was measured with the base outline only. With the arm and the panel counted,
"never nearer" holds for the straight back-off in two of the six runs as the robot perceives them.

A probe on seeds 5, 14 and 15: with the shoulder swung a further 0.10 to 0.20 rad away first, no part of the robot
is nearer at any time than where it stood, and the 0.6 m back-off after it stays 0.15 m or more from both the worker
and the cell. Put to the user as three choices (the straight back-off as built, the swing before it, no back-off).

## The swing (the user's ruling 2026-12-09: "Try the swing then")

- **B6. When.** A back-off is running (B1), the back-off's command is refused by the worker check or the 0.10 m
  check (not by the stop check), and the base and the arm are at rest. Then the arm's first joint (the shoulder pan,
  which turns the whole arm and the panel about the vertical) turns away, and the back-off goes on when its command
  is allowed. The base stands while the arm swings; the arm stands while the base backs. If the back-off is refused
  again further back, the arm may swing again within the same limit.
- **B7. The motion.** At `workers.backoff_swing_radps` (0.2 rad/s), ramped at the joint's acceleration limit, to the
  side on which the robot's distance to what refused the back-off grows (looked at 0.5 s, 0.1 rad, ahead; no side
  grows it: no swing). At most `workers.backoff_swing_rad` (0.3 rad) per back-off; `0` switches the swing off (the
  straight back-off alone). The arm follows a streamed joint trajectory and nothing else (the realistic plant, as
  the real controller): each swing cycle is a hold marked to stream a short arm plan (`CycleOutput::stream_arm_plan`),
  half the look long, the stream's braking tail being the other half; the cycle after the swing is a plain hold,
  the arm's checked braking stop. (The first build sent joint velocities: the arm never moved.)
- **B8. Checks, every cycle, on the swing's command held for 0.5 s.** The back-off's own (B3): the robot's distance to
  a worker as it knows them must not shrink, no nearer to anything else then closer than 0.10 m, the stop check
  asked. And: the joint stays within its limits, and the panel comes no nearer to the base when it is then closer
  than 0.10 m to it. Turning the first joint does not change the panel's distance to the arm's own links.
- **B9. What ends it.** The back-off's command is allowed (the arm is stopped, then the base backs); or a check
  refuses the swing, or its limit is reached, with the back-off still refused: the arm is stopped and the back-off
  ends "refused" as before ("blocked" if the robot has not moved). The arm stays where the swing left it; when a
  route is taken, B5 moves it as on any route.
- **B10. Records.** The event `worker_backoff` gains `swung` (rad); the summary's `worker_policy` gains
  `backoff_swing_rad`.

Limit, recorded: the swing checks the panel against the base and everything against the world; the arm's other
links against the base are not checked (B5 has no such row either). 0.3 rad of the first joint from a posture B5
held is taken as safe for them.

### The six standstills with the swing (smoke, 2026-12-09)

| Seed | Swing | Back-off | Outcome |
|---|---|---|---|
| 13 | none | 0.53 m | reached |
| 20 | none | 0.56 m | reached |
| 14 | 0.024 rad | 0.54 m | reached |
| 4 | 0.030 rad | 0.53 m | reached |
| 15 | 0.048 rad | 0.51 m | reached |
| 5 | 0.080 rad | 0.53 m | reached |

Six of six reach the goal, each with one back-off and no "blocked". No contact. In every run the smallest true
distance to the worker over the whole run equals the standing run's (0.098 to 0.100 m): neither the swing, the
back-off nor the pass round the worker brought the robot nearer than it stood. The smallest self-distance is 0.151 m
or more (standing runs: 0.152 to 0.153 m). The swings are 1.4 to 4.6 degrees of the first joint.

## Done when

- The perceived yielding cut-in (20 seeds): fewer than 6 standstills, no contact while the robot moves, no contact
  from the back-off.
- Guards at 20 seeds, no worse than Phase 5C's closing runs: the given cut-in, the stress cut-in and the walk-in in
  both conditions.
- Frame for frame equal to the closing runs at 3 seeds: the crossings, the stopped worker, the three hallway cells in
  both conditions, and the perceived controls. A cell that is not equal gets its 20 seeds.
- With `backoff_m: 0`: equal to the closing runs. The given condition's reference logs EQUAL.
- The six standstill seeds as a smoke before the review: how many the swing resolves, no contact, never nearer.

One review before the runs. Merge and push on the user's word.
