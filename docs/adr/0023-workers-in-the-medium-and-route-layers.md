# ADR 0023: Workers in the medium and route layers: people first, no backing up, standing people as workers

Date: 2026-12-09. Status: accepted (design approved by the user 2026-12-07; Task 6, the panel-distance term, cut by
the user 2026-12-08). Amended 2026-12-09: one exception to "no backing up" (the last section). Design: [Phase 5C design](../superpowers/specs/2026-12-07-phase5c-workers-design.md); plan:
[Phase 5C plan](../superpowers/plans/2026-12-07-phase5c-workers.md); record:
[results.md](../experiments/phase5c/results.md). Builds on [ADR 0022](0022-perceived-space-as-merged-voxel-boxes.md)
(workers as tracks, the stop check), [ADR 0021](0021-medium-b5-hand-over.md) (the F2/B5 hand-over) and
[ADR 0019](0019-route-search-ports-smac-lattice.md) (the route planner).

## Context

After the perception phase three behaviours around workers failed in both conditions (given and perceived):

1. A worker who stopped in the robot's lane: the robot waited behind them to the deadline (5 of 20 given, 6 of 20
   perceived), or squeezed past at B5's 0.05 m margin.
2. A worker who cut in and gave way: robot and worker could each wait for the other.
3. A worker walking into the robot's path from beside the lane: a contact in every run.

In all three the planners treated a worker as a moving box with a constant velocity. The route planner did not know
workers at all, F2 planned up to B5's margins, and B5 reads the end of a medium plan as "continue on the route", so
a plan that stopped for a worker did not stop the robot.

## Options considered

- **Where the worker behaviour lives:** in B5's rows (rejected: B5 is frozen, and its 2 s horizon cannot wait or
  take another way); in F2 and the route layer, B5 and the stop check unchanged (chosen).
- **Who has priority at a crossing:** the robot drives on when it would be first (rejected: a worker at 1 m/s
  reaches a 1.24 m robot before it is across); people first (chosen, the user's ruling).
- **A stopped worker in the way:** push past at the planners' margins (the behaviour before); back up and go round
  (rejected: the route planner is forward-only, and a carried panel backing up in a hallway is its own hazard); wait,
  then another forward route, then report "blocked" (chosen).
- **How a stop for a worker is enforced:** a slow-down term in B5 (rejected, as above); a hold in the closed loop's
  stepper, decided before the command reaches the plant (chosen).
- **Who counts as a worker with perception:** tracks only (a worker who stands from the first scan is an obstacle
  with a 0.05 m margin); every worker-sized shape that stood still (chosen, with its named cost: a worker-sized part
  of an unknown obstacle is treated as a person).
- **A panel-distance preference** (keep the carried panel away from workers where there is room): designed, then cut
  by the user at checkpoint 2. No measured line needed it.

## Decision

- **One switch.** `workers.policy` in the medium profiles, true since the closing runs; `plant_campaign
  --no-worker-policy` gives the behaviour before this phase. With the policy off, or in a cell without workers in the
  given condition, runs are frame-equal to before.
- **The clearance is 0.4 m, in the planners only.** F2 and the route planner keep 0.4 m from a worker. B5's margins
  and the stop check are unchanged: they remain the safety layer, the clearance is behaviour.
- **People first at crossings.** F2 keeps clear of three outcomes for each walking worker: it walks on (a strip 3 s
  ahead), it stops (its box), it turns back (a strip 1 s behind). The robot stops short of the strip and waits. It
  never waits inside a walking worker's path.
- **Stops for workers are holds in the stepper,** because B5 would drive on at the end of a plan: while the robot is
  in a walking worker's strip; at the end of a followed plan that ends at a reserved box; and deep inside a standing
  worker's box, where only a motion that leaves is let through.
- **A standing worker in the way** (still for 2 s, in the band of the route ahead) becomes a block in the route map:
  its box with the clearance. The ladder: a route not much longer than what was left (25 % or 5 m) is taken at once;
  a longer way only after 10 s of waiting; with no route the goal reports "blocked" and keeps its state and deadline.
  A report, not a failure. When the worker leaves, the block lifts and the route is planned again.
- **No backing up.** The robot never reverses away from a worker. A worker who stops inside the robot's clearance
  leaves it standing, reported "blocked", until the worker moves. (Amended the same day for exactly this case: the
  last section.)
- **Standing people are workers with perception too.** The tracker exports a worker-sized detection that stood for
  its confirmation time as a standing worker, and keeps the status while the worker shifts, steps aside or is seen
  partly.
- **On a long way round, what perception sees behind the robot is no reason to turn back.** The re-plan when a
  worker leaves during a long way is acted on with ground truth only.

## Consequences

Closing runs, 20 seeds per cell, given and perceived ([results.md](../experiments/phase5c/results.md) "Task 8"):

- The stopped worker in the lane: reached 20 of 20 in both conditions (before 15 and 14), passed at 0.70 m or more.
- The yielding cut-in, given: 20 of 20, no deadlock (before 0 of 20). The walk-in: no contact (before: every run).
- No contact in the given condition in any run. With perception the stress cut-in's contact runs fall from 20 to 6
  of 20 (the lidar's blind window).
- A worker who stays in the hallway: "blocked" where they close R4's door too (40 of 40 runs), the long way where
  they do not (40 of 40 runs take it, 19 of 20 arrive in each condition; without the policy 0 and 7 of 20).
- **Costs.** A crossing takes 2.9 to 4.4 s longer. With perception 6 of 20 runs of the yielding cut-in end standing
  in front of the worker, reported "blocked" (before: 20 of 20 reached, creeping past at 0.03 m): the price of "no
  backing up" when the worker is seen too late. A worker-sized part of an unknown obstacle is treated as a person
  (4 of 18 control runs differ from before; all reach).
- Cells without workers in the given condition, and every run with the policy off, are frame-equal to before.
- The ROS 2 medium node and Unity do not have the policy; the plant's framework does.

## Revisit when

- A worker-sized static obstacle that is treated as a person costs a cell (the pallet and the gate are the known
  cases: reached, no route block made).
- The tracker is changed so that a standing worker's track holds its place while half hidden: then the re-plan on
  the long way can be acted on with perception as well.
- ~~A backing-up or turning-away manoeuvre is wanted for a worker inside the clearance (the user's ruling on the
  whole-branch review's C3).~~ Ruled and built: the amendment below.
- The panel-distance preference is wanted after all (design G5, D4).

## Amendment (2026-12-09): the back-off from a worker inside the clearance

Design: [the back-off amendment](../superpowers/specs/2026-12-09-phase5c-back-off-amendment.md); record:
[results.md](../experiments/phase5c/results.md), "Amendment".

**Context.** With perception, 6 of 20 runs of the yielding cut-in ended with the robot standing 0.10 m from a worker
until the deadline. The worker stops inside the 0.4 m clearance before the lidar has them. The route search cannot
start from inside the worker's block, and "no backing up" left the robot no way to regain the distance.

**Options considered.**

- Stand and report "blocked" (the decision above): 6 of 20 standstills.
- Turn away on the spot: rejected. A turn swings a corner of the footprint past the worker, nearer than the robot
  stands (measured on the six runs).
- A straight back-off alone: built first. It resolves 2 of the 6. In the other 4 the panel, held askew, would pass a
  lidar cell of the worker at 0.06 to 0.08 m, and the back-off's own check refuses it.
- A straight back-off with a swing of the arm's first joint before it (chosen, the user's rulings of 2026-12-09).
- A route planner that can reverse: rejected as before. A carried panel backing along a route is its own hazard.

**Decision.** One narrow exception. After the 10 s wait, a robot without the room to turn on the spot beside a
standing worker's block backs straight off at 0.15 m/s until it has that room, at most 0.6 m. If the panel is in the
way of the back-off, the arm's first joint turns it away first, at most 0.3 rad; base and arm never move together.
Every command is checked before it is sent: not in a walking worker's path, never nearer to a worker than the robot
stood when the back-off began, no nearer to anything then closer than 0.10 m, and the stop check. A refusal brakes the
robot and the "blocked" report follows as before. Then the normal ladder goes on. The route planner stays
forward-only, B5 is unchanged, and nothing else reverses. `workers.backoff_m: 0` switches the back-off off and
`workers.backoff_swing_rad: 0` the swing.

**Consequences.**

- The perceived yielding cut-in reaches in 20 of 20 runs (14 of 20 before), with no contact and with the robot never
  nearer to the worker than it stood. All other runs of the amendment's set (174) are equal to the closing runs frame
  for frame.
- The robot now moves, slowly and straight back, beside a person who stands within 0.4 m of it, and it may turn the
  panel by a few degrees there. Both motions are checked against the worker as the robot knows them, not against the
  worker as they are.
- The cap is 0.6 m, not the 0.3 m first ruled: the forward-only search needs the room to turn.
- The swing does not check the arm's other links against the base.
- The back-off exists in the plant's framework only.

**Revisit when** the back-off is to run on the real robot (what is behind the robot is known only as far as the
lidar's map goes), or a case needs more than one back-off on the same spot.
