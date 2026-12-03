# Route search: an aligned approach to narrow passages (design)

Date: 2026-12-03. Branch `review-fixes` (off `perception` at `c1090a8`). Status: draft, for the user's approval.
Item 1 of the plan adopted on 2026-12-03 (roadmap decision log, "External pipeline review").

## Intent

The plant's lattice routes reach R4's 1.05 m door crooked, and B5 then stops at the door mouth. Over the recorded
door routes the heading error to the door's axis is 0.48 rad (median) at 0.6 m before the door plane; B5's base
margin (0.12 m, 4 cm per side left in that door) needs about 0.09 rad there. Of 254 failed stops 230 stand more than
0.3 rad off the axis and within 0.09 m of it sideways. From a start aligned on the axis the door set reaches the goal
in 59 of 60 runs against 54, and the east approach in 20 of 20 against 14.

The router shall bring the base to a narrow passage already aligned with the passage's axis, for a mapped door and
for a gap between perceived obstacles alike (user, 2026-12-03: detection from geometry, not from a door list).

## Goals, non-goals, anti-goals

- Goal: a route through a narrow passage runs straight along the passage's axis from a run-in distance before the
  passage to its far side. Gate (adopted plan): door set at least 58 of 60, the east approach at least 19 of 20, no
  contact run.
- Non-goals: no change to the Smac port's search (ADR 0019: an exact port), to `nav2_global_planning.yaml` or
  `dynamic_footprint.yaml` (the frozen Nav2 baselines read them), to F2 or B5. No reverse motion (item 5 of the plan,
  later, only if door stops remain). No in-place turn inside a route (the session turns in place only at a route's
  start). The 0.90 m core doors stay admitted as today.
- Anti-goals: a route without a narrow passage changes in any way; a request that finds a route today finds none.

## Constraints

- The router's footprint is the base hull padded by 0.03 m per side (0.02 m geometric, 0.01 m costmap); the lattice
  has 16 headings, a 0.5 m turning radius and in-place turns; states sit at the centres of 5 cm cells.
- The session follows the route's x, y polyline. A pose repeated with another yaw becomes a corner, not a turn.
- Search work is budgeted per 20 ms tick (4,096 Smac iterations); the plant holds while a search runs.
- With the switch off every log stays byte-identical (reference logs EQUAL).

## Approaches

1. **Pad the router's footprint towards B5's margin.** Measured offline on the 159 recorded door requests
   (re-planned with the session's settings; at today's padding the routes reproduce exactly): at 0.06 m per side 157
   routes, heading error at 0.6 m 0.42 rad; at 0.09 m 69 routes, 0.29 rad; at 0.12 m none. It loses routes before it
   straightens them. Not chosen.
2. **Plan through an approach pose on the passage's axis (chosen).** The same 159 starts planned to a pose on the
   door's axis, facing through the door: at 0.6 m and 0.8 m before the plane 159 of 159 routes, arriving within
   0.07 rad of the axis with no in-place turn inside the route (the lattice's arc ends at the pose); at 1.1 m 155
   routes, 77 of them turning in place at the pose. Today's straight run-in is 0.26 m (median).
   - 2a. the passage found from the route map's geometry (chosen by the user): covers perceived gaps; the detection
     is new code.
   - 2b. the axis from the site's door list: exact and simple, blind to anything the lidar finds. Not chosen.
3. Edit the route's polyline (a straight segment with blend arcs of its own): rebuilds what the lattice gives. Not
   chosen.

## Design

All of it lives in `mobile_manipulator_routing` (`Search`), behind `SearchConfiguration::approach`, off by default.
The session passes the setting and logs the outcome; it is otherwise unchanged.

- **First pass.** The search as today: start to goal, smoothed, validated, with its refusal re-plans. Without the
  switch, or when no passage is found on it, this route is the result, unchanged.
- **Narrow passages on the first pass's route.** At a route point, the free width is the distance to the nearest
  occupied cell on the left of the direction of travel plus the distance to the nearest on the right (the validation
  grid: unknown cells free). A passage is a run of consecutive route points whose free width is at or below
  `approach.narrow_width_m`. Its gate is the pair of cells with the smallest free width in the run; the gate's centre
  is their midpoint; its axis is the normal of the line between them, in the direction of travel. Its entry is where
  the passage opens on the approaching side (for a door, the wall's face). A wall on one side only is no passage.
- **Approach and exit pose.** Both on the axis, at a cell centre, with the lattice heading nearest to the axis: the
  approach pose `approach.run_in_m` before the entry, the exit pose `approach.run_out_m` past the far side (the base's
  rear has then left the passage). The distances are measured from the passage's faces, not from its middle. A goal
  nearer to the far side than the exit pose takes the exit pose's place. For an axis between two lattice headings the
  poses are up to 0.23 rad off the axis; every site door is on a lattice heading. This limit is stated, not solved.
- **Legs.** The route is planned again as legs through the applied poses in route order (start, approach 1, exit 1,
  ..., goal), each leg one Smac search with its smoothing, swept validation and refusal re-plans, and joined at the
  poses. All legs draw on the same per-tick budget. At most `approach.max_passages` passages per route.
- **A passage's approach is applied** when the leg to its approach pose is found, ends exactly at the pose and has no
  in-place turn at the pose or within 1 m of route before it, and the leg from the approach pose to the exit pose stays
  within 0.09 rad and one cell of the axis. Otherwise the approach pose is tried at the shorter run-ins of
  `approach.run_in_steps_m`; when none is applied the passage contributes no poses, and the leg across it is an
  ordinary search between its neighbours. In-place turns elsewhere (a route's start, a goal's yaw) are as today.
- **Never worse than the first pass.** The joined route replaces the first pass's only when every leg is found and
  validated and its length is at most the first pass's plus `approach.detour_m` per applied passage. A start already
  inside a passage's run-in drops that passage. An exhausted budget, a failed leg or a longer detour: the first pass's
  route is the result, whole. The result's reason names, per passage, whether the approach was applied, with which
  run-in, or why not.
- **Determinism.** The detection and the poses follow from the grid, the footprint and the first pass's route only.

## Slices and gates

1. **The legs, from a given passage.** `approach.given_passages` (an experiment input) holds R4's door: axis x = 7.825
   northwards, entry y = 13.60, far side y = 13.90 (the wall is 0.2 m thick around the plane y = 13.75, the jambs
   0.3 m). With the defaults the approach pose is (7.825, 12.95), the 0.8 m before the plane of the offline check, and
   the exit pose (7.825, 14.40). The legs, the rule above and the fallbacks are built and tested. Offline on the 159
   requests, and on the same starts with three goals off the axis in R4 and the reverse trip (from R4 to the three
   hallway poses): a route for every request, and at least 95 % within 0.09 rad of the axis from the approach pose
   to the exit pose. Then the door set (60 runs,
   on the user's word): the gate above, and the base's sideways error from the axis at the door plane reported
   (F2's 0.25 m clearance hinge must not push the base off the axis). **Checkpoint 1 (user):** the run-in length;
   if the gate fails at 0.8 m and 0.6 m, whether to add in-place turns inside a route.
2. **The detection.** The passages found from the grid replace the given pose. Unit cases: a door from both sides, a
   corridor, a slanted gap, a wall on one side, two doors in a row, a start inside the run-in. Offline: on the 159
   requests the detected pose is within one cell and on the same heading as slice 1's; over the V2 scenarios' routes no
   route is lost and the passages found are listed. Search work, the first pass and the legs together: the planning
   hold's p99 at most three times today's on the door requests and on the longest V2 route. Beyond that, checkpoint 2
   decides whether only the part of the route around a passage is planned again; that needs a design of its own (the
   first pass's raw plan gives the lattice states to cut at) and is not in this plan. Then the door set again. **Checkpoint 2 (user):** the switch on by default, and the reference logs re-frozen.

Each task: test first, one commit, a review prompt file and a subagent review. The mpc suite runs only when that
package changes; all suites at the final check.

## My calls (the user can override)

- `narrow_width_m` 1.25 m (below it B5's margin leaves under 0.14 m per side of the 0.73 m base); `run_in_m` 0.65 m
  from the entry with steps 0.55 and 0.45 m (0.8, 0.7 and 0.6 m before R4's plane: the arc from the hallway's line
  fits these, and the base's front reaches the jambs 0.46 m before the entry); `run_out_m` 0.5 m; `detour_m` 1.5 m;
  `max_passages` 4.
- An exit pose, so that the route is straight through the passage for a goal off the axis as well (leaving a room
  into the hallway turns right behind the door).
- The search-work gate at three times today's hold: the first pass alone is today's work, and the legs cost about as
  much again.
- Every leg is a whole Smac search; planning only around the passage is kept back for the search-work gate.
- The approach's outcome is logged through the result's reason; no new log schema.
- The legs live in `Search`, not in the session: `session.cpp` carries uncommitted perception work on `perception`.

## Left to the builder

The rule for a passage's entry; the search radius and the sampling of the free width; how the legs' statistics add
up; the names of the settings; where the session reads the switch (a `plant_campaign` flag for the experiments).

## Checks

Routing 6 ctest targets plus the new cases; campaign suite; reference logs EQUAL with the switch off; the offline
measurements and the door sets above. Record: roadmap decision log and problem table as solved.
