# Route search: an aligned approach to narrow passages (design)

Date: 2026-12-03. Branch `review-fixes` (off `perception` at `c1090a8`). Status: draft, for the user's approval
(revised after the builder check and the design review of 2026-12-03).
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
  passage to a run-out distance past it. Gate (adopted plan): door set at least 58 of 60, the east approach at least
  19 of 20, no contact run.
- Non-goals: no change to the Smac port's search (ADR 0019: an exact port), to `nav2_global_planning.yaml` or
  `dynamic_footprint.yaml` (the frozen Nav2 baselines read them), to F2 or B5. No reverse motion (item 5 of the plan,
  later, only if door stops remain). No in-place turn inside a route (the session turns in place only at a route's
  start). The 0.90 m core doors stay admitted as today.
- Anti-goals: a route without a narrow passage changes in any way; a request that finds a route today finds none.

## Constraints

- The router's footprint is the base hull padded by 0.03 m per side (0.02 m geometric, 0.01 m costmap); the lattice
  has 16 headings, a 0.5 m turning radius and in-place turns; Smac ends a search within 0.20 m of its goal when the
  goal itself is not reached, and with that tolerance it does not check the goal pose before searching.
- The session follows the route's x, y polyline (`session.cpp`, route adoption). A pose repeated with another yaw
  becomes a corner, not a turn.
- Search work is budgeted per 20 ms tick (4,096 Smac iterations); the plant holds while a search runs.
- With the switch off every log stays byte-identical (reference logs EQUAL).

## Approaches

Measured offline on the 159 recorded door requests, re-planned with the session's router settings
(`experiment_runs/review_fixes/route_probe/`; at today's settings the routes reproduce the recorded ones).

1. **Pad the router's footprint towards B5's margin.** At 0.06 m per side 157 routes, heading error at 0.6 m before
   the plane 0.42 rad; at 0.09 m 69 routes, 0.29 rad; at 0.12 m none. It loses routes before it straightens them: at
   0.6 m before the plane the base's front is only at the passage's entry, so no padding constrains the heading
   there. Not chosen.
2. **Switch the smoother off.** The raw lattice plan is as crooked (0.46 rad at 0.6 m), and 12 of 159 requests lose
   their route (the raw plan fails the swept validation). Smac's search itself turns late; its penalties have no
   spatial term. Not chosen.
3. **Plan through a pose on the passage's axis (chosen).** The same 159 starts planned to a pose on the door's axis,
   facing through the door: at 0.6 m and 0.8 m before the plane 159 of 159 routes, ending exactly at the pose with no
   in-place turn after the route's start, in 24 to 27 Smac iterations (median; the first pass takes 167). The
   lattice's arc ends at the pose and the smoother pins a plan's end poses. Today's straight run-in is 0.26 m
   (median). At 1.1 m (the hallway's line) 154 of 155 routes end 2 to 8 cm beside the pose (the goal tolerance) and
   150 turn in place there: too far for an arc from this hallway.
   - 3a. the passage found from the route map's geometry (chosen by the user): covers perceived gaps; the detection
     is new code.
   - 3b. the axis from the site's door list: exact and simple, blind to anything the lidar finds. Not chosen.
4. Edit the route's polyline (a straight segment with blend arcs of its own): rebuilds what the lattice gives. Not
   chosen.

## Design

All of it lives in `mobile_manipulator_routing` (`Search`), behind `SearchConfiguration::approach`, off by default.
The session passes the setting and logs the outcome; it is otherwise unchanged.

- **First pass.** The search as today: start to goal, smoothed, validated, with its refusal re-plans. Without the
  switch, or when no passage is found on it, this route is the result, unchanged.
- **Narrow passages on the first pass's route.** At a route point, the free width is the distance to the nearest
  occupied cell left of the direction of travel plus the distance to the nearest one right of it (Euclidean, on the
  validation grid: unknown cells free; not rays across the route, which read too wide on a crooked crossing). The
  two cells count only when the segment between them straddles the route point and lies within 45 degrees of the
  normal to the direction of travel (a wall ahead, or a wall on one side only, is no passage). A passage is a run of
  consecutive route points whose free width is at or below `approach.narrow_width_m`; a run is split where the route
  turns by more than 45 degrees. Its gate is the pair of cells with the smallest free width in the run (the first in
  route order on ties); the gate's centre is their midpoint; its axis is the normal of the line between them, in the
  direction of travel. Its entry and its far side are where the passage's two walls begin and end along the axis,
  found with rays normal to the axis from points on it (for R4's door, the jambs' faces). At R4 this reading gives,
  on all 159 first passes, the axis exactly north through x = 7.825.
- **Approach and exit pose.** Both on the axis, at a lattice state, with the lattice heading nearest to the axis:
  the approach pose `approach.run_in_m` before the entry, the exit pose `approach.run_out_m` past the far side (the
  base's rear has then left the passage). A goal nearer to the far side than the exit pose takes the exit pose's
  place. Two passages on one axis closer together than run-out plus run-in are joined into one; otherwise the first
  one's exit pose is dropped. For an axis between two lattice headings the poses are up to 0.23 rad off the axis
  (within 0.09 rad for 46 % of directions); every site door is on a lattice heading. This limit is stated, not
  solved.
- **Before a leg is searched** the approach and the exit pose are checked with the validation footprint, and so is
  the straight sweep between them. A pose that fails is not searched for.
- **Legs.** The route is planned again as legs through the applied poses in route order (start, approach 1, exit 1,
  ..., goal). Each leg is one Smac search with its own smoothing, swept validation and refusal re-plans (its own
  marks, end pose and retry count; a marked costmap never feeds the cached heuristic of a later leg), capped at
  `approach.leg_iterations`. All legs draw on the same per-tick budget. At most `approach.max_passages` per route.
- **A passage's approach is applied** when
  - every leg but the route's last ends exactly at its pose (not at another state within the goal tolerance), and
    consecutive legs meet there;
  - no leg turns in place except at the route's start or at the route's goal;
  - the leg from the approach pose to the exit pose is the straight line between them.
  Otherwise the approach pose is tried at the shorter run-ins of `approach.run_in_steps_m`; when none is applied the
  passage contributes no poses, and the leg across it is an ordinary search between its neighbours.
- **A start inside a passage's run-in** drops that passage's approach pose. Its exit pose is kept when the start is
  on the axis (within 0.09 rad and one cell), as after a re-plan beside a door.
- **Never worse than the first pass.** The joined route replaces the first pass's only when every leg is found and
  validated, its length is at most the first pass's plus `approach.detour_m` per applied passage, and the detection
  run on it finds no passage that the first pass did not have (a leg must not take another door). An exhausted
  budget, a capped or failed leg, a longer detour or a new passage: the first pass's route is the result, whole.
- **The outcome is logged.** With the switch on, the route record carries, per passage, the gate, whether the
  approach was applied, the run-in used, or the reason it was not. With the switch off the record is as today.
- **Determinism.** The detection and the poses follow from the grid, the footprint and the first pass's route only.

## Slices and gates

1. **The legs, from a given passage.** `approach.given_passages` (an experiment input) holds R4's door: axis x = 7.825
   northwards, entry y = 13.60, far side y = 13.90 (the wall is 0.2 m thick around the plane y = 13.75, the jambs
   0.3 m). With the defaults the approach pose is (7.825, 12.95), the 0.8 m before the plane of the offline check, and
   the exit pose (7.825, 14.40). The legs, the rules above and the fallbacks are built and tested, with a forced
   fallback (a blocked pose) among the cases.
   Offline, on the 159 requests: the approach applied on at least 95 %; on the applied routes the polyline's heading
   error at 0.6, 0.45 and 0.3 m before the plane at most 0.09 rad, and no in-place turn after the route's start.
   Reported, not gated: the same starts with three goals off the axis in R4, and the reverse trip (from R4 to the
   three hallway poses), with the share applied and the reasons.
   Then the door set (60 runs, on the user's word): the gate above, the applied run-in per run, and the base's
   sideways error from the axis at the door plane reported (F2's 0.25 m clearance hinge must not push the base off
   the axis). At today's rate of 54 in 60 the gate passes by chance about once in twenty sets.
   **Checkpoint 1 (user):** the run-in length; whether the reverse trip gets a closed-loop cell of its own; if the
   gate fails at every run-in, whether to add in-place turns inside a route.
2. **The detection.** The passages found from the grid replace the given passage. Unit cases with their expected
   results: a door from both sides, a door crossed crooked, a corridor, a door off a narrow corridor, a gap on a
   lattice heading and one between two headings, a wall ahead, a wall on one side, two doors in a row on one axis and
   on two, a start inside the run-in on and off the axis. Offline: on the 159 requests the detected poses equal
   slice 1's; over the V2 scenarios' routes no route is lost and the passages found are listed.
   Search work per request, the first pass and the legs together: Smac iterations plus validation cell tests at most
   three times the first pass's, on the door requests and on each V2 scenario route; the wall time of a tick (p99
   over those searches, the heuristic's set-up for each leg included) reported against today's. Beyond three times,
   checkpoint 2 decides whether only the part of the route around a passage is planned again; that needs a design of
   its own (the first pass's raw plan gives the lattice states to cut at) and is not in this plan.
   Then the door set again. **Checkpoint 2 (user):** the switch on by default, and the reference logs re-frozen.

Each task: test first, one commit, a review prompt file (`docs/reviews/review-fixes/`, git-ignored) and a subagent
review. The mpc suite runs only when that package changes; all suites at the final check.

## My calls (the user can override)

- `narrow_width_m` 1.25 m (below it B5's margin leaves under 0.14 m per side of the 0.73 m base); `run_in_m` 0.65 m
  from the entry with steps 0.55 and 0.45 m (0.8, 0.7 and 0.6 m before R4's plane: the arc from the hallway's line
  fits these, and the base's front reaches the jambs 0.46 m before the entry); `run_out_m` 0.5 m; `detour_m` 1.0 m
  (the offline routes through the pose are at most 0.65 m longer); `max_passages` 4; `leg_iterations` twice the
  first pass's iterations plus one tick's 4,096.
- An exit pose, so that the route is straight through the passage for a goal off the axis as well (leaving a room
  into the hallway turns right behind the door). Where the leg after it would turn in place at the exit pose, the
  passage is not applied; slice 1 reports how often.
- The search-work gate at three times the first pass's work: the first pass alone is today's work, and the legs
  cost about as much again.
- Every leg is a whole Smac search; planning only around the passage is kept back for the search-work gate.
- The reverse trip is measured offline only until checkpoint 1 (a closed-loop cell needs a baseline set of its own).
- The legs live in `Search`, not in the session: `session.cpp` carries uncommitted perception work on `perception`.
  The session's part is the setting and the route record's new field.

## Left to the builder

The search radius and the sampling of the free width; whether the free width is taken between cell centres or cell
edges (R4's 1.05 m door reads 1.10 m between centres); how the legs' statistics add up; the names of the settings;
where the session reads the switch (a `plant_campaign` flag for the experiments).

## Checks

Routing 6 ctest targets plus the new cases; campaign suite; reference logs EQUAL with the switch off; the offline
measurements and the door sets above. Record: roadmap decision log and problem table as solved.
