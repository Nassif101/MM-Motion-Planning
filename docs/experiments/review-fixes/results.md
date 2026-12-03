# Passage approach, slice 1: results

Design: docs/superpowers/specs/2026-12-03-passage-approach-design.md. Plan:
docs/superpowers/plans/2026-12-03-passage-approach-slice1.md. Branch `review-fixes`.

## Task 5: the offline gate (2026-12-03)

Routes only, no closed loop. `route_requests` plans each request with the session's router settings on the V2 map;
`tools/plant/route_approach_report.py` compares the approach off and on. Raw output (git-ignored):
experiment_runs/review_fixes/offline/. Timings on the MacBook Air (M4), dev container, nothing else running.

**The gate passes** on the 159 recorded door requests (`door_requests.json`, `approach_r4.json`):

| | Approach off | Approach on |
|---|---|---|
| Routes found | 159 | 159 |
| Applied (run-in 0.65 m, exit pose 0.5 m) | - | 159 |
| Heading error 0.6 m before the door's plane (median / max, rad) | 0.478 / 0.893 | 0.000 / 0.000 |
| 0.45 m | 0.280 / 0.603 | 0.000 / 0.000 |
| 0.3 m | 0.134 / 0.357 | 0.000 / 0.000 |
| Routes that turn in place inside | 1 | 0 |
| Longer than off (median / max, m) | - | 0.46 / 0.65 |
| Smac iterations against the first pass (median / max) | 1 | 1.14 / 2.09 |
| Validation cell tests against the first pass (median / max) | 1 | 2.17 / 2.33 |
| Ticks of planning hold (median / max) | 1 / 5 | 4 / 8 |
| One tick's search (p99 / max, ms) | 4.6 / 6.7 | 3.6 / 6.9 |

The off column is the recorded routes' (the spec's 0.48 rad at 0.6 m).

**Reported, not gated** (`door_requests_extra.json`):

| Set | Requests | Found off / on | Applied | Not applied |
|---|---|---|---|---|
| Into R4, four goals off the axis | 636 | 634 / 634 | 634 (exit pose 0.5 m, at most 0.88 m longer, 0.000 rad at 0.6 m) | - |
| Out of R4 (five poses in it, five destinations) | 25 | 25 / 25 | 5 (those that start facing the door; exit pose 0.25 m on 4, 0.5 m on 1) | 20: detour |

The two requests without a route (into R4, goal (9.1, 15.2) facing east) have none with the approach off either.

What the detour limit costs (`approach_r4_free.json`, `detour_m` 100): into R4 nothing; out of R4 20 of 25 are applied,
15 of them 1.2 to 3.6 m longer than today's route (the limit is 1.0 m). The robot cannot reverse and the approach pose
lies 0.65 m in front of the door, so from a pose that does not face the door it loops inside the room to line up. The
other 5 (from (7.825, 15.2) facing east) would turn in place inside the route where today's does not.

What a shorter run-in changes (`approach_r4_short.json`, 0.45 m, no steps): applied on the same requests, 0.2 m less
detour (at most 0.67 m into R4); the heading error is still 0.000 rad at 0.45 m before the plane and at most 0.07 rad at
0.6 m, where the approach pose lies. Out of R4 it changes nothing.

Work: no request's iterations exceed the larger of three times the first pass's and 4,096 on the door set. Out of R4, the
requests whose goal faces back towards the door plan a U-turn far from it: 59-60 ticks of hold off, 70-72 on (slice 2's
limit: 10 ticks more).

### For checkpoint 1

Offline cannot say whether B5 drives through the aligned door better, nor which run-in it needs: the door set (Task 6)
can. Open for the user then: the run-in; `detour_m` against the trip out of R4; whether that trip gets a closed-loop
cell.

## Problems and resolutions

| Problem | Cause | Resolution |
|---|---|---|
| Padding the router towards B5's margin loses the door before it straightens the route | 0.6 m before the plane the base's front is only at the entry | Approach pose on the axis (spec, approaches) |
| Routes to a pose 1.1 m before the plane end beside it and turn in place | Smac's 0.20 m goal tolerance; no room for the arc from the hallway's line | Run-in 0.65 m before the entry; every leg but the last must end exactly at its pose |
| The approach applied on no request out of R4 | 0.5 m past the door the 2.0 m hallway leaves no arc: a turn in place at the exit pose; and turns 5 m away counted | Exit pose also 0.25 m past the door; a turn counts within 1 m of route of a pose |
| A joined route turned in place 0.6 m after its start where the first pass does not (Task 4 review) | Only the stretches near the poses were checked | No more turns in place inside the route than the first pass |
| A leg's set-up stacked up to four times in one tick (Task 3 review) | `begin` costs no budgeted iteration | Charged 4,096 iterations of the call's budget: one leg per default tick, three ticks more hold |
| A leg's cap depended on how the work was cut into calls (Task 2 review) | Checked after `advance` | Inside `Leg`, exact over its re-plans |
