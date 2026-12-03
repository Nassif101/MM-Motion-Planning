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
| The slowest tick per request (p99 / max over the requests, ms): one planner for all | 4.3 / 5.0 | 7.2 / 18.0 |
| The same, a new planner per request | 6.0 / 9.6 | 5.1 / 6.2 |

The off column is the recorded routes' (the spec's 0.48 rad at 0.6 m). The tick times of two repetitions differ as much
as off and on do: they show no large cost, not a ratio; slice 2's tick gate needs repeated timed runs. The gate also checks
the route from the approach pose through the passage to the exit pose (heading, at most 0.05 m beside the axis), the poses
on it, the turns near them and that it crosses the passage as the route off does.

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
detour (at most 0.67 m into R4); the heading error is still 0.000 rad at 0.45 m before the plane and at most 0.073 rad at
0.6 m, where the approach pose lies. Out of R4 it changes nothing at `detour_m` 1.0, and without the limit the loops are
no shorter (1.2 to 3.3 m against 1.2 to 3.6 m).

Work: no request's iterations exceed the larger of three times the first pass's and 4,096 on the door set. Out of R4, the
requests whose goal faces back towards the door plan a U-turn far from it and hold longer by more than slice 2's limit of 10
ticks: five requests by 13 (17, 18, 35, 36 and 59 ticks off).

Offline cannot say whether the hierarchy follows the aligned route: F2's tracking and its clearance hinge, a route adopted
from a drifted state and re-plans are the door set's.

## Task 6: the door set (2026-12-03)

60 runs, realistic plant, seeds 1-20, `corpus_door.json`, lattice routes, `--route-approach approach_r4.json`, the baseline's
flags (`--diagnostics --prediction --seed-detail`) and `--profile-timing`; 13.2 minutes, 4 jobs, nothing else running.
experiment_runs/review_fixes/door_approach against experiment_runs/perception/base_given/door (`c1090a8`; identical run for
run to the review's control set). `tools/plant/door_crossing_report.py`; contacts counted at the plant's 50 Hz samples, as in
the baseline.

**The gate fails as written:** 55 of 60 runs by script success (58 needed), 17 of 20 from the east (19 needed), no contact.

**The gate could not have passed.** Script success needs goal 1 (the hallway) too. Goal 1 is the same in all 60 runs, time
and final pose, with the approach off and on (its route crosses no passage), and it times out in three runs from the east
(seeds 3, 15, 20) in both sets: at most 57 of 60 and 17 of 20 were possible. All three then reached R4 in both sets. The
limits were set in the review response from the aligned-start test, which was judged on the door goal alone; the two counts
were mixed.

| | Approach off | Approach on | Fisher two-sided |
|---|---|---|---|
| Script success | 54 of 60 | 55 of 60 | |
| R4 goal reached | 57 of 60 | 58 of 60 | 1.0 |
| from C1 | 20 | 20 | |
| from the west | 20 | 18 | 0.49 |
| from the east | 17 | 20 | 0.23 |
| Contact runs | 0 | 0 | |
| Time to R4 (median, s) | 33.1 | 33.4 | |
| Smallest clearance (mm) | 38 | 38 | |
| Heading error at the mouth, y = 13.15 (median / max, rad) | 0.276 / 0.815 | 0.119 / 0.208 | |
| Sideways at the mouth (median / max, m) | 0.050 / 0.197 | 0.094 / 0.122 | |
| Heading error at the plane (median / max, rad) | 0.053 / 0.153 | 0.043 / 0.141 | |
| Sideways at the plane (median / max, m) | 0.011 / 0.029 | 0.028 / 0.032 | |
| B5's fallback cycles into R4 (sum) | 8,439 | 5,728 | |

Every run was planned with the approach (run-in 0.65 m, exit pose 0.5 m), no re-plan. The approach removes the three failures
from the east and brings two from the west; on the count the sets do not differ.

**The base does not follow the straight route in.** At the approach pose (y = 12.95) it faces the door (heading error 0.01 to
0.03 rad, median) but stands 0.10 to 0.12 m beside the axis, on the outside of its turn, in every cell, and steers back over
the run-in: 0.12 to 0.16 rad at 0.45 m before the plane. **F2 plans it so:** 5 to 7 s ahead its plan passes the approach pose
0.17 to 0.22 m outside, 1 s ahead 0.10 to 0.13 m, and the base drives within about 0.02 m of that. Three things can do it, not told
apart here: the contour weight (0.5) against F2's smoothness; the clearance hinge (0.25 m, weight 8), which pushes away from
the inner jamb while the door leaves 0.16 m a side; and the yaw rate: over the last 4 s before the pose the command is 0.31
rad/s (median), 0.38 (p90), at the envelope's 0.4 in 5 % of the cycles, at 0.14 m/s, and the 0.5 m arc would need more than
0.4 rad/s above 0.2 m/s.

**The two failures** (west, seeds 12 and 13): the base comes in 0.07 to 0.11 m to the east, stops at y = 13.1 to 13.3 while
F2 turns the arm, and turns away from the axis (0.1 to 0.9 rad) against the east jamb: the nearest pair in the infeasible
cycles is the base against that jamb (1,563 of 2,170 and 2,214 of 2,718), F2's plans alternate between ok and infeasible,
and it does not come free. Class `infeasible_gate_hold`.

The route search's tick in the closed loop (`--profile-timing`, four runs at a time, goal 1's long searches included): p99
20.7 ms (median run), at most 33.0 ms; the baseline has no such times.

### For checkpoint 1 (the user)

1. The gate: judge the door set on the R4 goal (as the aligned-start test was), or on script success against what goal 1
   allows (57 and 17)?
2. F2 in the run-in: the route is straight and F2 does not drive it. To be told apart by forked or repeated runs (asked for
   first): a higher contour weight near an applied passage, the clearance hinge capped at what the passage leaves, a lower
   speed on the arc, or a longer run-in (the arc leaves room for 0.65 m only; 1.1 m needs a turn in place inside the route).
3. `detour_m` and the trip out of R4; a closed-loop cell for it.

## Problems and resolutions

Found by: the design spike, the tests, the reviews of each task (a second agent), or the offline sets. Commits on
`review-fixes`.

| # | Problem | Cause | Resolution | Where |
|---|---|---|---|---|
| 1 | F2 paid for a count it never read (14-21 % of the collision pass) | `CollisionModel::rows` evaluated every pair beyond the budget to count them | Counted on request only | 31aedc6 |
| 2 | Asking for that count could change the rows at contact | The second loop's pairs entered the kept set; at contact an exact distance can lie under its lower bound | The rows come from the first loop only; 0 of 112,539 stages differ from the previous selection in the reference runs | 06b6853 |
| 3 | No test failed if a pass without statistics counted again (F2's call) | The count has no other observable effect there | A timing test at the V2 door, in optimized builds | 06b6853, b18b123 |
| 4 | Padding the router towards B5's margin loses the door before it straightens the route | 0.6 m before the plane the base's front is only at the entry | Approach pose on the axis | c208177 |
| 5 | Routes to a pose 1.1 m before the plane end beside it and turn in place | Smac's 0.20 m goal tolerance; no room for the arc from the hallway's line | Run-in 0.65 m before the entry; every leg but the last ends exactly at its pose | 16fc04c |
| 6 | A route along the gate's plane was missed, or put in the wrong order | The crossing was read at the last pose on the plane | Where the route first lies in the gate | 51204e3 |
| 7 | The straightness check accepted poses that never move, and did not look at its ends | Only chords were checked | It starts and ends at its poses and moves | 51204e3, b18b123 |
| 8 | A leg's iteration cap depended on how the work was cut into calls, and forgot a re-plan's work | Checked after `advance`, on the port's counter | Inside `Leg`, exact over its re-plans | 195cc36 |
| 9 | 18 of 40 deliberate errors in the failure rules went unnoticed | The rules were reachable through real searches only | `ApproachPlan`, without a search or a grid, tested on hand-made legs | 195cc36 |
| 10 | A leg's set-up stacked up in one tick | `begin` costs no budgeted iteration | Charged 4,096 iterations of the call's budget: one leg per default tick | 34bb56c |
| 11 | A failure where a leg starts cost the pose it leads to | The rules looked at the leg's end | The pose the leg starts from | 34bb56c |
| 12 | The joined route ignored the pose limit; its reason and statistics were the first pass's | Not carried over | Its own; every re-plan counted | 34bb56c |
| 13 | The approach applied on no request out of R4 | 0.5 m past the door the 2.0 m hallway leaves no arc: a turn in place at the exit pose; and turns 5 m away counted | Exit pose also 0.25 m past the door; a turn counts within 1 m of route of a pose | 34bb56c, 18e9916d |
| 14 | A joined route turned in place 0.6 m after its start where the first pass does not | Only the stretches near the poses were checked | No more turns in place inside the route than the first pass | 18e9916d |
| 15 | A settings file could leave the approach off unnoticed; errors named no key; a huge integer wrapped | `enabled` optional; one message for all; no range check | `enabled` required, the key named, the range checked | 18e9916d |
| 16 | A campaign with the approach could have resumed into runs with other settings | Resume asked the binary for its fingerprint without the run's file | Asked with it, once per file | 7426bde |
| 17 | The offline gate let bad routes pass: beside the axis, without the exit pose, crossing twice | It measured headings before the passage only | Offset, heading and poses through to the exit pose; crossings against off | Task 5 review |
| 18 | The offline timings made the approach look faster | Ticks pooled: three cheap leg ticks per request hid the slow first one | The slowest tick per request | Task 5 review |
| 19 | One "EQUAL" of the reference logs came from an old binary | The compiler was killed (10 jobs, 7 GB) and the run went on | Three jobs; every script stops on a failed build | - |
| 20 | The door set's gate could not be passed | It counted goal 1's hallway timeouts, which no route into R4 changes, while its limits came from a test judged on the door goal | Found by comparing goal 1 run for run; reported both ways, the gate is the user's at checkpoint 1 | Task 6 |
| 21 | The base does not follow the straight route in: 0.10-0.12 m outside at the approach pose | F2 plans it: contour weight, clearance hinge or the yaw-rate limit on a 0.5 m arc, not told apart | Open (checkpoint 1) | Task 6 |
