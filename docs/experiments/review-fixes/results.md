# Passage approach, slice 1: results

Design: docs/superpowers/specs/2026-12-03-passage-approach-design.md. Plan:
docs/superpowers/plans/2026-12-03-passage-approach-slice1.md. Branch `review-fixes`. The raw logs under
`experiment_runs/review_fixes/` and `experiment_runs/perception/base_given/` were deleted on 2026-12-07 (disk space);
the numbers are the ones recorded here.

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
0.17 to 0.22 m outside, 1 s ahead 0.10 to 0.13 m, and the base drives within about 0.02 m of that. What in F2 does it: the probe below
(`probe_f2.md`) and the logs (Task 6 review) point to the progress term (weight 10, towards 0.24 m/s whatever the curvature)
over the contour term (0.5), with the route's tangent taken over a 0.6 m chord, longer than the 0.5 m arc's own; not told apart
further. Not the clearance hinge (a smaller target makes it worse; the nearer jamb is the outer one). Not the yaw-rate limit of
0.4 rad/s as such: C1 is the slowest (0.12 m/s, 0.24 rad/s needed on the arc) with the smallest command (0.29 rad/s median, at
0.395 in 1 % of the cycles) and overshoots most. An earlier wording of this section blamed the limit.

**The two failures** (west, seeds 12 and 13) do not come in wider than the others: +0.066 and +0.021 m at the approach pose
(successes +0.053 to +0.147), +0.087 and +0.030 m at the mouth (+0.055 to +0.114). What sets them apart is the heading at the mouth:
all 18 successes have turned past the axis (+0.02 to +0.17 rad, steering back to it), these two have not (-0.21 and -0.13 rad, still
facing the outer, east, jamb). They then stop at y = 13.1 to 13.3 and turn farther towards it; only after that does the base stand
0.11 to 0.16 m beside the axis, the base against that jamb the nearest pair (1,563 of 2,170 infeasible cycles and 2,214 of
2,718). In the baseline the same two seeds crossed the mouth on the west side of the axis (-0.027 and -0.096 m, headings -0.21 and
-0.35 rad), where the same heading aims into the opening: the approach shifts all 20 west runs to the east of it. The arm's late
turn is a symptom (seconds after the stop). Class `infeasible_gate_hold`. An earlier wording said they came in wide.

The route search's tick in the closed loop (`--profile-timing`, four runs at a time, goal 1's long searches included): p99
20.7 ms (median run), 33.0 ms at most, the slowest tick 43.1 ms; the baseline has no such times. The set ran with this branch's
collision fix (31aedc6), so its F2 solves are faster than the baseline's (6.6 % measured on the review branch); goal 1 is the same in all 60 runs, so it
biases no outcome.

### The door set at a lower speed (2026-12-03)

The same 60 runs with `probe_speed.yaml` (F2's `speed_fraction` 0.8 -> 0.6, whole run), 15.9 minutes;
experiment_runs/review_fixes/door_speed. The criterion was set before the runs: R4 goal in at least 58 of 60, no cell under 19, no
contact (`--gate-r4`). **It is met, at its limit: 58 of 60 (C1 20, west 19, east 19), no contact.**

| | Off, 0.8 (baseline) | Approach, 0.8 | Approach, 0.6 |
|---|---|---|---|
| R4 goal reached (C1 / west / east) | 57 (20 / 20 / 17) | 58 (20 / 18 / 20) | 58 (20 / 19 / 19) |
| Failures at the door | 3 | 2 | 1 |
| Failures before it | 0 | 0 | 1 (no route) |
| Script success | 54 | 55 | 58 |
| Goal 1 timeouts (east) | 3 | 3 | 1 |
| Sideways at the mouth (median / p90 / max, m) | 0.050 / 0.119 / 0.197 | 0.094 / 0.111 / 0.122 | 0.011 / 0.037 / 0.067 |
| Heading at the mouth (rad) | 0.276 / 0.478 / 0.815 | 0.119 / 0.170 / 0.208 | 0.053 / 0.090 / 0.138 |
| Sideways at the plane (m) | 0.011 / 0.021 / 0.029 | 0.028 / 0.031 / 0.032 | 0.014 / 0.020 / 0.021 |
| Heading at the plane (rad) | 0.053 / 0.093 / 0.153 | 0.043 / 0.120 / 0.141 | 0.019 / 0.039 / 0.095 |
| Time to R4 (median, s) | 32.9 | 33.4 | 41.0 |
| Smallest clearance (mm) | 38 | 38 | 37 |
| Contact runs | 0 | 0 | 0 |

- **The base now drives the aligned route in** (a ninth of the sideways offset at the mouth, less than half the heading error), in
  every cell.
- **The count does not show it:** 57, 58 and 58 of 60 do not differ. One door failure is left against three: with one set each that
  is no result either.
- **The control is missing:** a lower speed with the approach off was not run, so what the speed gives alone is not known.
- The failure before the door (east, seed 10): goal 1 timed out with the base at (12.74, 13.43) beside the hallway's wall, where no
  validated route into R4 starts. The door is not involved. (At 0.8 the same seed reached goal 1 and failed at the door with the
  approach off.)
- The failure at the door (west, seed 11): in at +0.00 m and -0.03 rad at y = 13.075, then the base turns left while the arm
  moves, 0.19 rad 1 s later and 0.44 rad after 7 s, and does not come free. The same as the contour probe's run: an aligned base
  turns away in the mouth. Two runs now.
- It costs 8 s to R4 and 30 s on goal 1 from the east (107 to 137 s of 150).

### The control: a lower speed with the approach off (2026-12-03)

Rulings at checkpoint 1 (user, 2026-12-03): the door is judged on the R4 goal (58 of 60, no cell under 19); the control is run; F2 is
slowed down on tight arcs if the approach adds something. 60 runs, `probe_speed.yaml`, no `--route-approach`;
experiment_runs/review_fixes/door_speed_off.

| R4 goal reached (C1 / west / east) | Approach off | Approach on |
|---|---|---|
| `speed_fraction` 0.8 | 57 (20 / 20 / 17), 3 failures at the door | 58 (20 / 18 / 20), 2 |
| `speed_fraction` 0.6 | **59 (20 / 20 / 19), 0** | 58 (20 / 19 / 19), 1 |

The one failure of the control is the run that has no route into R4 (east, seed 10), the same in both 0.6 sets: every run that got a
route passed the door. Off at 0.6 the base comes in as crooked as ever (0.086 m and 0.359 rad at the mouth, median; on: 0.011 m and
0.053 rad). No pair of the four sets differs (Fisher 0.62 to 1.0).

**The approach adds nothing to the count.** It does what it was built for, a straight base at the mouth, and that does not decide
whether the base gets through: crooked it gets through as often. The premise of this work, "the door failures are the route's",
does not hold as stated. Two things made it look so: half of the baseline's six failed runs were goal 1's hallway timeouts, so
the door's own failures were 3 in 60, too few for a 60-run set to show an improvement (such sets move by 3 between equal
configurations); and the aligned-start test (59 of 60) started from a standstill at a waypoint, so it was slow at the door as
well as aligned (a reading after the fact, not tested).

**What the failures have in common: the base leaves F2's plan in the mouth.** Its yaw against the yaw F2 planned for that moment one
second before (largest over the first 6 s in the mouth, y 12.9 to 13.6):

| Set | Reached R4: median / p90 / max (rad) | Failed at the door (rad) |
|---|---|---|
| Off, 0.8 | 0.056 / 0.086 / 0.145 (57) | 0.28, 0.32, 0.38 |
| Off, 0.6 | 0.050 / 0.084 / 0.094 (59) | - |
| On, 0.8 | 0.034 / 0.051 / 0.067 (58) | 0.21, 0.28 |
| On, 0.6 | 0.034 / 0.050 / 0.068 (58) | 0.24 |

All 6 failures are at 0.21 rad or more, all 232 others at 0.145 or less; the contour probe's failure is at 0.29. In the runs looked
at, F2's plan keeps the base straight (0.01 to 0.04 rad) while B5 commands 0.2 to 0.4 rad/s, and F2's plans turn infeasible once the
base is crooked: the departure comes first. Why B5 turns (the panel's or a wheel's distance to a jamb, its skid or posture terms) is
not shown. F2's change of arm side does not separate the runs (2 of the 4 stuck in the sets on and the probe; 6 of 133 others).

### For the user

1. Stop the passage approach here: off by default, no slice 2, no slow-down on arcs. Proposed.
2. The door's remaining failures: why B5 leaves F2's plan in the mouth (from the logs and forks first).
3. The speed: 0.6 is the only setting without a door failure, but 59 against 57 is no result, and it costs 8 s to R4.

### Where B5 leaves F2's plan in the mouth (2026-12-04, row traces)

Ruling 2 (user, 2026-12-04): from the logs first. 14 runs again with B5's row trace (the 7 door failures, 7 successes of the same
seeds; experiment_runs/review_fixes/trace), then 10 with the trace at every stage of B5's 2 s horizon (f686bd29, `--row-trace-all`;
the 7 failures and 3 successes; trace_all). Every rerun is the original run, pose for pose.

- **Not a tracking error.** One stage ahead (0.1 s) B5's solved state is F2's fresh plan's within 0.012 m and 0.017 rad in all 14
  (median within 0.01 m against the newest plan; up to 0.032 m and 0.086 rad against plans up to 0.4 s old).
- **It starts at the far end of B5's plan, where a row against the door frame's post binds first** (stage 20, 0.4 to 1.5 s before
  stage 10 is 0.1 rad off): the **panel's** in 4 of 7 (west 11 at 0.6, west 12, west 13, east 10), a **front wheel's** in 3
  (east 4, east 5, the contour probe's C1 12; in these the far end is already 0.14 to 0.15 rad off 0.3 s before, with no row
  binding). From that cycle B5's state 2 s ahead turns off F2's; the wheel's row follows in every run (0.2 to 1.1 s before), and
  the binding rows move back stage by stage (20 to 13) as the robot comes on, the gap with them. Over the 2 s before, B5's far end is
  2 to 6 cm behind F2's in 6 of 7 (successes: within 1 cm). Which post depends on the run, not the cell.
- **F2's plan leaves no room at the post.** F2's own check calls its plans feasible with zero slack until the onset, the wheel
  against the post at its margin; once the base is crooked they are infeasible on that pair by 1.4 to 17 mm. In the two traced
  successes at 0.8 the wheel's rows bind too, with B5 on F2's pose (within 3 cm and 0.05 rad) and F2's pose at the margin (within
  5 mm): B5 follows a plan along its own 0.12 m margin (stage 10 within 0.05 rad of F2's at 0.8, 0.12 at 0.6).
- **Reading:** with the panel or a wheel on the margin at the far end, a small difference between B5's solution and F2's puts it
  inside, and B5's linearized step takes it out by turning and slowing (the base cannot slide), which grows. In 5 of 7 B5 then
  commands the 0.4 rad/s cap where F2 plans 0.27 to 0.33 and plans to turn back (an S); in the other two (west 11 at 0.6, C1 12)
  it turns one way. Not shown: why the far end differs in the 3 wheel-first runs before any row binds.
- **Ruled out:** the online tracking model (the same in both groups); a base still turning as it enters (all 240 runs: the successes
  turn as much); a pull towards the router's route (B5 follows F2's own path while it follows F2: `MediumSwitch` replaces its route
  with the plan's); rows only B5 has (mid-stage and hull-point rows are off in both).

### Forks at the mouth (2026-12-04)

The user's word: "go ahead with the two fork settings and the 14 runs". Fork settings e7f98646. The 7 failures forked 3 s
before the drift (stage 10 0.1 rad off for 0.8 s; the panel's row binds up to 1.5 s before, so 2 s was too late), applied at
the next F2 cycle (2.6 to 3.0 s before). Each fork is its original run up to then, pose for pose. (a) `medium_plan_extra 0.03`
with `b5_medium_feasibility b5`: F2 plans every collision row (arm, panel, base) 3 cm beyond B5's margins, B5 judges F2's plans
at its own margins (else plans infeasible at the wider margin only trip B5's 2 s limit). (b) `b5_heading_weight 10` (from 2).
experiment_runs/review_fixes/mouth_forks.

| | Reached R4 | Contacts | Mouth yaw departure, max | Door-post rows binding at stages 11-20 (2 s before the drift) | B5's room at the post, min | Far-end yaw gap, max |
|---|---|---|---|---|---|---|
| Originals | 0 of 7 | 0 | 0.21-0.38 rad | all 7 | 0 m | 0.37-0.61 rad |
| (a) extra 0.03 m | **7 of 7** | 0 | 0.03-0.11 rad | 1 of 7 (the panel, 3 cycles) | +0.002 to +0.069 m (mostly ~0.02) | 0.06-0.25 rad |
| (b) heading 10 | **7 of 7** | 0 | 0.03-0.10 rad | 4 of 7 | -0.002 to +0.029 m | 0.03-0.40 rad (6 of 7 within 0.16) |
| Control: heading 2.02 | **6 of 7** (east 5 fails as before) | 0 | 0.02-0.10 rad (east 5: 0.44) | 6 of 7 | -0.000 to +0.021 m | 0.02-0.21 rad (east 5: 0.60) |

Both rescue every failure, each by its own mechanism: (a) takes away the binding (B5's plan keeps about 2 cm from the post),
(b) keeps the far end on F2's heading while the rows still bind (B5 slows instead of turning).

**The control (user, 2026-12-04: "Go ahead") rescues 6 of 7 as well**: B5's heading weight 2.02, a change too small to matter,
at the same 7 points. 7 and 7 against 6 of 7 is no difference (Fisher 1.0). The failures are knife-edge outcomes: 3 s before
the drift almost any perturbation lets the base through, and the forks say nothing about either setting beyond its mechanism.
What they do show: in the control's passes door-post rows still bind at the far end (6 of 7) and B5's plan still rides the
margin (room 0 to 0.021 m), and it gets through anyway; with (a) the far end keeps about 2 cm and binds in 1 of 7. The binding
is the precondition, the turn its knife-edge consequence. Judging a fix needs ensembles: a set with the setting from the start,
on a measure that every run has (the mouth departure's distribution, the far-end binding at the post) as well as the count.
Neither setting has run as a default: (a) touches F2's room everywhere (narrow doors, the gap, the beam), (b) B5's heading
everywhere (B5 is the frozen baseline; its changes go to the comparability log).

**Closed (user, 2026-12-04, "Option 2").** The cause stays recorded; no setting is tested as a default. (a) is Phase 5B slice 2's
s2a widened to the base (F2 at B5's margin + 0.02 m for the arm cost the gap 129 to 102/160 with the door unchanged; ruled off on
2026-11-27), and the door's whole stake is about 3 failures in 60 at `speed_fraction` 0.8, none at the door at 0.6. Next: the
parallel seed bank (review plan item 2), its control runs agreed before any design.

## Review plan item 2: the seed bank's control runs (2026-12-04)

The review response found every pose seed in every cycle (`seeds_per_cycle` 5) with a fixed budget of 120 SCP iterations
per cycle (against 1 and 30) at 160 of 160 on the gap set (control 155) and asked for the two changes apart before any
design (user, 2026-12-04: "Go ahead"). All arms at fixed iteration budgets (reproducible); the control and the bank are the
recorded review-checks sets (c1090a8): 10 of their runs rerun on this branch with their own arguments are the same, field
for field. experiment_runs/review_fixes/seed_controls; `probe_bank.yaml` (= the recorded bank's config).

| Gap set, 160 runs | Control 1 x 30 | Budget only 1 x 120 | Seeds only 5 x 30 | Bank 5 x 120 |
|---|---|---|---|---|
| Reached | 155 | **160** | **159** | 160 |
| `straight_4` | 16 | 20 | 19 | 20 |
| Medium cycles cut by the budget | 49 % | 0 % | 92 % | 0 % |
| SCP iterations per cycle, median | 20 | 23 | 30 | - |
| B5 cycles fallen back on an infeasible plan | 1,526 | 0 | 0 | 0 |
| Runs that executed slack | 7 | 1 | 3 | 3 |
| Side switches per run | 1.63 | 0.82 | 0.01 | 0.74 |
| Smallest clearance (plant) | 20 mm | 43 mm | 46 mm | 41 mm |
| Time to goal, median | 41.5 s | 41.3 s | 41.3 s | 41.5 s |
| F2 cycle p99 (4 jobs at once) | 145 ms | 211 ms | 96 ms | 449 ms |

Beam, 20 runs: 20 of 20 in every arm; the smallest clearance 39-46 mm, the bank's 118 mm. The control's and the bank's cycle
times are from the older commit and another day (not comparable); the two new arms ran back to back. The holds before the
first plan (14 per run) are the same in every arm.

**Either change alone gives about the whole gain.** The control's failures are solves cut short: half its cycles end at the
budget, its plans turn infeasible and B5 falls back. A larger budget lets the incumbent and the one rotating seed finish (23
iterations at the median: few cycles need more; their peaks set the p99 at the limit of 75 % of the 0.28 s cap). Five seeds in
today's 30 iterations try 3 to 6 seeds briefly in every cycle; a fresh seed wins 45 % of cycles (25 % with one), and the swing
side no longer switches. At today's compute: F2's p99 96 ms. Neither needs parallel threads. Not run: the door set with either
(the bank had it 53 against 54); the real clock (a time cap in place of the iteration budget).

**Seeds only fails at the door** (user, 2026-12-04: "Go ahead with the door set"; the door set, 60 runs, against the same set
with today's F2, base_given/door):

| R4 reached | Today's F2 | Seeds only 5 x 30 |
|---|---|---|
| C1 | 20 of 20 | **12 of 20** (Fisher 0.003) |
| East | 17 | 17 |
| West | 20 | 15 (4 of them stuck on goal 1 in the hallway; 0.047) |
| All | 57 | **44** (0.002) |

The C1 failures are the mouth's wedge (the base turned 0.3 to 0.9 rad at y 13.2-13.4, F2 infeasible for 1,500-2,100 B5 cycles),
in 8 runs against none; no contact. Seeds only is out as a default: a fresh seed that had about 5 iterations wins 45 % of the
cycles, which the gaps take and the door's mouth does not. The bank (every seed with 120 iterations) had no door loss (53 against
54), so the gain needs the iterations, not the rotation alone.

**Budget only keeps the door** (user, 2026-12-04: "Go ahead with the door set"): R4 57 of 60 (C1 20, east 19, west 18) against
57 (20, 17, 20) with today's F2, script success 56 against 54, no contact, time to R4 32.3 s against 32.9 s. With gap 160 of 160
and beam 20 of 20 it meets item 2's outcome gate (gap 158 or more with `straight_4` 19 or more, no loss on door and beam). It
misses the clock:

| F2 cycle at 4 jobs | p50 | p99 | p99.9 | over 210 ms | over 280 ms (the cap) |
|---|---|---|---|---|---|
| Today, door | 65 ms | 141 ms | 171 ms | 0.03 % | 0.01 % |
| Budget only, door | 53 ms | 284 ms | 326 ms | 4.5 % | 1.4 % |
| Budget only, gap | 48 ms | 211 ms | 261 ms | 1.0 % | 0.04 % |
| Seeds only, door | 81 ms | 118 ms | 142 ms | 0 | 0 |

The ROS node has no iteration budget: F2 is capped by time (0.28 s); the campaigns' 30 iterations are the reproducible stand-in
for what the hot host does within the cap. So budget only is not a setting but a measure: F2 with more compute per cycle. Where
it goes: 3 to 5 % of the cycles exceed 30 iterations, and those are the cycles that solve all six seeds (median 80, at most 90
iterations), each seed at most 15 (`scp.max_iter`). Solved side by side, such a cycle takes about two seeds' time (most are
escalations: the incumbent and a seed, then four more; the design review). That is the
parallel bank's case, now measured: the seeds of a cycle on separate threads with a deterministic merge, to give F2 the
iterations within the cap.

## Review plan item 2: F2's seeds side by side, built (2026-12-04)

Design docs/superpowers/specs/2026-12-04-parallel-seed-bank-design.md (approach A: the seeds a cycle already solves, on
parallel workers), plan docs/superpowers/plans/2026-12-04-parallel-seed-bank.md, executed continuously with a subagent
review per task (user, 2026-12-04). `parallel_seeds` in medium.yaml, default 1: today's F2, the reference logs EQUAL after
every task. Commits 6527a290..e6dd1474 and the review fixes.

**The same plans, in parallel.** With 4 workers F2 publishes exactly the plans of today's F2 without a binding budget:
- tests: the angled door and the low beam (4 workers against 1, no budget), door B on the shipped medium.yaml (4 workers
  at 30 against 1 at 120: 132 plans, an escalation, 24 seeds merged into the incumbent's slot), bit for bit;
- the campaign check: the 12 recorded budget-120 runs with the most escalations (6 gap `straight_4`, 4 door, up to 230
  escalations; 2 also with 6 workers) rerun with 4 workers at the campaigns' budget 30: every frame after the Hello the
  same (86,393 frames, 3,449 plans). The budget-120 sets therefore stand for the outcome gate: gap 160 of 160
  (`straight_4` 20), door R4 57 of 60 (today 57), beam 20 of 20, no contact.

**The clock** (the real clock: `--iteration-budget 0`, the 0.28 s cap only; the door's 3 cells x 3 seeds and the gap's 8
cells x 1 seed per arm; experiment_runs/review_fixes/seed_gate/timing):

| F2 cycle (ms) | 1 worker | 4 workers | 6 workers |
|---|---|---|---|
| One run at a time: p50 / p99 / max | 37 / 188 / 248 | 27 / **82** / 105 | 27 / **80** / 104 |
| Four runs at once: p50 / p99 / max | 49 / 244 / 284 | 37 / **131** / 202 | 36 / **134** / 168 |
| Cycles over 210 ms (one / four at once) | 0.26 % / 1.79 % | 0 / 0 | 0 / 0 |
| Cycles cut by the cap (one / four at once) | 0 / 9 | 0 / 0 | 0 / 0 |

Every arm reached its goals in 17 of 17 runs. Heat: within each arm the first and last thirds agree (p90 within 4 ms), and
the 1-worker arm rerun at the very end (after the hottest stretch) matched the first (p50 37, p90 71, p99 157 against 188).
**The gate is met** for 4 and 6 workers: p99 under 210 ms (75 % of the cap) and no cycle cut, one run at a time and also
four at once. One run at a time, 1 worker passes it too (p99 188 ms, no cycle cut): that half of the gate could not fail
(final review I1). The case for 4 workers is the four-at-once set (1 worker: p99 244 ms, 1.8 % of cycles over 210 ms, 9
cut; 4 workers: 131 ms, none) and the margin one run at a time (82 against 188 ms). Six workers add nothing over four (the escalation's round 2 has at most 4 seeds). Not measured: live under
ROS beside B5 and Unity, where F2 shares the performance cores (the session plans while the plant waits, so these are a
lower bound): a live check would record B5's cycle times and missed deadlines too, since in the session B5 waits while F2
plans (final review). Open for the default: in the campaigns the 30-iteration stand-in binds in 3-5 % of cycles, while
serial F2 on the real clock one run at a time cut none, so the stand-in may understate serial F2 on an idle host. The
default stays 1 until the user decides.

**Thread safety:** a ThreadSanitizer build of the vendored DAQP, B5's library and F2 ran the pool's, the planner's and the
rounds' tests (2 and 4 workers, door B on the shipped config) with no warning; the system FCL and libccd, not instrumented,
hold no mutable global state on the path (a function-local lookup table, a solver per call, a read-only origin).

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
| 21 | The base does not follow the straight route in: 0.10-0.12 m outside at the approach pose | F2 plans it: its progress term outweighs the contour term on the arc (probe_f2.md, Task 6 review); not the clearance hinge, not the yaw-rate limit as such | Open (checkpoint 1) | Task 6 |
| 22 | The record blamed the yaw-rate limit, and said the failed runs came in wide | Read off one run and one number each; the per-cell and per-run tables were not made first | Both corrected from the tables (Task 6 review) | Task 6 |
| 23 | The set's report called script success "reached R4" | One flag for two questions | Both counts, `--gate-r4`; the time to R4 over the runs that reached it | Task 6 |
| 24 | An aligned base turns away in the door's mouth and wedges (contour probe C1 seed 12, lower speed west seed 11) | B5 turns it against F2's plan, as in every door failure of the four sets: a row against the door post binds at its plan's far end (the panel's in 4 of 7, a front wheel's in 3; F2 plans them on B5's margins) and B5 turns out of it | Not fixed (user, 2026-12-04): knife-edge (forks 7 of 7 per setting, control 6 of 7); the margin buffer that would remove it cost the gap in Phase 5B (slice 2, s2a); speed 0.6 is the measured lever | Task 6, row traces, forks |
| 25 | The premise (the door failures are the route's, 6 of 60) did not hold | Three of the six were goal 1's; the aligned-start test was slow as well as aligned; the gate asked more than 60 runs can show | The control: off at 0.6 reaches R4 in 59 of 60 | Task 6 |
| 26 | The row trace could not show where the departure starts | It covered stages 1, 2, 5, 10; the first binding row is at stage 20 | `--row-trace-all`: every stage, on request | f686bd29 |
| 27 | A first-order estimate put F2's pose 0.08-0.24 m inside B5's margin | The row's gradient extrapolated over 0.3 rad of yaw | F2's exact check: at the margin, not inside; estimates kept to poses within 3 cm and 0.05 rad | row traces |
| 28 | The record said the far end turns before any row binds, the wheel first, and B5 pulled towards the router's route | The first-row search looked at base rows only; the route claim was not checked against `MediumSwitch` | The panel's row binds first in 4 of 7; B5 follows F2's own path (review) | row traces |
| 29 | Five seeds in today's 30 iterations lost the door (44 of 60) | Fresh seeds with about 5 iterations won 45 % of the cycles; the door's mouth takes such plans badly | Not built; the gain needs the iterations (the bank had no door loss) | seed controls |
| 30 | A larger iteration budget alone passed every set but took F2's p99 to 284 ms | All of it in the 3-5 % of cycles that solve six seeds one after another | The seeds of a cycle side by side (`parallel_seeds`): p99 82 ms with 4 workers | seed controls, item 2 |
| 31 | The design claimed 2 workers never cut a seed and that `capped` keeps its meaning | It overlooked the escalation's four round-2 seeds and lanes ending at exactly 0 | Equivalence from 4 workers; `capped` only for a seed not started or interrupted (design review) | design |
| 32 | A cycle that reused the last plan would have published that plan's round trace | The stale path copied this cycle's seeds but not its rounds | Copied; Planner.AStaleCycleTracesItsOwnRounds (fails without the fix) | 663cc1df |
| 33 | The rethrow test could not tell the lowest index from the first in time | Both throwing jobs ran on one worker | RethrowsByIndexNotByTime: the higher index throws first | cd2880e2 |
| 34 | The timing arms ran one after another, so heat could favour the first | The driver ran the arms in sequence | The 1-worker arm rerun at the end: the same (Task 4 review) | seed gate |
