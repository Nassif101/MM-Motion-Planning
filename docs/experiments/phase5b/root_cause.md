# Phase 5B fixes: the root cause of the stalls at passages (2026-11-26)

Why this note: slice 1 (B5 reading F2's speed by plan time) and three follow-ups (a breakaway floor, F2's skid
weight 500 and 5000) each moved the failures instead of removing them. The user stopped the fixes ("it doesn't seem
we have a good grasp on the real issue"); this note reads the existing logs for the cause before any more code.

Data: Task 0's baseline (`experiment_runs/phase5b/base_8a12cd2`, main 8a12cd2), the forks at the diagnosis's 18 gap
standstills and the door run (`forks_speed`, `forks_speed2`, `forks_skid`), and the ensembles `s1_time` (time
index and floor), `s1_skid_only` (skid 5000) and `s1_skid5000` (both).

## What the logs show

**1. The robot stops on the route, aligned, right in front of the gap.** At the 18 standstills (baseline): lateral
offset from the route 0-6 cm (two at 10 and 24 cm), heading within 0.1 rad of the route's (one at 0.38), 7-43 cm
before the braces' line.

**2. F2 then plans a sideways slide.** Its fresh plans move the base 2-7 cm sideways in their first second (left in
some runs, right in others), 0.6-1.6 rad off the base's heading in 17 of 19 stops. The base is a skid-steer: it
cannot slide. B5 scales its speed by cos(heading error) and reads the plan by arc length, so the base does not move,
and F2 plans again from rest.

**3. F2 plans no sideways motion until the passage is close.** Over all 160 baseline gap runs, the plans' largest
body-frame lateral speed in their first 2 s, by the base's distance to the gap:

| Distance to gap (m) | 3.5 | 3.0 | 2.5 | 2.0 | 1.5 | 1.0 | 0.5 | 0.0 | -0.5 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Reached runs (m/s) | 0.000 | 0.000 | 0.000 | 0.000 | 0.002 | 0.003 | 0.013 | 0.030 | 0.019 |
| Failed runs (m/s) | 0.000 | 0.000 | 0.001 | 0.001 | 0.003 | 0.004 | 0.006 | 0.054 | 0.057 |

The door shows the same (60 baseline runs): median 0.002 m/s beyond 1 m of the door plane, p90 0.092 m/s within
0.5-1 m of it. The passage is resolved in the last half metre, with motion the base cannot make: the gap standstill
and the late door turn (Task 0: plans turn 1.2-1.9 s before their own crossing) are one behaviour.

**4. Why sliding wins in F2's cost.** The winning plan's cost terms (median, the 18 standstill runs):

| Term | 6-12 s before the stop | 1-10 s after the stop |
|---|---:|---:|
| clearance (hinge to 0.25 m) | 0.012 | 0.567 |
| comfort | 0.026 | 0.828 |
| smooth | 0.014 | 1.059 |
| progress | 0.009 | 0.457 |
| contour | 0.002 | 0.037 |
| skid | 0.000 | 0.092 |

F2's weights (`medium.yaml`): contour 0.5 (a weak pull to the route), skid 50 (sideways motion cheap), clearance 8
towards a 0.25 m target. In a 0.42-0.60 m gap the panel cannot keep 0.25 m on both sides, so the clearance hinge
acts only once the braces are near, and then the cheapest correction is a short slide at the gap (skid an order of
magnitude below the other terms), not an earlier steer: F2 plans as if the base were nearly holonomic.

**5. What each change did, by this reading.**

| Variant (ensembles, 240 runs) | Gap reached | Gap standstills | Gap contact runs | Door | Beam |
|---|---:|---:|---:|---:|---:|
| Task 0 (8a12cd2) | 86/160 | 21 | 1 (1 tick) | 59/60 | 20/20 |
| time index + floor (`s1_time`) | 96/160 | 1 | 1 (10 ticks) | 58/60 | 20/20 |
| skid 5000 alone (`s1_skid_only`) | 112/160 | 3 | 2 (654 ticks) | 53/60 | 19/20 |
| both (`s1_skid5000`) | 114/160 | 0 | 3 (3109 ticks) | 54/60 | 19/20 |

- The time index moves the standstills on into the gap, where F2's plans then go infeasible (infeasible stalls 51
  to 62): it treats B5's reading of a plan the base cannot drive, not the plan.
- Skid 5000 makes F2 plan drivable paths (first-second path 0.02-0.07 rad off the heading, against ~1.3 rad), and the
  gap passes more. It also exposes the other half of the same assumption: with contour 0.5 F2 lets the base drift off
  the route (for clearance or comfort) and used to slide back; a base that cannot slide arrives off the goal (4 door
  runs missed the hallway goal by 0.18-0.23 m sideways) or sits in a local minimum (the door fork).
- Skid 5000 alone does nearly all of the gap's gain (112 against 114 with both; Fisher p 0.002 against Task 0), so
  the time index adds little once F2's plans are drivable.
- The contacts come with skid 5000, not with the time index: 2 of the 3 contact runs recur with skid alone (the same
  cells and seeds, e3_gap_turn_3 s15 and e3_gap_turn_4 s14). Each contact follows B5 leaving its infeasible fallback
  for a new plan that turns the base 0.3-0.4 rad and swings the arm 0.5 rad within 1.5 s (a skid-steer F2 turns where
  it used to slide; with the panel on the arm a base turn sweeps it into a brace). Why B5's collision rows let it
  happen (its slack gate reads 0.27-0.47 m at the hold) is not explained yet.
- The hallway miss: the r4_from_west runs overshoot the hallway goal, turn and come back (baseline and skid alike).
  The baseline settles 0.095 m off the goal sideways, inside the tolerance; with skid 5000 it parks 0.15-0.23 m off
  (5 of 20, a clear regression of that cell), F2's last plan holding (its goal and progress terms near 0): removing a
  sideways residual needs a manoeuvre (back up, turn, drive) that F2's local search does not find.
- Unchanged by every variant: 42-45 of the remaining gap stalls are infeasible (B5's fallback or gate hold), the
  margin hand-over that slice 2 targets.

## The cause

F2's base model and cost assume a nearly holonomic base (sideways motion cheap, route-following weak), while the
robot is a skid-steer. F2 therefore defers each passage's alignment to the last half metre and resolves it with a
slide, which B5 cannot execute: a standstill in front of a gap, a late turn at a door. Changes that only alter how B5
reads the plan (slice 1) cannot fix a plan the base cannot drive; making sideways motion expensive without letting F2
plan the alternative early (and without keeping the base near the drivable lattice route) trades the standstill for
missed goals and local minima.

The medium diagnosis's "speed standstill" (its point 2) was a symptom: B5 reading a fresh plan from rest at the
measured ~0 speed is real, but the plans it read were sideways slides the base cannot make.

## Proposed fix (one, for the user's ruling)

**Plan the base as the skid-steer it is in F2, and make F2 able to do what a skid-steer then needs.**

1. **No sideways motion in F2's plans** (the skid weight raised to 5000 or an equivalent hard row): passages are
   then aligned early, inside the 8 s horizon, by steering (evidence: the gap 86 to 112 of 160 with this alone).
2. **Before adopting it, fix its two consequences, each read from one replay first:**
   - the contacts (2 runs): why B5 follows a plan whose base turn sweeps the panel into a brace (F2's 0.16 s
     collision samples during a fast turn, or B5's rows on the swing);
   - the final approach (5 hallway misses): a sideways residual at the goal needs a back-up-and-turn F2 does not
     find; either F2 keeps the base nearer the lattice route (a stronger contour, so no residual builds up), or the
     goal approach gets its own manoeuvre.
3. **Drop slice 1's time index** (keep it off): with drivable plans it adds 2 of 160, and it is one more thing in
   B5's reference to reason about.

Then slice 2 (the margin hand-over: most of the remaining gap stalls) and slice 3 (the late turn, re-measured on
drivable plans) as planned.
