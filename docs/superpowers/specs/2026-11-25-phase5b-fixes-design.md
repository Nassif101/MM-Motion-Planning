# Phase 5B, stage 1: the F2/B5 hand-over, the standstill and the late passage turn (design)

Date: 2026-11-25, revised 2026-11-26. Branch `phase5b-fixes` (off main 8a12cd2). Status: approved 2026-11-25; slice 1
replaced 2026-11-26 (the user agreed the root cause and its fix, below).

## Intent

The medium-planner diagnosis (docs/experiments/medium-diagnosis/diagnosis.md, Summary) found why F2 + B5 fail on
E3's gap cells and at the R4 door: F2's plans end a few millimetres outside the same 0.05 m margin B5 enforces, and
B5 drops them after 2 s (`medium_max_infeasible_s`); every new F2 plan starts at the measured zero speed and B5's
command stays under its 5 mm/s dead band (the speed standstill). The user also sees the panel turned late at doors
although F2 plans 8 s ahead. 5B's roadmap work (F1 dense, F3 MINCO) feeds the same B5 hand-over, so the user ruled
(2026-11-25): **fix the hand-over first**, then F1/F3 in their own spec, compared on the fixed hand-over.

### The late turn, measured (2026-11-25, this design's recon)

On the 60 R4 door runs (`experiment_runs/medium-diag/door`, 58 cross the door plane y = 13.75; the metric is defined in
Slice 3's measurement below and becomes a tool in the plan's Task 0): the door is inside F2's plan about 5.7 s before the crossing (median), but every plan turns the panel
in its last 1.2-1.9 s before its own crossing; plans made 3-5 s out pass the door in another pose (about 1 rad from
the executed one, another joint in 49 of 50); F2 settles on the executed pose about 2 s out. The executed turn (half
done 1.3 s, about 0.4 m, before the door) follows the last plans (1.2 s). **The late turn is F2's: no incentive to
turn early (the strong comfort pull `comfort_free` is already released 1.5 m before a conflict; the weak `comfort`
0.05 remains; the clearance hinge acts within 0.25 m), and a passage pose chosen late. B5 is not the bottleneck.**

### Revision 2026-11-26: the root cause (docs/experiments/phase5b/root_cause.md)

Slice 1 as first designed (B5 reads F2's speed by plan time) and its follow-ups moved the failures instead of removing
them. The logs show why: **F2 plans the base as nearly holonomic** (route pull `contour` 0.5, sideways cost `skid`
50). It plans no sideways motion until a passage is about 1 m away, then resolves it in the last 0.5 m with a short
sideways slide (2-7 cm, 0.6-1.6 rad off the base's heading), the cheapest term in its cost there. The base is a
skid-steer: it cannot slide, B5 scales its speed by the heading error, and the robot stands in front of the gap; at
the door the same late resolution is the late turn. Making sideways motion expensive (skid 5000) lets the gap pass far
more often (86 to 112 of 160 alone) but exposes two consequences: 2 gap runs with a contact (a base turn sweeps the
panel into a brace) and 5 of 20 r4_from_west runs that park 0.15-0.23 m sideways off the hallway goal (no manoeuvre
to remove a sideways residual). The time index adds 2 of 160 on drivable plans. **User (2026-11-26): fix it in F2 —
no sideways motion — after fixing its two consequences; the time index stays off.**

## Goals (the user's bar, 2026-11-25)

- E3's gap cells: clearly fewer than today's 74 stalls in 160 runs, no new contacts. Cells whose geometry leaves the
  panel no room at the planning margin are recorded as such, not tuned for.
- R4 door (`corpus_door.json`, 60 runs): 60 of 60 (59 today); the passage turn half done at least about 3 s before
  the door plane (1.3 s today).
- Low beam (`v2_low_beam_123_nav`, 20 runs): 20 of 20 or better, `fold_back` chosen where it fits.
- Every judgement on perturbed-run ensembles, never single runs.
- Revision 2026-11-27: slice 3's gate covers all eight gap cells again (the geometry exclusion of the 0.42 m cells is not
  established: F2 passes with its own tilted posture, not the qualified pose the check measured); the door's 60/60
  waits for the base-at-the-post fix (out of slice 3), slice 3 keeps 58/60 or better.

## Non-goals, anti-goals

- Non-goals: F1, F3, F4 (next spec); 5 Hz on the Mac (user: not a goal as long as everything works); raising the
  iteration supply beyond what fits the period; 5C (movers); B5's re-freeze (E5, at the end).
- Anti-goals: a fix that passes by weakening B5's safety (its own 0.05 m margin rows, slack gate, E1's limits) or
  brings new contacts; a fix tuned on single runs.

## Approaches (the user's picks, 2026-11-25)

Slice 1, the standstill:
1. **B5 reads F2's speed by plan time (chosen).** Path and posture stay arc-indexed. Contained in B5's medium
   reference; a fresh plan from rest asks for its acceleration within B5's first stages.
2. F2 starts from the previous plan's speed: does not help a true start from rest. Not chosen.
3. Lower B5's dead band or force the breakaway: treats the symptom; the dead band is the plant's friction. Not chosen.

Slice 2, the hand-over at the margin:
1. **Two margins (chosen):** F2 plans with a larger margin than B5 enforces; B5 judges a plan by its own margin.
2. A tolerance band on "infeasible": half the diagnosis' cases go 7-150 mm deep; not chosen alone.
3. **No infeasibility limit (`medium_max_infeasible_s` off): kept as a compared variant** after slice 1 (the
   diagnosis's 0 of 27 was partly the standstill).

Slice 3, the late turn and late commitment:
1. **Every pose seed when a passage enters the plan, a sticky passage pose, and an early-turn term chosen by
   replay (chosen, revised by the user after the recon above):** candidates (a) the comfort release at 3 m instead of
   1.5 m with the weak term off inside it, (b) a larger clearance target near passages (0.25 to about 0.40 m),
   (c) an explicit lead-time term toward the chosen passage pose. Expected winner (c); (a) and (b) are small code
   changes behind keys (the 1.5 m release is a constant, the clearance target one global value), tested first.
2. A comfort fade alone (the first proposal): the release exists already; dropped.

Slice 3, revised (2026-11-27, after the F2 analysis, docs/reviews/phase5b-fixes/f2-analysis.md, not tracked):
1. **Passage commitment (chosen, user 2026-11-27):** a plan that ends committed in front of a passage with a
   posture that cannot pass it is not eligible; F2 then reconfigures before the passage (hold-first seeds) instead of
   driving into the dead end; a lead term pulls toward the passable posture early.
2. A cost-to-go term (a terminal cost estimating how hard the passage is from the plan's end): the principled form of
   the same idea, but its scale against comfort, smoothness and progress is the problem the analysis found; not chosen
   first.
3. More iterations or a longer horizon: measured (the budget at 60 and 90: gap 133 and 138/160 against 129, not
   significant; 90 at the Mac's cap); more search does not change which plan is cheapest. Not chosen.
4. The first slice 3 (onset multistart, sticky pose, comfort release, clearance target): the analysis expects the
   sticky pose to lock the face-on posture in (the label cannot see the panel) and the larger clearance target to make
   the edge-on passage costlier still; superseded.

## Design

### Task 0: today's numbers

The diagnosis' gap and beam ensembles ran before the route-refusal retry (27a5614, 8a12cd2); the door's 59/60 after.
Rerun the gap (160), door (60) and beam (20) ensembles on main 8a12cd2 with the diagnosis' scripts and classes
(`medium_diag.py`), and record them as the baseline every gate compares against (in place of the 74/160 if they
differ). Also: the late-turn metric as `medium_diag.py turn` (below), its baseline on the rerun door runs, and the
reference-log fingerprints of 8a12cd2 (`reference_logs.json`).

### Slice 1 as first designed: time-indexed speed in B5's medium reference (superseded 2026-11-26)

Built and kept behind `medium_speed_index: arc` (the default), with the breakaway floor and the forks' tooling
(commits 226de01..ef89494); not adopted (the revision above). The text below is the record of what was built.

- Each plan sample carries its plan time: a new `t` (s from the plan's stamp) in `MediumSample` and in
  `mobile_manipulator_interfaces/MediumPlanSample` (today `s, x, y, yaw, speed, q`; the samples are spaced by arc
  length, and neither the message nor the run log's sample block, `x y yaw q0..q5`, carries a time; only the log's
  separate 0.1 s display block does). The time comes from the planner's trajectory when it samples by arc length.
  `MediumReference` keeps it; new `speed_at_time(double tau)`: the plan's speed at plan time `tau` (linear between
  samples; before the first and after the last sample that sample's speed, never extrapolated; corrected after the
  Task 1 review, M7). A sample's time is when the planned base leaves it: while the base stays within 1 mm of the last
  sample's arc, that sample's time moves on, so a planned wait shows in the times (Task 1 review I1).
- **The speed reference with `medium_speed_index: time`:** for stage k, `max(speed_at(s_k),
  min(speed_at_time(age + k*dt), v_breakaway))`, capped by B5's own speed as today (corrected in the plan, 2026-11-25:
  the first form, `min(speed_at_time, max(speed_at(s_k), v_breakaway))`, slowed a robot running ahead of the plan's
  clock to the plan's earlier speed, which the intent below does not ask for) (age = now minus the plan's stamp). The lift
  applies only while `s_k < arc_at_time(age + k*dt)`, the robot behind where the plan is at that time (Task 1 review I1:
  without it a planned stop or wait was crept through at the breakaway, and the samples' end passed). **Changed at
  Task 2 (user, 2026-11-26, option 1 of three):** the forks at the standstills' stops reached 10 of 19 with the lift
  above; the door run stayed still with F2's plans asking 0.07-0.27 m/s, because the lift stopped at the plan's own
  slow speed from rest, below the breakaway, which moves nothing. The lift is now the breakaway itself: stage k's
  speed is `max(speed_at(s_k), v_breakaway)` while `s_k < arc_at_time(age + k*dt + 0.5)` (the plan ahead of the robot
  then or within 0.5 s: at a fresh plan's start both are at one place), else `speed_at(s_k)`; still never above what
  F2 planned at that place once moving. So the time
  index can lift a plan's start from rest up to the base's breakaway speed, which is what the standstill lacks, but never
  asks for more than F2 planned at that place once the robot is moving: a robot behind the plan's clock does not get the
  cruise speed in front of a door (my call, the builder check's question 2). Both copies of the lookup change together:
  `Formulation::build` (the QP) and `Formulation::objective` (the merit, formulation.cpp ~847-858). Arc-indexed lookups
  (`yaw_at`, `posture_at`, the route) unchanged.
- The switch `medium_speed_index: time | arc` (wholebody_mpc.yaml); `arc` is today's behaviour and the default until the
  slice's gate passes.
- Judged on: the 21 creep runs and the door run (the diagnosis' fork points, closed loop), then the full ensembles.
  Gate: no stall left that is a standstill (B5's command under the dead band while F2 asks for motion), no new
  contacts, no regression in passing cells.

### Slice 1, revised (2026-11-26): drivable F2 plans

- **No sideways motion in F2's plans.** F2's skid weight raised (5000, the forks' and ensembles' best; a hard row on
  the body-frame lateral velocity only if the weight leaves sideways speed above B5's reach, my call). Behind the
  existing key (`weights.skid`, today 50), so the default logs stay byte-identical until the gate.
- **The contacts first (2 runs: e3_gap_turn_3 s15, e3_gap_turn_4 s14 with skid 5000):** one replay each with B5's
  diagnostics and row trace around the contact, to find why B5 follows a plan whose base turn sweeps the panel into a
  brace (F2's 0.16 s collision samples during a fast turn, B5's rows on the swing, or the switch from the infeasible
  fallback). The fix follows the finding; it must not weaken B5's own rows or gate (anti-goal).
- **B5 follows F2's plan by time (user, 2026-11-26, after Task 2a's replays).** Both skid-5000 contacts are B5's
  arc-length reading of a turn on the spot: F2's drivable plan turns the base 0.6 rad and swings the arm 0.8-1.0 rad
  over ~4 s within 1-7 cm of arc, B5 reads the turn's end as soon as the base creeps a few cm and the later driving
  speed past it, and drives and swings at once (4 s compressed into ~1 s); the panel crosses the gap and the arm's
  stopping distance carries it into the far brace. The standstill was the same reading in reverse. New
  `medium_speed_index: trajectory` (arc stays the default): stage k at plan time tau_k = age + k*dt reads the heading
  `yaw_at_time(tau_k)`, the posture `posture_at_time(tau_k)`, the speed `speed_at_time(tau_k)` (capped by B5's own as
  today), and the lag reference `s_ref[k] = arc_at_time(tau_k)`, at most `medium_max_lead_m` (0.3 m, my call: a
  reference running far ahead once pulled the base into a blocking obstacle, formulation.cpp ~641) ahead of the
  stage's projection and never beyond the goal. Contour, collision rows and the slack gate unchanged. F2 samples also
  by time: `sample_dt` (medium.yaml; 0 = off, today's samples; 0.2 s with `trajectory`, my call), so an arm motion or a
  turn without base travel has samples in time. Gate first on the two contact seeds (no contact), then Task 2c's.
- **The final approach (5 r4_from_west hallway misses):** one replay with the winning plan's cost terms and the other
  seeds at the stop, to find what holds the base 0.15-0.23 m off. Candidates, by the finding: a stronger route pull
  (`contour`, today 0.5) so no sideways residual builds up on a drivable lattice route, or a goal-approach move (back
  up, turn, drive) when a residual is left. Chosen on forks of the 5 runs, then the door set.
- **The door standstill with skid 5000** (r4_from_east s1, s5, s16 at about (7.7, 13.3), where Task 0's s18 stalls):
  read like the gap's in root_cause.md, fixed by its finding (Task 2 review I2).
- **Gate:** gap stalls below Task 0's 74/160 (one-sided Fisher p < 0.05), no new contacts (no contact run other than
  Task 0's one, which had 1 tick; ticks and the deepest plant clearance reported), door not worse than Task 0 (59/60,
  no cell failing clearly more), beam 20/20; F2's cycle p99 within its 0.28 s cap share
  as today (a stiffer cost may slow the solver). Then the user rules the defaults (checkpoint 1).

### Slice 2: two margins and B5's judgement

- F2 plans with a larger arm and panel margin in its **collision constraint rows only**:
  `margins.arm + plan_extra_arm_m` (medium.yaml; 0.02 m to start, settled by the slice's runs). The other uses of
  `margins.arm` keep B5's 0.05 m: the speed schedule (`tight_speed_scale`), the comfort conflict test behind
  `comfort_scale` and the waiting test (problem.cpp ~240-272), so slice 3 starts from today's comfort release (my call,
  question 1). The base margin unchanged unless the runs show base-bound violations (my call).
- Today F2 publishes only `status` (`ok`, `infeasible`, `stale_reused`), and `MediumSwitch` derives a feasibility from it
  (medium_switch.cpp ~8-18). New: a plan field `feasible_b5` (the solution's collision slack measured against B5's
  margins is within `slack_feasible_m`), in `MediumPlan.msg`, the framework's plan and the run log's plan frame;
  `MediumSwitch` uses it for `medium_max_infeasible_s` when `medium_feasibility: b5` (new switch; `status` today's).
  `status` keeps its meaning at F2's planning margin.
- Compared variant (2c): `medium_max_infeasible_s` negative (already disables the check, medium_switch.cpp ~46), on
  slice 1's build, same ensembles.
- **Geometry check (diagnosis point 5), first task of the slice:** for each E3 gap cell, the room the passage leaves
  the panel and arm at 0.05 m and at 0.05 m + extra (static: the narrowest cross-section against the carried widths
  of the qualified poses). Cells without room at the planning margin are reported as geometry-bound and excluded from
  tuning (still run and reported).
- Gate: gap stalls below Task 0's count by a one-sided Fisher exact test at p < 0.05 on the 160 runs (my call for
  "clearly fewer"), no new contacts; door and beam not worse; the choice between 2a, 2c or both on these numbers.

### Slice 3 as first designed: passage seeds, a sticky passage pose, the early-turn term (superseded 2026-11-27)

Superseded by "Slice 3, revised" below (user, 2026-11-27, after the F2 analysis).

Revision 2026-11-26: the door turn is re-measured on slice 1's drivable plans first (`medium_diag.py turn`); the
candidates below only if it still misses the bar.

- **Passage onset:** the first cycle a conflict (the comfort pose below its clearance on the route, the conflict test
  behind `comfort_scale`) enters the horizon. That cycle requests a full multistart through the existing
  `full_requested_` path; with `seeds_per_cycle: 1` a new route does not do this today (planner.cpp ~394-396), so this
  is new behaviour. A cycle cut by `solve_cap_s` continues with the seeds it did not complete on the next cycles (the
  existing behaviour, planner.cpp ~623-625), so no cycle goes over the cap (my call, question 3); `fold_back` included.
- **Sticky passage pose:** the winner's homotopy at onset is kept for that passage unless another is cheaper by more
  than a passage hysteresis (new key, start 0.5) or the kept one turns infeasible at B5's margin. The passage ends when
  the conflict leaves the horizon behind the robot.
- **Early-turn term:** candidates (a) and (b) first, each a small code change behind a key, as one-cycle and
  closed-loop forks of the door runs (the diagnosis' fork tooling, new fork keys): (a) the comfort release distance
  (today the constant `kComfortAheadM` 1.5 m, problem.cpp ~251) at 3 m, with the weak `comfort` weight off inside the
  release; (b) the clearance hinge's target (today one global `clearance_target_m` 0.25) at about 0.40 m on the
  samples within the release. Then (c) if (a) and (b) miss the bar: a cost on the distance to the kept passage pose at
  the samples from `lead_s` (new key, start 3.5 s) before the first conflict sample on.
- **The measurement (`medium_diag.py turn`):** per run, the door-plane crossing time T (the first state with the base
  past the plane); the passage joint = the joint with the largest executed change between T - 10 s and T; the executed
  half-turn time = T minus the first time that joint passes half its change. For each F2 plan made 5, 4, 3, 2, 1 s
  before T that crosses the plane: the same within the plan (its own largest-change joint, half its change from its
  first sample to its crossing sample), and its pose at the crossing against the executed one (largest joint
  difference). Baseline (the 2026-11-25 recon, these definitions): executed 1.29 s (median, 58 runs); plans 1.2-1.9 s.
- Gate: the executed half-turn ≥ about 3 s before the plane (median); door 60/60. Beam 20/20, and "`fold_back` where it
  fits" read as: beam runs that pass without a side swing (5 of 20 today) and `fold_back` winning cycles both up, not
  down (my call, question 6). The gap cells not worse than after slice 2.

### Slice 3, revised (2026-11-27): passage commitment

**Why.** The F2 analysis measured the 31 gap stalls after slice 1 as a commitment failure: in every one the panel never
turned edge-on, and every run in those cells that turned edge-on passed (Task 0: 70 of 74 failures never turned).
F2's 8 s objective has no cost-to-go. A plan that drives in with the panel face-on and ends at the brace face at
t = 8 s is feasible and cheapest; the edge-on seeds were feasible on the approach but cost 3.5-12x more. The door turn
is late for the same reason: nothing rewards turning early (executed half-turn 1.78 s before the plane on slice 1's
plans).

**3a. Passage and posture in the logs (observability first).**
- **The passage:** the route stretch where the comfort pose on the route conflicts (`free_c < 0`, the test behind
  `comfort_scale` in `schedule_speed`), the first one within the schedule's reach; its start, end and narrowest arc
  length go into the `RouteTask` and, behind the switch, the Plans header.
- **Posture class:** for each solved seed, whether its posture at the passage (the sample at the narrowest arc length,
  else its last sample) is *passable* (below). Under the switch, the class joins the homotopy label (`+pass` /
  `+blocked`) while a passage is in the horizon, so the hysteresis and the seed rows can tell edge-on from face-on
  (the side tracker reads the side part of the label only).
- **Metric (`medium_diag.py`):** per run, whether the executed posture was passable before the base reached the
  passage's narrowest point; per set, the pass rate split by that (the analysis's separation, as a tool).

**3b. Commitment.**
- **Passable:** the posture, placed at the passage's narrowest arc length, keeps at least B5's arm margin against the
  obstacle rows for some base offset and heading in a small search around the route (`mmd::passage_room`'s probe with
  a coarse grid). The base primitives are part of the check. The check must add at most about 20 ms to a cycle's p99
  (the grid and any caching are the builder's call within that).
- **Committed:** a plan whose last sample's base is within `commit_m` (new key, start 1.0 m; the analysis found passing
  and failing runs identical until about 0.8 m) before the passage start, or inside the passage.
- **Rule:** a feasible plan that ends committed with a blocked posture is not eligible while any other feasible plan
  is. A plan that crosses the whole passage inside the horizon is judged by its own collision rows as today.
- **Reconfigure first:** while a passage is within reach and the incumbent is blocked, the pose seeds are built
  hold-first (today only while the published plan waits, planner.cpp ~435), and every pose seed is tried in turn
  within the cap (the existing rule at planner.cpp ~526-532, extended to "incumbent blocked").
- **No passable plan:** the eligible plan that stops before the commit zone wins (the robot waits in front of the
  passage, the existing waiting state), and the seeds go on hold-first. Reverse motion stays out of 5B.
- The first slice 3's onset multistart and sticky pose are dropped; the ineligibility does what the sticky pose was
  for, keyed on the posture class.
- Switch `passage_commitment` (default false: logs byte-identical).

**3b, revised (2026-11-27, after Task 7's runs and review; user: the door's base fix into slice 3).** s3b: gap
148/160 (slice 1 129), beam 20/20 with 20 swing-free, door 55/60. The door's stalls are F2 *wedges*: an 8 s plan that
ends with the base skewed 0.8-1.0 rad against a DoorR4Frame post at B5's base margin (the door is a slot: posts 1.05 m
apart, wheels 0.73 m wide, base margin 0.12 m, about 4 cm a side). Every run plans wedges; a run passes when a plan
that crosses replaces the wedge with the robot at least about 0.7 m short of the door, and fails when it follows the
wedge into the mouth (all six failures, slice 1's two included). The labels made the wedges last longer: the
homotopy hysteresis compared `+pass`/`+blocked` too, so cheaper plans lost to a wedge by 0.5-2 %. Changes:
- **The class does not enter the hysteresis:** the homotopy and side hysteresis compare the label without its
  passage suffix; the class only decides eligibility.
- **A base dead end is blocked:** a committed plan whose last state has a base primitive within B5's base margin +
  0.01 m of an obstacle and a heading more than 0.3 rad off the route's at the passage's narrowest point is blocked
  (one collision pass on one state; with the arm's check, either makes it blocked).
- **Reconfigure first, for real:** a blocked incumbent gets the waiting incumbent's iteration share
  (`waiting_iterations`, the rest to the pose seeds, as while waiting); its seeds hold the base first from the next
  cycle (a same-cycle hold was built and dropped: it cost the door, the Task 7b bisection).
- **A short plan the rule chose waits** (Task 7b review I2, replacing a "no passable plan" preference that was dead
  code: a plan stopping before the commit zone is never judged, so never blocked): an unjudged plan that does not
  move, chosen by the rule over a cheaper feasible blocked plan, counts as waiting, so the reconfigure help starts (not
  a judged plan: Task 7c review I1; a judged blocked winner already gets the reconfigure help through the blocked
  incumbent). The Task 7 review's "no passable plan" case (every feasible plan blocked: a blocked plan, the cheapest
  or the one the hysteresis keeps, drives in) stays open.
- Tests on posts 1.05 m apart (a skewed end at the post blocked, an aligned crossing plan not; a mutant without the
  heading condition fails), the hysteresis on the bare label (a cheaper crossing `comfort` plan replaces a
  `comfort+pass` incumbent), the hold flag per seed, the eligible filter with an incumbent; `medium_diag`: the robot's
  progress when the last wedge is replaced. Then the six failing door seeds as single runs, then all three ensembles
  (`variant s3b2`), gated as below.
- If B5-side failures remain (west s6 since Task 7c: B5 turns the base away at the mouth while F2's plan crosses), a
  lead term on the base's heading and offset to the passage axis over the last metre, with 3c's machinery.

**3c. Early turn (only if 3b leaves the door's half-turn below about 3 s).** Candidate (c) of the first slice 3,
retargeted: a cost on the distance to the passable posture (the winning passable plan's posture at the passage, kept
for that passage) on the samples from `lead_s` (start 3.5 s) before the passage's first sample on. Candidate (a), the
comfort release at 3 m, only as a compared variant; (b), the larger clearance target, dropped.

**Gate (checkpoint 3).**
- Gap: all eight cells, fewer stalls than slice 1's 31/160 (one-sided Fisher p < 0.05), per cell reported; the
  posture metric shows the stalls that remain.
- Door: the executed half-turn about 3 s or more before the plane (median); the R4 door goal reached 58/60 or better
  (the base fix is in slice 3 since 2026-11-27). The goal scripts' first goals (the hallway stop) are reported apart
  (user 2026-11-27): they fail by arriving 16-19 cm beside the goal line after a turn-around (B5's tolerance 0.15 m;
  6 of slice 1's 20 r4_from_east arrivals were already 0.13-0.15 m off). The switch causes them (Task 7b review I3:
  60/60 in every slice 1 set, 54-59/60 with the switch on; the loop passes R5's door mouth, a passage for some 30 s);
  the arrival line-up after slice 3 is measured with the switch on.
- Beam: 20/20; swing-free passes and `fold_back` winning cycles not down.
- No new contact run; F2's cycle p99 within `solve_cap_s`; the 5 Hz door smoke run.
- Ensembles at the session's iteration budget 30 (the measured stand-in).

**Next after this slice (user 2026-11-27):** the arrival line-up (the base onto the route line over the last metre
before a goal, e.g. the route-following pull ramped up as the goal position's) with the constant-deceleration goal
taper, measured on its own.

**Out of this slice, recorded:** reverse motion; plans riding the margin (B5 keeps no extra).

### Slice 3, the passage side (Task 11, user 2026-11-28, after an independent arm-turn analysis)

**Why.** The arm-turn analysis (docs/reviews/phase5b-fixes/arm-turn-analysis.md, not tracked) pooled the seven door
variant sets: the R4 door goal does not follow how early the arm turns (no large pan: early 80/93, late 230/259) but
the posture it turns to: a pan to the outside of the base's turn reaches 13/31, to the inside 20/21 (p < 0.0001). The
outside pan makes F2's own plan cut the corner (the base 0.30-0.53 rad off the door axis at y 13.2); B5 follows F2's
heading within 0.004-0.017 rad. Without a large pan the weak-pull-off runs reach R4 79/84 with half-turns of 2.8-5.8 s.

**The bar, changed (user 2026-11-28).** The door's half-turn bar is a distance, not a time (a time rewards creeping):
the executed half-turn done with the base at least 0.7 m (of the base's path) before the door plane, i.e. before the
passage starts (median); c7d: about 0.58 m. The R4 door goal 58/60 or better stays.

**Steps** (each measured on the door set before the next):
1. **The inside side seed only:** at a passage, of the side pose seeds (`vertical_carry`, `vertical_carry_right`) only
   the one on the inside of the route's turn at the passage is offered; tested with the weak comfort pull off
   (`weights.comfort` 0) and on (today).
2. **Named edge-on poses:** the posture the robot already passes R4 with (median q 0.34, 0.92, -1.31, 0.92, 1.63, 0.04)
   and its mirror as qualified poses and seeds (the inside one at a passage).
3. **A fixed lead target:** the lead term (off today) pointed at that pose instead of the first passable plan's.
Switches keep today's behaviour off (logs byte-identical). The gate: the door bar above, the R4 door goal 58/60 or
better, gap, beam and hallway goals not worse, no new contact run; then the user rules on the defaults.

### The arrival step (Task 10, approved by the user 2026-11-28)

**Why.** The hallway first goal fails when the robot reaches the route's end 0.16-0.19 m beside the goal line after a
turn-around: F2's plans end there too (they cannot close a purely sideways offset going forward only), B5's tolerance is
0.15 m. Separately, arrivals are about 1.25x slower since slice 1: F2's reference speed near the goal falls linearly
with the distance (0.24 d), an exponential approach that B5 now follows in time.

**Part 1, line-up:** F2's contour weight ramps from `weights.contour` up to `weights.goal_contour` over the last
`kProgressTaperM` (1 m) before the goal, as the goal position's ramp (`goal_approach`); `goal_contour` 0 = off (today).
B5 unchanged (it follows F2's plan by time).

**Part 2, steady braking:** `goal_taper: linear | decel` in F2 (`target_speed`) and B5 (`progress_speed_at`'s cap):
`decel` = min(v_nom, sqrt(2 a d)) with the breakaway floor, `a` the envelope's deceleration times a key's share;
`linear` = today.

**Measured** each part alone and together, with passage commitment on (the default): the door set first (the hallway
goal), then gap and beam. **Gate:** the hallway first goal 59/60 or better (today 56/60), the full goal scripts at 2.5
and at 5 Hz (the 5 Hz smoke's miss stopped 0.22 m past and 0.17 m beside the goal: both kinds of arrival), the R4 door
goal, gap and beam not worse, no new contact run; with Part 2 the last metre faster than slice 3's 8.1 s. **Out:** reverse motion, a
correction after arrival.

### Slice 3, the passage clearance (Task 12, user 2026-11-28, after the viewer sessions)

**Why.** The user's viewer sessions and the 60 `c7d` door runs (experiment_runs/viewer-2026-11-28/first_pass.py):
- **F2 has a passing plan early and loses it.** A passable plan first wins at a median 2.80 m before R4's door. The
  winner is passable for good only from 0.55 m (12 of 59 runs never), which is the late half-turn. 146 passable winners
  were lost the next cycle, in 54 of 59 runs:
  - 127 times the warm-started `previous` re-optimized back to a blocked (carry) end posture;
  - 19 times it went infeasible;
  - 74 times the winning seed was not retried (2-3 of 6 pose seeds per cycle).
  A feasible passable plan never lost to a blocked one: the commitment rule holds, the loss is upstream.
- **The passing posture skims the frame.** It is the cheapest blend, e.g. door B: pan 0.5, wrist_1 0.9, wrist_2 1.6,
  with the panel 0.58 m across the door. With the base centred it clears the jamb by 0.059 m (executed 0.063 m, no
  contact); `vertical_carry` clears it by 0.28 m.
- **Clearance barely enters the choice.** Over 634 cycles where a passable `vertical_carry` plan lost to a passable
  winner, it cost more in comfort (median +0.089, q3 +0.42) and smooth (+0.039); the clearance term was even (median
  0). The hinge counts only while the door is inside the plan, and only on each sample's closest row, while the comfort
  pull is paid over the whole plan.

**Design** (each part a switch; off keeps the logs byte-identical):
1. **The passage clearance term** (`weights.passage_clearance`, 0 = off; `passage.clearance_m`), as built (Task 12
   rulings, 2026-11-28):
   - **What it prices:** with passage commitment on and a passage ahead or around the robot, the hinge
     `0.5 w dt max(0, clearance_m - d)^2` summed over the states that pass the passage, each by its time `dt`.
   - **Which states:**
     - the plan's own samples within the passage, faded in and out over 0.2 m beyond its ends;
     - beyond the plan's end, its last posture placed on the route at the passable check's arc lengths, each weighted
       by the time the seeds' speed takes over the part of its stretch the plan does not reach.
     The panel binds well past the narrowest point: the blend comes closest 0.26-0.4 m beyond the door line, as its
     rear passes the post. A single minimum had slopes that jumped between samples, and whole stretches appearing or
     vanishing made the cost jump; the weights avoid both.
   - **d:** the least distance of that state's arm and panel rows (not the base's) to the obstacles. The placed posture
     sits at the route's own pose; an offset search per point would cost about 25 times the rows.
   - **Where it acts:** in the QP through each state (the placed posture through the last sample's joints only), and in
     the merit and the cost terms (`passage_clearance`, only when on).
   - **It is soft.** The passable filter stays at B5's margins: a posture that passes only within the target still
     passes, at a cost. Where no posture reaches the target (cluttered hallways and odd passages that need a tilt,
     the user's concern), the cheapest passing one still wins.
2. **Retry the passing seed** (`passage.retry_passable_seed`): the pose seed whose plan last won passable for the passage
   ahead is among the next cycles' seeds until that passage is behind. It is carried through `previous`, which keeps
   its plan's origin seed, and comes on top of the rotation (at most one more solve per cycle).
3. **A lower carry pull** (the user): `weights.comfort_free` 1.0 instead of 5.0, as a variant on top of the better of
   1 and 2. Earlier results: both pulls off turned the arm at 4.1 s but reached R4 only 47/60; `comfort_free` 0.5 and
   2 switched side at `gate_right_swing`, so that cell joins this variant's check.

4. **A per-passage target** (user 2026-11-28, option A, after `t12_w0`'s gap and beam results).
   - **Why:** an absolute 0.15 m target sits above what tight passages allow (E3's gaps), and there the term dominated
     the merit.
   - **What:** each cycle, with the term on and a passage, the planner takes the best room over the passage of the
     comfort pose and the pose seeds offered (`MediumProblem::passage_room`: each placed on the route over the whole
     passage, as the term places a last posture). The target is the smaller of `clearance_m` and that room
     (`RouteTask::passage_target_m`; logged as the Plans header's `passage_target` only when the term is on). The best
     posture the passage allows then pays nothing.
   - **Expected targets:** R4's door keeps 0.15 m (upright 0.18 m); E3's gaps drop to about 0.055 / 0.025 / -0.005 /
     -0.035 m (upright on the route); the 1.23 m beam keeps 0.15 m (`level_extension` 0.365 m).
   - **Lidar passages** (perception approach A): the room is computed against whatever boxes are in F2's world, so the
     same code applies, recomputed every cycle as more of a passage is seen.

**Variants** (door set first, 60 runs each):
- `t12_retry`: 2 only;
- `t12_c10`: 1 at 0.10 m, plus 2;
- `t12_c15`: 1 at 0.15 m, plus 2;
- `t12_cf1`: the better of `t12_c10` and `t12_c15`, plus `comfort_free` 1.0.
The weight starts at 200: the blend's pass through a 1.05 m door then costs about 2.5 at a 0.15 m target and 0.4 at
0.10 m, against the upright plans' comfort excess (median 0.09, q3 0.42).
The chosen one then runs on gap and beam.

**Measured:**
- the door bar (the executed half-turn done at least 0.7 m before the door plane, median);
- the R4 door goal (58/60 or better) and the hallway first goal;
- where the winner becomes passable for good, and how many passable winners were lost;
- the panel's clearance to the frame and its width across the door at the crossing;
- gap and beam not worse, no new contact run, F2's cycle p99 within `solve_cap_s`.
Then the user rules on the defaults.

**Out:** the base's approach heading (future work, unless this shows it is what still blocks the bar). The goal
refusal for the 0.90 m core doors is not fixed (user 2026-11-28: they avoid those two doors).

## Constraints

- Ownership: the ROS-free framework (`mobile_manipulator_medium`, `mobile_manipulator_mpc`, `mobile_manipulator_campaign`)
  and the interfaces' plan messages; C++ for runtime code, tools in Python; the plant is the test bed (realistic mode,
  lattice routes, as the diagnosis).
- Each behaviour change behind a switch whose old value keeps the run logs byte-identical (`log_fingerprint` against
  Task 0's reference logs): new log fields (`feasible_b5`, sample times) are written only when their switch is on (my
  call, question 7). Defaults move only after a slice's gate passes. The 2.5 Hz Mac profile; the 5 Hz profile keeps
  working.
- One commit per fix, TDD for code, a subagent review per task, the user's review prompt per task (git-ignored
  docs/reviews); problem/cause/resolution tables, a roadmap decision entry per slice, one ADR for the hand-over
  contract (time-indexed speed with its cap, two margins); builds and plant runs in the dev container as in the
  diagnosis (Unity not needed); caffeinate long ensembles; never overlap timed runs with Play.

## My calls (the user can override)

- Task 0 reruns today's baseline on 8a12cd2; three slices in order, each a checkpoint for the user before the next.
- Slice 1 (revised): skid 5000 to start; a hard lateral row only if the weight is not enough; the contacts and the
  final approach each diagnosed on one replay before their fix; the time index kept, off.
- Slice 2: the larger margin in F2's collision rows only; `plan_extra_arm_m` 0.02 m to start; the base margin unchanged;
  "clearly fewer" = one-sided Fisher exact p < 0.05.
- Slice 3: the onset multistart through the existing capped path, spread over cycles; passage hysteresis 0.5;
  `lead_s` 3.5 s; the `fold_back` reading of the beam gate; the geometry check static.
- Logs byte-identical under the old switch values.

## Left to the builder

The sample-time plumbing in the planner, test fixtures, the fork keys' names, how `feasible_b5` is computed from the
existing slack rows, the ensemble scripts' layout.
