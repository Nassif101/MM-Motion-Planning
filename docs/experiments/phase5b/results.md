# Phase 5B fixes: results

Spec: [2026-11-25-phase5b-fixes-design.md](../../superpowers/specs/2026-11-25-phase5b-fixes-design.md).
Plan: [2026-11-25-phase5b-fixes.md](../../superpowers/plans/2026-11-25-phase5b-fixes.md).

All runs: MuJoCo plant, realistic mode, F2, seeds 1-20, `--prediction --seed-detail`, the gap cells on their scenario
routes (tag m050), door and beam on lattice routes (`ensembles.sh`). Summaries with
`python3 tools/plant/medium_diag.py sets --root experiment_runs/phase5b/NAME [--against ...]`; the door turn with
`medium_diag.py turn` (definitions in the spec, Slice 3 "The measurement").

## Task 0: today's numbers (main 8a12cd2, 2026-11-25)

Runs: `caffeinate -i bash docs/experiments/phase5b/ensembles.sh baseline base_8a12cd2`, 240 runs, all completed, no
host sleep in the window; data `experiment_runs/phase5b/base_8a12cd2/{gap,door,beam}`. Reference logs
(`reference_logs.json`): the three runs equal the diagnosis's byte for byte (the route-refusal retry changes no run
without a refusal).

| Set | Runs | Reached | Failures by class | Contact runs | Other |
|---|---|---|---|---|---|
| Gap (E3's 8 cells) | 160 | 86 | 74: `infeasible_b5_fallback` 34, `infeasible_gate_hold` 17, `ok_plan_b5_creep` 21, `timeout_moving` 2 | 1 (1 tick, `e3_gap_turn_4` s2, failed) | |
| Door (R4 from the hallway) | 60 | 59 | 1: `ok_plan_b5_creep` (`r4_from_east` s18, the diagnosis's standstill run) | 0 | half-turn 1.30 s before the plane (median, 59 crossings) |
| Beam (1.23 m) | 20 | 20 | - | 0 | 5 passes without a side swing; `fold_back` won 31 cycles |

- **The gap cells repeat the diagnosis's baseline run for run** (160 of 160 equal in reached, time, clearance,
  infeasible cycles and end status): the 74 of 160 stalls stay the gap gate's reference. The one contact was in the
  diagnosis's baseline as well.
- **The door now fails once in 60** (was 10 in 60 on the diagnosis's build: `fewer_stalls_p` 0.004), the remaining
  failure the speed standstill; the route-refusal retry removed the 9 route refusals.
- **The door turn** (executed half-turn before the plane): 1.30 s median here, 1.29 s on the diagnosis's door runs
  (58 crossings). Per plan on the diagnosis's runs: 1.90 / 1.80 / 1.60 / 1.20 / 0.60 s for the plans made 5 / 4 / 3 /
  2 / 1 s before the crossing; their crossing pose within 0.2 rad of the executed one in 1 of 51, 4 of 53, 8 of 56,
  40 of 57, 57 of 57.

The gates of slices 1-3 compare against this table.

### Problems and resolutions (Task 0)

| Problem | Cause | Resolution |
|---|---|---|
| A door run counted reached with an earlier goal failed (review I1) | `reached` reads the last goal only on goal scripts | `set_summary` uses `script_success` (every goal reached or superseded) |
| A run without a passage turn read as an early turn (review I2) | the half time of a flat or out-and-back joint falls at the window's start | no half time below a 0.2 rad net change, executed or planned |
| One old plan filled several plan leads (review M1) | the "last plan before the lead" had no age limit | a plan more than 1 s older than its lead is not read for it |
| Infeasible cycles counted as `fold_back` wins or side swings (review M3) | `beam_swing` read every plan | ok plans only |
| `ensembles.sh` edited while the baseline ran it | a review fix (reject unknown `SETS`) applied mid-run; bash reads a script as it runs | restored byte-identical within a minute (still in the gap set; the gap runs equal the diagnosis's, so unaffected), the fix applied after the run |

## Task 2: the first slice 1 (B5 reads F2's speed by plan time) and why it was replaced (2026-11-26)

Built on the branch (226de01..ef89494, all behind switches still off: `medium_speed_index: arc`, `skid` 50): the
time index with sample times (Task 1, review-fixed in 72b45ab), a breakaway floor (fff0cec), fork keys
`b5_medium_speed_index` and `skid`, `fork_replay.py --mode speed|skid` and `speed-report`, per-cell regressions in
`medium_diag.py sets`. The cause these attempts led to is in [root_cause.md](root_cause.md).

**Forks at the diagnosis's 18 gap standstills and the door run (r4_from_east s18), from their stop, closed loop**
(`experiment_runs/phase5b/forks_speed`, `forks_speed2`, `forks_skid`):

| Setting at the stop | Reached | Moving (> 0.1 m in 5 s) | Contact runs |
|---|---:|---:|---:|
| control (`arc`) | 0/19 | 0 | 0 |
| time index, lift capped at the breakaway | 10/19 | 3 | 0 |
| time index, breakaway floor | 9/19 | 1 | 0 |
| floor + skid 500 | 11/19 | 14 | 0 |
| floor + skid 5000 | 15/19 | 14 | 0 |

The door run failed under every setting.

**Ensembles (240 runs each):**

| Variant | Gap reached | Gap standstills | Gap infeasible stalls | Gap contact runs | Door | Beam |
|---|---:|---:|---:|---:|---:|---:|
| Task 0 (8a12cd2) | 86/160 | 21 | 51 | 1 (1 tick) | 59/60 | 20/20 |
| `s1_time` (time index + floor) | 96/160 | 1 | 62 | 1 (10 ticks) | 58/60 | 20/20 |
| `s1_skid_only` (skid 5000) | 112/160 | 3 | 42 | 2 (654 ticks) | 53/60 | 19/20 |
| `s1_skid5000` (both) | 114/160 | 0 | 45 | 3 (3109 ticks) | 54/60 | 19/20 |

The other gap stall classes: `s1_time` 1 `other_stall`, `s1_skid_only` 3, `s1_skid5000` 1 (Task 0: 2 `timeout_moving`).
Gap stalls against Task 0 (one-sided Fisher): `s1_time` p 0.15, `s1_skid_only` 0.002, `s1_skid5000` 0.0009. With
skid 5000 `r4_from_west` fails 5 of 20 (a cell regression, p < 0.05): the hallway goal missed 0.15-0.23 m sideways.

### Problems and resolutions (Task 2)

| Problem | Cause | Resolution |
|---|---|---|
| The time index got 10 of 19 standstills moving, not the door run | the lift stopped at F2's slow speed from rest, below the breakaway | a breakaway floor (user's option 1): no better (9 of 19) |
| With the floor the bases crept 5-9 cm in 5 s | F2's fresh plans slide the base sideways (0.6-1.6 rad off its heading in 17 of 19); B5 scales its speed by cos(heading error) | the root-cause pass (user: "it doesn't seem we have a good grasp on the real issue"): root_cause.md |
| F2 plans sideways slides at passages | F2 plans the base as nearly holonomic (contour 0.5, skid 50) and resolves a passage only in its last 0.5 m, where a slide is its cheapest term | slice 1 revised (user, 2026-11-26): no sideways motion in F2 (Tasks 2a-2c) |
| Skid 5000 brings 2 gap contact runs | a base turn sweeps the panel into a brace after B5 leaves the infeasible fallback | Task 2a |
| Skid 5000: 5 hallway goals missed 0.15-0.23 m sideways | a sideways residual after the overshoot and turnaround that F2 cannot remove without sliding | Task 2b |
| `ForkB5SpeedIndexReachesTheStepper` failed after the floor | the floor moved its replay 0.094 m, under the test's 0.1 m bar; the campaign suite was not run after that commit | the bar set to the floor's (ef89494); every suite run after each commit since |

## Task 2a: B5 follows F2's plan by time (2026-11-26)

**The contacts' cause** (replays `experiment_runs/phase5b/t2a`, `--diagnostics --row-trace`, both contacts reproduced):
B5's arc-length reading of F2's turn on the spot. With skid 5000 F2 turns the base 0.6 rad and swings the arm 0.8-1.0
rad over ~4 s within 1-7 cm of arc; B5 reads the turn's end once the base creeps a few cm and the later driving speed
past it, drives and swings at once (q0 0.75 to 0.22 rad in 1 s), the panel crosses the gap and the arm's stopping
distance carries it into the far brace. User: B5 follows F2's plan by time (`medium_speed_index: trajectory`, F2's
`sample_dt`; spec "Slice 1, revised").

**Whole runs** (`experiment_runs/phase5b/t2a_seeds`; `b5_trajectory.yaml` + `medium_skid5000_dt.yaml`): the 18 gap
standstill seeds and the 9 door seeds of Task 2b (r4_from_west 7, 8, 11, 17, 18; r4_from_east 1, 5, 16, 18):

| Runs | Task 0 | skid 5000 alone | skid 5000 + trajectory |
|---|---:|---:|---:|
| 18 gap standstill seeds | 0 | 15 | 18 |
| 9 door seeds | 8 | 2 | 9 |
| Contact runs | 0 | 0 | 0 |

The two contact seeds of `s1_skid_only` (e3_gap_turn_3 s15, e3_gap_turn_4 s14): no contact (B5's min clearance
0.047 m; the plant's for turn_4 s14 0.040 m); turn_3 s15 reaches (failed in Task 0), turn_4 s14 fails without contact
(as in Task 0). The hallway misses and the door standstills under skid 5000 are resolved by the same change on all 9
seeds; that they were the same arc reading is inferred from the fix, not diagnosed run by run: Task 2b's candidates
are not needed on these seeds (the gate's ensembles decide). The cost: on the 15 gap seeds reached with skid alone, the
runs take 1.28x as long (median; the base enters the goal tolerance at 0.03 m/s instead of 0.06; Task 2a review I1).

### Problems and resolutions (Task 2a)

| Problem | Cause | Resolution |
|---|---|---|
| Skid 5000: 2 gap contact runs | B5 read F2's turn on the spot by arc: 4 s of turn and arm swing compressed into ~1 s | B5 follows the plan by time (`trajectory`), F2 samples by time (`sample_dt` 0.2) |
| Skid 5000: 5 hallway misses, door standstills | the same arc reading | resolved on all 9 seeds by the same change |
| A planned arm motion or turn without base travel had no samples in time | F2 sampled by arc and yaw only | `sample_dt` (0 off) |

## Task 2c: slice 1 gate (drivable F2 plans, B5 follows them by time; 2026-11-26)

Runs: `ensembles.sh variant s1_traj --b5-config docs/experiments/phase5b/b5_trajectory.yaml --medium-config
docs/experiments/phase5b/medium_skid5000_dt.yaml` (a82e42c: trajectory index, skid 5000, sample_dt 0.2), 240 runs,
17:02-17:28, no host sleep, no Unity.

| Set | Task 0 | `s1_traj` | Gate |
|---|---|---|---|
| Gap | 86/160 reached, 74 stalls (21 standstills, 51 infeasible, 2 timeouts), 1 contact run (1 tick) | **129/160**, 31 stalls (all infeasible: 25 B5 fallback, 6 gate hold), **0 contact runs**; one-sided Fisher p < 0.0001; no cell failing more | passed |
| Door | 59/60 (r4_from_east s18 standstill) | **58/60** (r4_from_east s2 and s7: `infeasible_gate_hold` at the door mouth, about (7.8, 13.4), after reaching the hallway; s18 passes); no cell failing more (p 0.88 against "fewer"); half-turn 1.78 s before the plane (1.30) | one run short of the bar's "not worse than 59/60": for the user |
| Beam | 20/20, 5 swing-free passes, 31 `fold_back` wins | **20/20**, 14 swing-free, 18 `fold_back` wins | passed |
| F2 cycle p99 | gap 0.138 s, door 0.141 s, beam 0.109 s | gap 0.119 s, door 0.128 s, beam 0.099 s | passed (within the 0.28 s cap) |
| Time to goal (runs reached in both) | - | median ratio gap 1.23 (78 runs), door 1.25 (57), beam 1.23 (20); the last metre 5.4 s to 8.1 s (gap and beam) | reported (Task 2a review I1) |

- **No standstill is left anywhere** (0 `ok_plan_b5_creep` in 240 runs, 22 in Task 0), and no contact (Task 0's one
  contact run passes cleanly). The gap's remaining 31 stalls are all infeasible plans: slice 2's margin hand-over.
- The two door failures are the same class at the door mouth (B5's slack gate holds on F2's plan there), new against
  Task 0's pass on those seeds; one fewer run than the bar. Slice 2 targets exactly this hand-over.
- The slowdown is mostly the final approach: B5 now follows F2's own speed into the goal (F2's taper) instead of its
  own taper and breakaway floor.

**Checkpoint 1 (user, 2026-11-26): the defaults moved.** `wholebody_mpc.yaml` `medium_speed_index: trajectory`; F2's
three profiles (`medium.yaml`, `medium_5hz.yaml`, `medium_4joint.yaml`) skid 5000 and `sample_dt` 0.2. The reference
logs are regenerated under them (`experiment_runs/phase5b/reference_slice1`, `reference_logs.json`); the slower
arrival (1.23-1.25x) accepted for now. Experiment configs from before slice 1 (full copies without `sample_dt`) are
refused by the session's pairing check under the new B5 default: rerun them with an arc B5 variant.

## Task 3: slice 2's geometry check (2026-11-26; corrected after its review)

`medium_bench geometry --scenario CELL` (`mmd::passage_room`: the planner's collision model, no margin; per qualified
pose the base swept along the cell's route through its obstacles' span +- 0.6 m, sideways +- 0.25 m (refined to 1 mm)
and heading +- 0.3 rad (0.05 rad steps) searched at each step; the room is the narrowest point's best clearance;
`experiment_runs/phase5b/geometry`, the first run before the review's fixes in `geometry_fb9262b`):

| Gap width | Cells | `vertical_carry` (and `_right`) | Every other qualified pose | Slice 1 reached (`s1_traj`) | Task 0 |
|---|---|---:|---|---|---|
| 0.60 m | straight_1, turn_1 | 0.146 m | collides | 20/20, 20/20 | 17, 17 |
| 0.54 m | straight_2, turn_2 | 0.116 m | collides | 20/20, 20/20 | 17, 9 |
| 0.48 m | straight_3, turn_3 | 0.086 m | collides | 15/20, 20/20 | 13, 8 |
| 0.42 m | straight_4, turn_4 | 0.056 m | collides | 6/20, 8/20 | 2, 3 |

- Only the edge-on panel (`vertical_carry`) passes any of the gaps. Its room is half the gap's excess (0.03 m less
  per 0.06 m narrower). It is bound by the upper arm against a brace, the base 0.095 m sideways and 0.05 rad off the
  route to centre the arm, never by the base or a site box. Every other pose collides (negative values are
  penetration depths that saturate, not rooms).
- The search picks the best offsets at each step on its own, so a room is an upper bound for the fixed pose. The
  heading grid can still miss a millimetre or so (a hand estimate from the URDF gives 0.1475 m for 0.60 m).
- **The 0.42 m cells have about 6 mm over B5's 0.05 m** with the best qualified pose. F2 optimizes the joints and may
  find a little more between the qualified poses. The review bounds that at about 0.06 m: the floor rows keep the
  panel, and so wrist_1, at brace height. At slice 2's starting extra (0.05 + 0.02 = 0.07 m) no pose clears the
  planning margin there. The 0.48 m cells keep 0.016 m over 0.07 m. (An earlier note that F2 kept >= 0.07 m in a 0.42 m
  gap in a planner test is withdrawn: that test's plans most likely stop before the gap, Task 4 review I2.)
- By the user's ruling (2026-11-26, option a), Task 5 gates on the six cells with room and reports the 0.42 m cells
  apart.
- All 31 remaining gap stalls after slice 1 are in the three tightest cells (straight_4 14, turn_4 12, straight_3 5).


## Task 5: slice 2 runs (2026-11-26)

`ensembles.sh variant s2a --medium-config medium_extra002.yaml --b5-config b5_s2a.yaml` (F2 plans its arm's collision
rows at 0.05 + 0.02 m, B5 judges a plan by `feasible_b5`) and `variant s2c --b5-config b5_s2c.yaml` (no extra; B5's
infeasible limit off, `medium_max_infeasible_s: -1`), both on slice 1's defaults; 240 runs each.

| Set | Slice 1 (`s1_traj`) | s2a | s2c |
|---|---|---|---|
| Gap, six cells with room (0.60/0.54/0.48 m) | 115/120 | 99/120 (worse, p = 0.0007) | 115/120 (p = 0.63) |
| Gap, 0.42 m cells (straight_4, turn_4) | 6/20, 8/20 | 1/20, 2/20 | 7/20, 7/20 |
| Gap stalls by class | 25 infeasible_b5_fallback, 6 infeasible_gate_hold | 38 ok_plan_b5_held, 15 infeasible_gate_hold, 3 ok_plan_b5_creep, 2 other | 29 infeasible_gate_hold, 2 other |
| Door | 58/60 | 58/60 | 58/60 |
| Beam | 20/20 | 20/20 | 20/20 |
| Contact runs (all sets) | 0 | 0 | 0 |

(Fisher one-sided on reached/stalled of the 120 runs in the cells with room, against slice 1.)

- **s2a is worse in the cells with room**, the 0.54 m cells included (33/40 against 40/40, 0.116 m of room). With the
  extra, F2 calls 12-16% of its cycles infeasible in the 0.54 m cells (slice 1: 1%); B5 follows those plans (100+
  cycles per stalled run, `infeasible_followed`) and then holds.
- **s2c changes nothing**: the same 115/120 and 14/40. Slice 1's infeasible_b5_fallback stalls become
  infeasible_gate_hold: without the limit B5 keeps following, and its own gate holds where it used to fall back. The
  2 s limit was not what stopped those runs.
- The remaining gap stalls come from F2 going infeasible at B5's own 0.05 m in the tightest cells (0.48 m: 0.086 m of
  room; 0.42 m: 0.056 m), not from the hand-over between F2 and B5.
- The plan's extra-0.01 set (Step 1) was not run: s2a's stalls are B5 holds, not F2 infeasible at 0.07 m, and 0.02
  hurt cells with ample room (checkpoint 2).

### Checkpoint 2 (user 2026-11-27: "go with A")

Slice 1's defaults stay; neither s2a nor s2c becomes a default. The planning extra, `feasible_b5` and
`medium_feasibility: b5` remain in the code, off. Next: slice 3 (the door turn), re-measured on slice 1's plans first.
[ADR 0021](../../adr/0021-medium-b5-hand-over.md) records the contract.

### Problems and resolutions (slice 2)

| Problem | Cause | Resolution |
|---|---|---|
| 31 gap stalls after slice 1 (all in the 0.48 m and 0.42 m cells) | F2 infeasible at B5's 0.05 m in the tightest gaps; B5 then holds or falls back | open: not a hand-over effect (s2c changed nothing); F2's tight-passage infeasibility is a later fix |
| A planning buffer (F2 at 0.07 m) | F2 flags plans infeasible even with room; B5 follows them and holds | rejected (s2a worse, p = 0.0007); kept in the code, off |
| The geometry check's turn span ran past the braces | a NaN hint projected onto the segments' infinite lines | `project_range` over the whole route (Task 3 review I1) |


## F2 analysis and the iteration budget (2026-11-27)

An independent analysis (Opus, max effort, 14 single runs; docs/reviews/phase5b-fixes/f2-analysis.md, not tracked)
found that the 31 gap stalls after slice 1 are a posture-commitment failure. In every stall the panel never turned
edge-on, and every run in those cells that turned edge-on passed (Task 0: 70 of 74 failures never turned). F2's 8 s
objective has no cost-to-go: driving in with the panel face-on and parking at the brace is feasible and cheapest, while
the edge-on seeds were feasible on the approach but cost 3.5-12x more. Every plant run caps F2 at 30 SCP iterations per
cycle (`SessionConfig::iteration_budget`), and single runs at 90 passed 5 of 6 failing seeds. The geometry check
measured `vertical_carry`, not F2's own tilted edge-on posture, so "geometry-bound" is not established. Both door
failures are the base against the frame post, not the panel.

The budget on slice 1's defaults (`ensembles.sh variant s1_b90|s1_b60 --iteration-budget N`, 240 runs each):

| Set | Budget 30 (`s1_traj`) | 60 (`s1_b60`) | 90 (`s1_b90`) |
|---|---|---|---|
| Gap, all | 129/160 | 133/160 (p = 0.33) | 138/160 (p = 0.11) |
| Gap, cells with room | 115/120 | 118/120 | 119/120 |
| 0.42 m cells (straight_4, turn_4) | 6, 8 | 7, 8 | 8, 11 |
| Door | 58/60 | 58/60 | 54/60 (p = 0.14; 3 `ok_plan_b5_creep` at r4_from_c1) |
| Beam | 20/20 | 20/20 | 20/20 |
| Contact runs | 0 | 0 | 0 |
| F2 cycle p99 / max (gap; 0.28 s cap; parallel runs) | 119 / 200 ms | 214 / 275 ms | 275 / 369 ms (0.8 % over the cap) |

(Fisher one-sided, better than budget 30.) The budget helps a little and is not significant on 160 runs; 90 is at the
cap on the Mac and the door is no better. The single-run rescues do not carry over to the ensembles: more search does
not change which plan is cheapest. The budget stays at 30.

## Task 7: slice 3b, passage commitment (2026-11-27)

`ensembles.sh variant s3b --medium-config docs/experiments/phase5b/medium_s3b.yaml` (`passage.commitment: true`: the
passage, the posture classes, the commitment rule), 240 runs, against slice 1 (`s1_traj`):

| Set | Slice 1 | s3b |
|---|---|---|
| Gap, all eight cells | 129/160 | **148/160** (one-sided Fisher p = 0.0014) |
| Gap per cell (straight 1-4, turn 1-4) | 20 20 15 6, 20 20 20 8 | 20 20 20 11, 20 20 20 17 |
| Gap stalls by class | 25 infeasible_b5_fallback, 6 infeasible_gate_hold | 10 infeasible_b5_fallback, 2 infeasible_gate_hold |
| Gap by the posture the robot went in with | (not recorded) | passable 145/145 reached, blocked 3/15 |
| Door | 58/60 | 55/60 (one-sided Fisher p = 0.22 worse; below the gate's 58/60) |
| Door half-turn before the plane (median) | 1.78 s | 2.31 s |
| Beam | 20/20, 14 swing-free, 18 fold_back wins | 20/20, 20 swing-free, 29 fold_back wins |
| Contact runs (all sets) | 0 | 0 |
| F2 cycle p99 / max (gap) | 119 / 200 ms | 109 / 143 ms |

- **The gap is the commitment failure, fixed:** every run whose plan went in with a passable posture reached the goal.
  The 12 left are in the 0.42 m cells (straight_4 9, turn_4 3); 12 of the 15 that went in blocked stalled.
- **The door:** slice 1's two failures (r4_from_east s2, s7) pass. Four new ones stop at the same place, the door
  mouth at about (7.8, 13.4): r4_from_c1 s11, r4_from_east s19, r4_from_west s18, s20. In each the binding body is the
  base (`base_link` or a wheel) against a `DoorR4Frame` post, with the robot 0.6-0.9 rad off the door axis: the
  base-at-the-post failure the spec then kept out of slice 3 (4 against 2 is not significant, p = 0.34). The Task 7
  review traced it to F2 *wedges* (plans ending with the base skewed against a post) that the label hysteresis kept
  alive; the fix is Task 7b (spec "3b, revised", the door's base fix pulled into slice 3 by the user). The fifth, r4_from_east s3, timed out on
  its first goal (the hallway stop) at 150 s and then reached R4.
- **The door turn** moved earlier (1.78 to 2.31 s) but is below about 3 s: Task 8 (3c, the lead term) applies.
- With the switch on, the labels also enter F2's homotopy hysteresis (Task 6 review), so the rule is not the only
  change in these runs.

### Problems and resolutions (slice 3a-b)

| Problem | Cause | Resolution |
|---|---|---|
| 31 gap stalls after slice 1 | F2 drove in face-on: the 8 s plan into the brace face was feasible and cheapest (no cost-to-go) | a plan ending committed with a blocked posture is not eligible; reconfigure first (gap 129 to 148/160) |
| The passable check called working plans blocked (beam, doors) | one posture held over the whole passage, while plans change posture inside it | judge the plan's last posture over the rest of the passage only (Task 6 review I1) |
| A strict "keeps 5 cm" called edge-on plans blocked | plans end mid-turn | blocked = misses by more than 0.10 m (measured separation) |
| Door 55/60 | the base against the frame post at the door mouth, 0.6-0.9 rad off axis | open: outside slice 3 (spec); for checkpoint 3 |

## Task 7b: slice 3b revised (2026-11-27)

`ensembles.sh variant s3b2 --medium-config docs/experiments/phase5b/medium_s3b.yaml` on Task 7b's build (the class out of
the hysteresis, the base wedge blocked, a blocked incumbent with the waiting share and hold-first seeds, a plan
stopping before the zone preferred when none passes):

| Set | Slice 1 | s3b | s3b2 |
|---|---|---|---|
| Gap | 129/160 | 148/160 | **154/160** (better than slice 1, p < 0.0001) |
| Gap per cell (straight 1-4, turn 1-4) | 20 20 15 6, 20 20 20 8 | 20 20 20 11, 20 20 20 17 | 20 19 20 18, 20 20 19 18 |
| Door | 58/60 | 55/60 | **47/60** (worse than slice 1, p = 0.002) |
| Door half-turn (median) | 1.78 s | 2.31 s | 2.37 s |
| Beam | 20/20 (14 swing-free) | 20/20 (20) | 20/20 (20) |
| Contact runs | 0 | 0 | 0 |
| F2 cycle p99 / max (gap) | 119 / 200 ms | 109 / 143 ms | 113 / 151 ms |

- The six door seeds that failed in s1_traj or s3b all reached as single runs; the ensemble's 13 failures are other
  seeds, every one of them reached in s1_traj.
- Ten stall in the door mouth (y 13.2-13.45) with a wheel or the base against a DoorR4Frame post, about 0.9-1.0 rad off
  the door axis; their winners there are mostly unjudged ("left", "right", "comfort": a plan claiming to cross the
  passage from inside it is not judged) and infeasible. Three r4_from_east runs time out on the hallway goal at 150 s
  and then reach R4.
- Which of Task 7b's four changes costs the door is not yet known (next: bisection on the door set).

### Task 7b bisection and the final 7b build (2026-11-27)

Door sets (60 runs) with one of Task 7b's changes off each (temporary switches, never committed):

| Door, 60 runs | Full goal script | R4 door goal | First goal (hallway) |
|---|---|---|---|
| Slice 1 (`s1_traj`) | 58 | 58 | 60 |
| s3b (Task 7) | 55 | 56 | 59 |
| s3b2 (all of Task 7b) | 47 | 50 | 56 |
| without the waiting share | 49 | | |
| **without the same-cycle hold-first** | **54** | **58** | 56 |
| without `same_homotopy` | 47 | | |
| without the uncommitted preference | 47 | | |
| without the wedge check | 50 | | |

The same-cycle hold-first (the seeds a blocked incumbent's cycle adds, built holding the base first in that cycle) is
what cost the door; it is dropped (the seeds hold first from the next cycle, as in Task 7). The clean build without it
reproduces the bisection variant's logs byte for byte (r4_from_west s6, e3_gap_straight_4 s1), so that variant's 240
runs are Task 7b's ensembles (`experiment_runs/phase5b/b7_hold_now`):

| Set | Slice 1 | Task 7b final |
|---|---|---|
| Gap | 129/160 | **155/160** (straight 20 20 20 16, turn 20 20 20 19) |
| Door: R4 door goal | 58/60 | **58/60** |
| Door: full goal script | 58/60 | 54/60 (4 hallway first-goal timeouts) |
| Door half-turn (median) | 1.78 s | 2.39 s |
| Beam | 20/20 (14 swing-free) | 20/20 (20 swing-free) |
| Contact runs | 0 | 0 |
| F2 cycle p99 / max (gap) | 119 / 200 ms | 120 / 163 ms |

- **The hallway first goal** (r4_from_east, a turn-around before a west-facing goal): every arrival is at B5's 0.15 m
  tolerance edge; the robot reaches the route's end 0.04-0.15 m beside the goal line in slice 1 (6 of 20 at 0.13-0.15)
  and 0.157-0.191 m beside it in the four misses, and a forward-only skid base cannot close a sideways offset at the
  goal. **The switch causes the misses** (Task 7b review I3): the first goals are 60/60 in slice 1 at budgets 30, 60
  and 90 and 54-59/60 in every switch-on variant (s3b 59, the final 7b 56; east 16/20 against 20/20, p = 0.053): the
  turn-around loops near R5's door mouth, which counts as a passage for some 30 s, and a few blocked cycles there move
  the loop by a few centimetres (east s15 ends at y 12.84 against slice 1's 12.80). By the user's ruling (2026-11-27)
  slice 3's door gate counts the R4 door goal; the arrival line-up is the step after slice 3 and is measured with the
  switch on.
- The bisection's door differences are modest on 60 runs: without the same-cycle hold 54 against 47 (one-sided Fisher
  p = 0.066); the R4 goal 58 against 50 (p = 0.015, about 0.06 after four comparisons). Enough to drop the change, not a
  proof. The beam's `fold_back` winning cycles: 19 (slice 1 18, s3b 29).
- The door's half-turn is below about 3 s: Task 8 (3c, the lead term) applies.

## Task 7c: the Task 7b review's fixes (2026-11-27)

The "stops before the commit zone" tier removed (dead code: such a plan is never judged, so never blocked); a plan that
does not move, chosen by the rule over a cheaper feasible blocked plan, counts as waiting (`waits_under_commitment`:
the reconfigure help starts; review I2). The wedge check kept: on this build the door set with it reached the R4 goal
in 59/60, without it (a temporary switch) 55/60 (p = 0.10). Ensembles (`experiment_runs/phase5b/c7_wedge_on`):

| Set | Slice 1 | Task 7b | Task 7c |
|---|---|---|---|
| Gap | 129/160 | 155/160 | **155/160** (straight 20 20 20 16, turn 20 20 20 19; p < 0.0001 against slice 1) |
| Door: R4 door goal | 58/60 | 58/60 | **59/60** (r4_from_west s6: B5 turns the base away at the mouth) |
| Door: full goal script | 58/60 | 54/60 | 55/60 (four hallway first-goal misses) |
| Door half-turn (median) | 1.78 s | 2.39 s | 2.40 s |
| Beam | 20/20 (14 swing-free, 18 fold_back wins) | 20/20 (20, 19) | 20/20 (20, 19) |
| Contact runs | 0 | 0 | 0 |
| F2 cycle p99 (gap) | 119 ms | 120 ms | 127 ms (one 506 ms cycle of 17906: a host hiccup, 63 ms when rerun alone) |

The clean build reproduces the switch-on door run of the wedge-on set byte for byte (r4_from_west s6). The half-turn is
below about 3 s: Task 8 (3c) applies.

## Task 7d: the Task 7c review's fix (2026-11-27)

The rule's wait fired also on judged passable winners that the gap's speed schedule slows (`moving` compares against
the nominal reach): in e3_gap_turn_4, 7 of 20 runs were slower (median 43.6 to 49.4 s). Now only an unjudged winner
waits (`waits_under_commitment(..., judged, ...)`; a judged blocked winner gets the reconfigure help as a blocked
incumbent). `waits()` itself still counts a passable winner slowed in a passage as waiting (271 cycles in 56 gap runs,
older than slice 3). Ensembles (`experiment_runs/phase5b/c7d`):

| Set | Slice 1 | Task 7c | Task 7d |
|---|---|---|---|
| Gap | 129/160 | 155/160 | **155/160** (the same cells) |
| e3_gap_turn_4 median time (reached) | 40.3 s | 49.4 s | 43.6 s |
| Door: R4 door goal / full script | 58 / 58 | 59 / 55 | **59 / 55** |
| Door half-turn (median) | 1.78 s | 2.40 s | 2.40 s |
| Beam | 20/20 (14 swing-free) | 20/20 (20) | 20/20 (20) |
| Contact runs | 0 | 0 | 0 |
| F2 cycle p99 / max (gap) | 119 / 200 ms | 127 / 506 ms | 110 / 140 ms (the drop is host load: cells with identical decisions fell as much) |

The logged `waiting` flag includes the rule's waits since Task 7c, so `medium_diag`'s `f2_waiting` class is not
comparable with slice 1's.

## Task 8: slice 3c, the lead term (2026-11-28)

`weights.passage_lead` pulls the joints towards the posture kept for the passage (the first published feasible plan
that passes it) from `passage.lead_s` before the passage to its end. Door sets (60 runs) on Task 7d's build:

| Door, 60 runs | Half-turn median (quartiles) | Runs >= 3 s | R4 door goal | First goal (hallway) | Full script |
|---|---|---|---|---|---|
| Task 7d (`c7d`, no lead term) | 2.40 s (1.94-2.72) | 8 % | **59** | 56 | 55 |
| s3c: weight 5, lead_s 3.5 | **2.96 s** (2.47-3.98) | 48 % | 52 | 54 | 47 |
| s3c_w2: weight 2, lead_s 3.5 | 2.60 s (2.19-3.12) | 31 % | 54 | 54 | 48 |
| s3c_l25: weight 5, lead_s 2.5 | 2.54 s (2.12-3.38) | 39 % | 54 | 53 | 47 |

0 contact runs in every set. The lead term moves the door turn to the bar (about 3 s at weight 5) but costs the R4
door goal 5-7 runs in every variant. Corrected by the Task 8 review: the new failures mostly end with F2 infeasible,
the base or a wheel against a DoorR4Frame post and the base under-turned by 0.6-1.0 rad (only one is "every feasible
plan blocked"); the larger kept pan (|q0| median 0.52 against 0.37) keeps the arm moving while the base makes its last
turn in the door's 4 cm slot, and B5 then departs from F2's base heading more often (2.8 % of moving cycles at the mouth
against 0.5 %). The lead term also acts at R5's door mouth during the hallway turn-around (the first goal 56 to 53-54).
**These three sets did not measure the ruled design** (Task 8 review C1): the kept posture's key followed the passage's
end, which moves with the robot every cycle, so the posture was re-taken on 740 of 2510 window cycles and the term was
on in only 45 % of them. Fixed (the passage identified by its narrowest point in the world); the door set is rerun.

### Task 8 with the kept posture fixed (C1; the ruled design)

| Door, 60 runs | Half-turn median (quartiles) | Runs >= 3 s | R4 door goal | First goal | Full script |
|---|---|---|---|---|---|
| Task 7d (no lead term) | 2.40 s (1.94-2.72) | 8 % | **59** | 56 | 55 |
| s3c_k: weight 5, lead_s 3.5, the first passable posture held | 4.12 s (1.50-7.25) | 56 % | **37** | 53 | 33 |

Held for the whole passage, the first passable posture drives the door down sharply: of the 23 R4 failures, 13 are
`ok_plan_b5_creep` (F2's plans feasible, B5 not progressing, most still before the turn into the door), 7 end with the
panel against the door frame, 3 time out moving; 0 contact runs. The half-turn spreads widely (some runs turn very
early, some late). The lead term as designed does not meet the door gate and is not proposed as a default.


### The comfort pulls (user 2026-11-28, before the checkpoint 3 defaults)

Door sets with passage commitment on and no lead term, the weak pull (`weights.comfort`, everywhere) and the strong
one (`comfort_free`, where the carry pose has room, released 1.5 m before a conflict) varied:

| Door, 60 runs | comfort / comfort_free | Half-turn median (quartiles) | Runs >= 3 s | R4 door goal | First goal |
|---|---|---|---|---|---|
| Task 7d (`c7d`) | 0.05 / 5.0 | 2.40 s (1.94-2.72) | 8 % | **59** | 56 |
| `c_weakoff` | 0 / 5.0 | **3.00 s** (2.20-5.43) | 50 % | 46 | **60** |
| `c_nopull` | 0 / 0 | 4.10 s (3.66-5.02) | 91 % | 47 | 51 |
| `c_weakonly` | 0.05 / 0 | 2.30 s (2.10-2.62) | 13 % | 53 | 55 |

0 contact runs. Every variant that turns the arm earlier costs the R4 door goal, as the lead term did (the weak pull
alone turned later, 2.30 s, and still lost 6 R4 goals, p = 0.03; 4 of `c_nopull`'s R4 failures never reached R4's door): the failures
end with a wheel or the base against a DoorR4Frame post and the base under-turned (0.5-1.24 rad against the door
axis's 1.57; weak pull off: 10 of 14). The door turn and the base's last turn overlap in the door's 4 cm slot; an earlier
arm turn needs the base aligned first (a base-heading term: future work). Both pulls stay; the checkpoint 3 ruling
(A) stands. (With the weak pull off the hallway first goal reached 60/60: the hallway arrivals are sensitive to it.)

## Task 9: slice 3 gate and checkpoint 3 (2026-11-28)

Checkpoint 3 (user, option A): slice 3 ships as passage commitment without the lead term; `passage.commitment: true`
in the three shipped profiles (the code default stays false, as slice 1's defaults moved). The shipped defaults reproduce
the c7d run r4_from_west s6 to the log fingerprint (the frames; the raw files differ by 75 bytes in the Hello's config
path); one run suffices because the code between Task 7d and the defaults acts only when `passage_lead > 0` and the
configs match, so c7d's 240 runs are the gate's ensembles:

| Gate item | Slice 1 | Slice 3 (c7d) | Met? |
|---|---|---|---|
| Gap, all eight cells (fewer stalls than slice 1, Fisher p < 0.05) | 129/160 | 155/160 (p < 0.0001) | yes |
| Door: R4 door goal 58/60 or better | 58/60 | 59/60 | yes |
| Door: half-turn about 3 s or more (median) | 1.78 s | 2.40 s | no (recorded) |
| Beam 20/20, swing-free passes and fold_back wins not down | 20/20, 14, 18 | 20/20, 20, 19 | yes |
| No new contact run | 0 | 0 | yes |
| F2 cycle p99 within solve_cap_s (0.28 s) | 119 ms | 110 ms (gap) | yes |
| 5 Hz door smoke run (5 seeds x 3 cells) | | 15/15 end without a config or timing error; all reach R4; full scripts 14/15 (r4_from_east s5's hallway goal: stopped 0.22 m past and 0.17 m beside it) | yes |
| Gap by the posture the robot went in with (passage_split) | | passable 149/152 reached, blocked 6/8; 3 of the 5 stalls went in passable (straight_4 s3, s9; turn_4 s1: B5 held or fell back) | reported |

Reported apart (user 2026-11-27): the hallway first goal 56/60 (slice 1 60/60; p = 0.059 on its own), with the switch
and the weak comfort pull together (`c_weakoff` reached 60/60 with the switch on) on a marginal arrival; the arrival
step is next, its gate counting full goal scripts at 2.5 and 5 Hz. Half-turn medians count the runs that crossed the
door plane (c7d n = 59, s3c_k n = 34). Reference logs regenerated at the new defaults (reference_logs.json).

### Problems and resolutions (slice 3)

| Problem | Cause | Resolution |
|---|---|---|
| 31 gap stalls after slice 1 | F2 committed face-on (no cost-to-go) | passage commitment: gap 155/160 |
| Door wedges (base against the post) | plans ending with the base skewed at the post | the wedge check (R4 59/60 against 55 without) |
| Same-cycle hold-first | built the seeds holding the base at the door mouth | dropped (bisection: door 47 to 54) |
| The rule's wait on passable plans | moving() against the nominal reach in a slowed passage | only unjudged winners wait (Task 7d) |
| Late door turn (2.40 s) | holding the passage pose costs comfort; an earlier arm turn wedges the base in the slot | open: lead term and comfort variants all cost the door; a base-heading term later |
| Hallway first goal 56/60 | the switch on a marginal turn-around arrival | open: the arrival line-up (next) |


## Task 11: the passage side (2026-11-28)

The fix of the arm-turn analysis, in three steps behind switches (all off by default; the reference logs stay equal).
The door bar is a distance since 2026-11-28: the executed half-turn done with the base at least 0.7 m of its path before
the door plane (median; `medium_diag` `exec_half_m`, `door_half_turn_m`). Sets: 60 door runs each, iteration budget 30;
p values one-sided Fisher against `c7d` (the shipped defaults). 0 contact runs in every set; F2 cycle p99 0.13-0.14 s
on the door sets (cap 0.28 s).

**Step 1, the baseline in metres.** `c7d`: 0.59 m (quartiles 0.50-0.67, n = 59 crossings; 10 runs at 0.7 m or more),
2.40 s.

**The switches.**
- `passage.inside_side_seed`: at a passage after a turn of the route (the route's heading change summed from 1.5 m
  before the passage's start to its narrowest point, 0.3 rad or more), the side seeds on the outside of the turn are not
  offered; the side is kept for the passage.
- `passage.edge_pose` with `passage.edge_seed`: the compact edge-on pose (R4's crossing posture, q = 0.34, 0.92, -1.31,
  0.92, 1.63, 0.04; F2 configuration, not a qualified pose; within the static torque limits) and its mirror as pose
  seeds in front of a passage, the inside one after a turn.
- `passage.lead_edge` with `weights.passage_lead`: the lead term pulls to that pose where it passes the passage (it does
  at R4's door; not at a 0.54 m gap or under the beam: no target there).

| Door, 60 runs | Setting | Half-turn, m (quartiles) | Crossings at 0.7 m or more | Half-turn, s | R4 door goal (p worse) | First goal (hallway) | Full script |
|---|---|---|---|---|---|---|---|
| `c7d` | shipped defaults | 0.59 (0.50-0.67) | 10 of 59 | 2.40 | 59 | 56 | 55 |
| `c_weakoff` (Task 9) | weak pull off | 0.63 (0.55-0.95) | 18 of 46 | 3.00 | 46 (0.0002) | 60 | 46 |
| `t11_in` | inside side seed | 0.53 (0.46-0.60) | 5 of 58 | 2.07 | 58 (0.50) | 56 | 54 |
| `t11_in_w0` | inside side seed, weak pull off | 0.68 (0.53-0.85) | 27 of 54 | 3.75 | 54 (0.057) | 55 | 51 |
| `t11_edge` | inside side seed + edge seed | 0.54 (0.48-0.63) | 6 of 60 | 2.20 | **60** (1.00) | 56 | 56 |
| `t11_edge_lead` | + lead to the edge pose, weight 5, lead_s 3.5 | **1.34** (1.26-1.40) | 44 of 44 | 7.93 | 47 (0.0005) | 58 | 47 |
| `t11_edge_lead_l15` | the same, lead_s 1.5 | **1.21** (1.10-1.30) | 50 of 50 | 6.78 | 51 (0.008) | 60 | 51 |

(Half-turn medians over the runs that crossed the door plane with a turn of 0.2 rad or more.)

**What the steps show.**
- *The inside side seed works as built, and is not enough.* The outside seed is gone at R4's passage (0 and 26 seed
  rows in 4435 and 4554 passage cycles; `c7d` 1409, `c_weakoff` 1717). With the weak pull off the R4 door goal rises
  from 46 to 54 (p = 0.04), but an outside pan still appears: other seeds' solutions swing to the outside by themselves
  (c1 s12: `fold_back`'s solution comes back as `right+pass` and wins). 4 of the 6 failures are outside pans, one an
  inside pan, one never reaches the door. With the shipped pulls nothing pans at the door in either set (60 of 60 runs
  without a pan beyond 0.8 rad at the mouth), so the switch changes little there (58/60; failures: c1 s10
  `ok_plan_b5_creep`, west s13 `infeasible_gate_hold`, both with the base 0.9-1.0 rad short of the axis at y 13.4).
- *The edge seed reaches the door 60/60 and does not move the turn.* An edge seed wins cycles in all 60 runs (914
  winning cycles), yet the half-turn stays at 0.54 m: the seed is taken when the passage is close, as the turned posture
  was before.
- *The fixed lead target meets the distance bar by a wide margin and costs the door.* Every crossing turns early
  (1.21-1.34 m; 0 of 94 below 0.7 m), in the compact posture (no pan beyond 0.8 rad at the mouth in any run). The R4
  door goal still falls to 47 and 51. The failures end at x 7.74-7.87, y 13.37-13.44 with the base 0.6-1.0 rad short of
  the door axis, the arm in the edge pose: the base wedge, not the arm (classes, `t11_edge_lead`: 7
  `infeasible_gate_hold`, 3 `infeasible_b5_fallback`, 2 `ok_plan_b5_creep`, 1 `other_stall`; one run never reaches the
  door). With the arm ready early the plans are no longer blocked on the approach (blocked share of the published plans
  in the 12 s before y 13.2: 0.07 against 0.67 in `c7d`) and the base no longer creeps (0.0 s below 0.08 m/s against
  2.2 s; 0.12-0.15 m/s against 0.09 at y 12.9-13.0): the stop-short plans were what gave the base its room to turn in
  front of the door. The arm-turn analysis expected the compact posture to pass equally early or late; it does not at
  this door once the creep is gone. Its caveat (a generic base wedge remains) is the result.
- The hallway first goal is 58 and 60 of 60 with the lead term (56 without; p = 0.059 for 60).

**Step 4, the gate.** No setting meets it: the two that meet the distance bar miss the R4 door goal (47, 51 against 58),
the three that keep the door miss the bar (0.53-0.54 m against 0.7 m). The setting that is nowhere worse, `t11_edge`,
on the other sets:

| Gate item | `c7d` | `t11_edge` | Met? |
|---|---|---|---|
| Door: half-turn 0.7 m or more before the plane (median) | 0.59 m | 0.54 m | **no** |
| Door: R4 door goal 58/60 or better | 59/60 | 60/60 | yes |
| Hallway first goal not worse | 56/60 | 56/60 | yes |
| Gap not worse | 155/160 | 158/160 (fewer stalls p = 0.22; no cell failing more) | yes |
| Beam not worse | 20/20, 20 swing-free, 19 fold_back wins | 20/20, 20 swing-free, 15 fold_back wins | yes (the wins 4 down) |
| No new contact run | 0 | 0 | yes |
| F2 cycle p99 within 0.28 s | 0.110 s (gap) | 0.134 s (gap), 0.129 s (door) | yes |

Gap failures of `t11_edge`: turn_4 two runs (`infeasible_b5_fallback`, `ok_plan_b5_held`); straight_4 20/20 (`c7d`
16/20). By the posture the robot went in with: passable 155/156, blocked 3/4.

**Not measured:** the lead term without the edge seed (`medium_t11_lead.yaml` exists, not run); weights below 5; the
lead settings on gap and beam (they miss the door); 5 Hz.

### Problems and resolutions (Task 11)

| Problem | Cause | Resolution |
|---|---|---|
| Outside pans with the weak pull off although the outside seed is not offered | other seeds' SCP solutions swing to the outside | open: an eligibility rule on the plan's side would be needed; moot with the shipped pulls (no pan) |
| The edge pose as a qualified pose | `qualified_payload.json` records poses qualified in the Unity arm qualification | the pose is F2 configuration (`passage.edge_pose`), torque-tested; qualifying it is the user's call if it ships |
| Early compact arm turn, door 47-51/60 | without blocked plans the base does not stop short and under-turns at the posts | open: the base's approach (a base-heading term to the door axis, or a route approach pose); the arm side is done |

### Task 11 review (subagent, 2026-11-28): corrections

- **The lead sets' failures (I2):** passing and failing runs of `t11_edge_lead` do not differ in creep, blocked share,
  speed, posture or route variant; they part only from y 13.2, when the wedge forms. What the logs show: F2's own plan
  is 0.28 rad off the door axis at y 13.2 (c7d and `t11_edge` 0.11-0.15); the lattice route is 0.37-0.58 rad off it
  there and lines up only from y 13.53-13.69; 12 of 13 failures end with the base or a wheel against the door frame. The
  earlier reading ("the base no longer creeps") is a between-set comparison, not a cause.
- **The inside side seed's costs (I3):** with the shipped pulls it makes the turn later (0.53 m against 0.59 m, p =
  0.008); with the weak pull off it costs the hallway first goal against its matched control (55/60 against
  `c_weakoff`'s 60/60, p = 0.029); it also acts at the hallway turn-arounds.
- **The beam gate item (I4) is missed, not met:** `fold_back` winning cycles 15 against 19 (both edge seeds join the
  rotation at straight passages: 7 pose seeds instead of 5, which also raises the gap's F2 p99 from 110 to 134 ms).
- The `t11_edge` and `t11_edge_lead` sets are logged as e027434 with uncommitted changes; they ran on a8ec24a's code
  (no source change after the build). The lead sets' half-turn distances (1.34 m, 1.21 m) are lower bounds (the 10 s
  window cuts the earliest turns).
- **I1 (open, before any further use of the lead target):** the edge pose's passability for the lead is judged once,
  when the passage is first seen (a single point 3.4 m ahead), and not again as the passage grows; harmless at R4 (the
  pose passes) but unchecked at other passages; gap and beam were never run with the lead.


## Task 12: the passage clearance (2026-11-28, after the user's viewer sessions)

**Why.** The user's viewer sessions and the 60 `c7d` door runs (`medium_diag.passable_commit`):
- F2 has a passable winner at a median 2.80 m before R4's door but keeps one for good only from 0.55 m (12 of 59
  never).
- 146 passable winners were lost the next cycle: 127 the warm-started `previous` relaxed back to carry, 19 went
  infeasible; 74 times the winning seed was not retried.
- The passing posture is the cheapest blend. The panel passes the R4 frame at 0.053 m (median, least 0.041 m) and is
  0.45 m wide across the door. The upright panel would keep 0.28 m of door B's posts (`tools/plant/panel_clearance.py`,
  the plant's robot model). Comfort and smooth outweigh clearance there: the clearance hinge counts only while the door
  is in the plan.

**Built** (both off by default; logs EQUAL with them off; spec "Slice 3, the passage clearance", as built):
- the hinge `weights.passage_clearance` below `passage.clearance_m` on the arm and panel's clearance over the states that
  pass the passage;
- `passage.retry_passable_seed`.

**Door sets** (60 runs each; the half-turn distance is the bar; "good" is where the winner turns passable for good):

| Set | Settings | Half-turn | R4 | First | Good | Lost | Panel at R4 | Width | F2 p99 |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `c7d` | today | 0.59 m | 59 | 56 | 0.55 m | 146 | 0.053 m | 0.45 m | 119 ms |
| `t12_retry` | retry only | 0.63 m | 50 (p 0.004) | 55 | 0.50 m | 112 | 0.053 m | 0.45 m | 147 ms |
| `t12_c10` | term 0.10 m + retry | 0.64 m | 56 | 53 | 1.20 m | 94 | 0.067 m | 0.42 m | 164 ms |
| `t12_c15` | term 0.15 m + retry | 0.64 m | 56 | 55 | 1.35 m | 70 | 0.105 m | 0.37 m | 159 ms |
| `t12_c15n` | term 0.15 m | 0.66 m | 56 | 55 | 1.40 m | 60 | 0.106 m | 0.38 m | 145 ms |
| `t12_cf1` | c15 + `comfort_free` 1.0 | 0.64 m | 57 | 55 | 1.25 m | 75 | 0.106 m | (bimodal) | 145 ms |
| `t12_w0` | c15n + `comfort` 0 | **0.75 m** | 57 | **60** | 1.35 m | 89 | 0.101 m | (bimodal) | 133 ms |
| `t12_np` | c15n + both pulls 0 | 0.79 m | 42 (p < 0.001) | 50 | 1.60 m | 49 | 0.123 m | - | 142 ms |

What the door sets show:
- **The term works on the plan side.** The winner stays passable for good from 1.2-1.6 m, the losses halve, and the
  panel passes the frame at about 0.10 m, narrower across the door.
- **The executed turn does not move with the pulls on (0.64-0.66 m).** Every plan schedules its own half-turn late: a
  plan made 4 s before the crossing turns 2.1 s before its crossing (`c7d` 2.2 s). The weak pull rewards the delay.
- **With the weak pull off, the term is what keeps R4.** The same pulls without the term (`c_weakoff`) reached R4 46/60
  with 13 wedges; `t12_w0` reached 57 with 2.
- **The retry hurts alone and is neutral with the term.** Alone, R4 failures are the crooked-door wedge, 9 of 10.
- 0 contact runs in every door set.

**`t12_w0` on gap, beam and the right-swing gate** (20 seeds; the gate against today's defaults, 20 seeds):

| Set | Today | `t12_w0` |
|---|---|---|
| Gap | 155/160, 0 contacts | **91/160**. Five cells clearly worse: straight_3 12, straight_4 4, turn_2 8, turn_3 6, turn_4 5 of 20. **1 contact run** (turn_4 s15, 3 contacts) |
| Beam | 20/20, 20 swing-free, 19 `fold_back` wins | 20/20, **2 swing-free**, 27 `fold_back` wins |
| Right-swing gate | 20/20: left 14, right 1, a switch after the first in 5 | 20/20: right 15, left 3, a switch in 2 |

**Cause of the gap failures.** The absolute target sits above what the tight passages allow. E3's gaps leave the
upright panel 0.056-0.116 m (Task 3), so the hinge never clears there. In a failing 0.48 m run the term alone costs
12-67 against about 1 for the rest of the merit. The plans go infeasible at the braces (classes: `infeasible_gate_hold`
19, `ok_plan_b5_held` 30, `timeout_moving` 12, `infeasible_b5_fallback` 8). Under the beam the arm swings to the side
for room. This was the user's concern when the term was proposed (tilted passes in clutter).

**Gate:** not met. The door bar is met by `t12_w0` (R4 57/60, one short of 58), but gap and beam regress and one new
contact run appeared. Defaults unchanged.

### Problems and resolutions (Task 12)

| Problem | Cause | Resolution |
|---|---|---|
| The term's first form (one hinge at the narrowest point) missed the pinch | the panel's rear passes the post 0.26-0.4 m beyond the door line | price the whole passage |
| A minimum over states had jumping slopes, and appearing stretches made the merit jump | argmin switches; whole 0.2 m stretches at once | a time-weighted sum, faded samples, stretches shrinking with the plan's reach (review I1: pinned by tests) |
| The executed turn does not move with the term | each plan schedules its own turn late; the weak pull rewards it | the weak pull off (`t12_w0`): bar met at the door |
| Gap and beam regress with an absolute target | the target exceeds what tight passages allow | open: the user's ruling (a passage-relative target, or stop) |

## Task 12 (A) and Task 13: the per-passage target and the inside side rule (2026-11-29)

**Built** (both off by default; logs EQUAL with them off):
- **Task 12 (A):** the passage clearance's target is the smaller of `clearance_m` and the best pose's room over the
  passage. Logged targets: the door and the beam 0.15 m, E3's gaps a median -0.005 m.
- **Task 13:** `passage.inside_side_rule`: at a passage after a turn, a feasible plan panned to the outside of the turn
  is not eligible while another feasible plan is.

**Why the rule.** With the early-turn settings (`t12_rel`: the term, the weak pull off) nearly every failure had the
arm panned to the outside of the route's turn:
- turn gaps: 25/50 reached with an outside pan against 29/30 without;
- R4: 11/15 against 45/45.
Outside-pan failures enter 0.22 m wide of the route and 0.39 rad under-turned, with the panel 0.033 m from the outside
brace. The base's drift out of a turn carries an outside panel into the outside obstacle.

| Set | Today (`c7d`) | `t12_rel` (term, per-passage target, weak pull off) | `t12_rule` (+ the rule) | `t12_rule_in` (+ the inside seed filter) |
|---|---|---|---|---|
| Door: half-turn (bar 0.7 m) | 0.59 m (10/59 at 0.7+) | **0.73 m** (31/56) | 0.62 m (21/58) | 0.64 m (24/55) |
| Door: R4 (bar 58) | 59 | 56 | **58** | 55 |
| Door: first goal | 56 | 60 | 60 | 59 |
| Door: passable for good from | 0.55 m | 1.40 m | 1.40 m | 1.27 m |
| Door: panel at R4's frame (median, least) | 0.053, 0.041 m | 0.101, 0.046 m | 0.101, 0.032 m | 0.092, 0.046 m |
| Gap | 155/160 | 125 (three turn cells clearly worse) | **151** (no cell clearly worse; turn cells 80/80) | 150, 1 contact run |
| Beam | 20/20, 0 pans over 0.5 rad, 0.060 m under it | 20/20, 2 pans, 0.113 m | 20/20, 2 pans, 0.113 m | - |
| Contact runs | 0 | 0 | 0 | 2 |
| F2 p99 | 119 ms | 125 ms | 136 ms | 160 ms |

- **The rule removes every outside pan** and with it the turn-gap and R4 losses. The remaining gap loss is in the two
  tightest straight gaps (16 and 15 of 20), which the weak pull off costs by itself (`c_weakoff` gap 139/160).
- **The door bar is missed again with the rule (0.62 m).** By the arm's side at the door: inside pans turn at 0.76 m
  (20 runs), small-pan blends at 0.59 m (38 runs). Before the rule the outside pans were the earliest (0.97 m).
- **The seed filter on top is worse** (R4 55, two contact runs) and is dropped.
- The earlier beam "swing-free" count (any side-labelled plan) overstated the swings: the arm pans past 0.5 rad in 2 of
  20 runs.

**Gate:** not met as a whole (the turn bar and the straight tight gaps). Defaults unchanged; the user rules.

## Task 13 variants and Task 14: pushing for the turn bar, and the drift patches (2026-11-29)

**Why.** With the rule (`t12_rule`) the turn bar was missed (0.62 m). In its small-pan door runs the inside upright
seed was not offered in 994 of 1300 approach cycles, and lost 156 of 234 times when it was (smooth cost).

| Set | Change on `t12_rule` | Door half-turn | R4 | First | Gap | Beam | Contact runs |
|---|---|---:|---:|---:|---:|---|---:|
| `rule_c20` | clearance target 0.20 m | 0.70 m | 55 | 59 | - | - | 0 |
| **`rule_w600`** | term weight 600 | **0.72 m** | **60** | 58 | 152/160 | 20/20, 0 pans, 0.162 m | 1 (gap) |
| `rule_retry` | the seed retry | 0.67 m | 56 | 58 | - | - | 0 |
| `noseeds` | `rule_w600` without pose seeds | 0.55 m | **4** | 35 | - | - | 0 |
| `rule_lead03` | `rule_w600` + lead term 0.3 | 0.58 m | 55 | 58 | 150 (turn_4 14/20) | 20/20, 0.105 m | 0 |
| `rule_pan` | `rule_w600` + pan limit 1.9 rad | 0.74 m | 59 | 57 | 149 (straight_3 15/20) | 20/20, 0.176 m | 1 (door) |

- **`rule_w600` is the best 5B setting** and the first to meet both door bars in one set. No gap cell is clearly worse
  than `c7d`. Its flaw: the two tightest straight gaps reach 16 and 16 of 20 (`c7d` 20 and 16), with one contact run
  (0.48 m gap, seed 14). There the pan drifted past edge-on to 2.2-2.9 rad, B5 held at the braces, and the robot
  thrashed for 30 s before two contacts of 0.8 mm; the panel itself stayed 0.047 m clear.
- **Without the pose seeds the structure fails** (R4 4/60, hallway first goal 35/60): with an 8 s view the seeds do
  real work. They cost about two thirds of F2's cycle (median 66 ms against 22 ms).
- **The lead term cures the drift but loses the door.** It holds the first passable posture, usually the blend (48 of
  55 runs), which turns late.
- **The pan limit does not cure it.** The hull rows are soft (the pan still reached 2.31 rad), the tight straight gaps
  got slightly worse, and one door run grazed (0.2 mm).

**Outcome (user 2026-11-29).** No further patches. `rule_w600` is the 5B result and arm B of the comparison with the
whole-route posture profile (docs/superpowers/specs/2026-11-29-posture-profile-design.md). Defaults unchanged until
the user rules. The right-swing gate scenario and the 5 Hz smoke for `rule_w600` are in the closing section below.

### Tasks 12 (A) to 14 review (subagent on Opus, 2026-11-29): corrections

0 Critical, 3 Important, 10 Minor (docs/reviews/phase5b-fixes/task12a-14-review.md, not tracked). The headline numbers
reproduce; with every new switch off the logs are unchanged.

- **The `noseeds` run is confounded (I1).** The per-passage target is taken over the comfort pose and the seed list.
  With `seeds: [previous]` it collapsed to the carry pose's own room (a median -0.115 m at the door, against 0.15 m in
  `rule_w600`), which switches the term's push off. R4 4/60 stands as a measurement of "no seeds and no clearance
  push"; "the seeds do real work" is not shown by it. Fix: the target's poses from the planner's pose list, whatever
  seeds are on; the seedless door set is then rerun.
- **The side rule's order (I2).** It runs before the commitment rule, so an outside passable plan loses to an inside
  blocked one. That happened for 53 cycles in 34 of 60 `rule_w600` door runs and 23 gap cycles; all recovered. No
  scenario covers a passage where only the outside posture passes, and such a wait is not marked as waiting. Condition
  before the rule may be a default: a bounded fallback and a scenario for it.
- **The outside test covers the whole plan, its fixed start included (I3).** With the arm already panned outside every
  plan is flagged and the rule no longer acts (63 of 141 flagged cycles in `rule_w600`'s door runs). A passage seen
  late is that case. Recorded as a limitation of `rule_w600` (arm B); not changed.
- **The pan limit's reading (M2).** The pan passes the 1.9 rad bound because B5 overshoots it by a few hundredths and
  F2's next plans then start beyond it; 6 of 11 `rule_pan` gap failures went past the bound, 5 failed within it. A
  limit at edge-on (1.57 rad) is untested.
- **"No gap cell clearly worse" for `rule_w600` is borderline (M9):** straight_3 16/20 against 20/20 is p = 0.053.
- **The pan-side table has no committed tool (M10).** The reviewer's classifier gives 23/49 where 25/50 is reported
  for `t12_rel`'s turn gaps, and the outside pans' half-turn (0.97 m) moves between 0.81 and 1.11 m with where the side
  is read. The direction of every claim holds.
- Task 12 (A) has no switch of its own (M6): the Task 12 term-on variants run before it (`t12_w0` and the others) do
  not reproduce at HEAD; their recorded sets stand for the code they ran on.

**The seedless door set, clean (`noseeds2`, after the I1 fix: the target's poses no longer depend on the seeds).** The
target is 0.15 m again (median), so the clearance term keeps its push: R4 **1/60**, hallway first goal 31/60, 0
contacts, F2's cycle median 26 ms (66 ms with the seeds). The first run (`noseeds`: R4 4/60, first 35) had the term
off as well; with it on the result is the same. With an 8 s view F2 does not pass R4's door without the pose seeds:
the claim now rests on a clean test.

## Phase 5B outcome (2026-11-29, at the whole-branch review)

**What ships as defaults** (the user's rulings at checkpoints 1 and 3): slice 1 (drivable F2 plans) and slice 3's
passage commitment.

| The user's bar | Start of 5B | Shipped defaults (`c7d`) | Met? |
|---|---|---|---|
| Gap stalls clearly fewer than 74/160 | 74 stalls | 5 stalls (155/160 reached) | yes |
| No new contacts | - | 0 contact runs | yes |
| Beam 20/20 | - | 20/20, no arm swing | yes |
| R4 door 60/60 | - | 59/60 | no, by one |
| The arm's half-turn at least 0.7 m before the door (the bar since 2026-11-28) | - | 0.59 m | **no** |

What the shipped defaults cost: the hallway first goal is 56/60, and arrivals are about 1.23x slower since slice 1
(B5 follows F2's speed by time).

**The door-turn bar is met only by an off-by-default setting, `rule_w600`** (the weak carry pull off, the passage
clearance term at 600 with a 0.15 m per-passage target, the inside side rule):
- door half-turn 0.72 m (32 of 60 runs at 0.7 m or more; the median's 95 % bootstrap interval 0.66-0.79 m, `c7d`
  0.52-0.64 m: on the bar, not clear of it), R4 60/60, hallway first goal 58/60;
- gap 152/160 with one contact run (0.48 m straight gap; that cell 16/20 against 20/20, p = 0.053);
- beam 20/20, no arm swing, 0.162 m under the beam;
- the right-swing gate scenario 20/20, 0 contacts, a side switch after the first in 6 runs (defaults: 5);
- a 5 Hz door smoke (5 seeds x 3 approaches): no config or timing error, 0 contacts, full scripts 12/15, R4 13/15
  (the shipped 5 Hz smoke: 14/15 and 15/15), F2 p99 124 ms against that profile's 105 ms limit on this host.

**The gate as a whole is not met.** `rule_w600` is recorded as the branch's best setting and as arm B of the
comparison with the whole-route posture profile. Its conditions before it could be a default: the side rule's
bounded fallback and a scenario for it (Tasks 12A-14 review I2), and its scope (I3).

**`rule_w600` at HEAD is what its sets measured** (whole-branch review I1). The sets ran before the I1 fix (`cfd8769`),
which adds the `home` pose to the target's list. The five door runs whose target was binding
(r4_from_west s5, s10, s12, s15, s17), one more door run and the gap contact run were rerun at HEAD: all seven logs are
byte-identical (`experiment_runs/phase5b/check_armB`).

**Built, off, and not measured: Task 10 (the arrival step).** Its code is committed (the goal contour ramp; the
goal taper in F2 and in B5), its tests pass and the logs are unchanged with it off, but its ensembles were never run
and it has had no per-task review; the whole-branch review read its arithmetic as sound. Nothing checks that F2's and
B5's `goal_taper` are set to the same value. Whether to measure it or leave it for a later phase is the user's call.

**Built, off, rejected or superseded** (kept behind their switches): slice 2 (planning margin, `feasible_b5`), the
lead term and the lead to the edge pose (Task 11 review I1 still open), the inside side seed, the seed retry, the pan
limit. Removing any of them before the merge is the user's call.

### The tilt fix alone (2026-11-29, the user's question at the closing decision)

Today's defaults with the passage clearance term (0.15 m per-passage target) and the inside side rule, both carry pulls
kept: the fix for the skimming pass without the early-turn part (the weak pull off). Not run before in this form.

| Set | Today (`c7d`) | `tilt_w200` | `tilt_w600` |
|---|---|---|---|
| Door: panel at R4's frame (median; passes under 0.06 m) | 0.053 m; 55 of 59 | **0.100 m; 7 of 57** | 0.110 m; 3 of 56 |
| Door: R4 (bar 58) | 59 | 57 | 56 |
| Door: hallway first goal | 56 | 57 | 58 |
| Door: half-turn | 0.59 m | 0.64 m | 0.66 m |
| Gap | 155/160 | **155/160**, no cell clearly worse (20, 20, 19, 16, 20, 20, 20, 20) | not run |
| Beam | 20/20, 0 pans, 0.060 m under it | 20/20, 1 pan past 0.5 rad, **0.122 m** | not run |
| Contact runs | 0 | 0 | 0 (door) |
| F2 p99 (door / gap) | 119 / 110 ms | 149 / 118 ms | 136 ms (door) |

- The skimming pass is gone at the door and under the beam; the gap set is unchanged.
- R4 is 57 against 59 (not significant on 60 runs). All three `tilt_w200` failures, and the four of `tilt_w600`, are
  the crooked-door stop (0.77-1.07 rad off the door axis, 0.3-0.45 m before the plane), five of the seven from the
  east. No outside pan is involved (the rule is on); the cause is the base's approach, as before.
- The turn does not move (the weak pull is on), as expected.

### The closing ruling (user, 2026-11-29)

- **`tilt_w200` is the shipped default** in the three profiles (`medium.yaml`, `medium_5hz.yaml`, `medium_4joint.yaml`):
  `weights.passage_clearance: 200`, `passage.clearance_m: 0.15` (capped per passage), `passage.inside_side_rule: true`.
  Both carry pulls keep their weights. The code defaults stay off.
- **Accepted with it:** R4 57/60 against the bar of 58 (`c7d` 59; not significant on 60 runs); F2's p99 at the door
  149 ms (119 ms; limit 210 ms); the side rule without its bounded fallback and scenario (Tasks 12A-14 review I2) and
  with its whole-plan scope (I3).
- **The door-turn bar stays unmet at the defaults** (half-turn 0.64 m against 0.7 m). The early turn goes to the
  whole-route posture profile (the next phase). `rule_w600` stays off: it is arm B of that comparison.
- **Task 10 (the arrival step) stays off and unmeasured**; it is carried to a later phase.
- **The rejected and superseded switches stay in the code, off** (slice 2, the lead term and the lead to the edge
  pose, the inside side seed, the seed retry, the pan limit).
- `medium_c7d.yaml` keeps the checkpoint-3 defaults (medium.yaml as of `3f823dd`), so `c7d` stays reproducible: with
  it the three reference runs give the checkpoint-3 fingerprints (EQUAL x3, `experiment_runs/phase5b/ref_c7d`).
- The reference logs are regenerated at the new defaults (`reference_logs.json`; the checkpoint-3 fingerprints under
  `previous`). Suites at the new defaults: mpc 527, medium 204, campaign 222, tools 580 pass.
- **5 Hz door smoke at the new defaults** (`close_5hz`, 5 seeds x 3 approaches): no config or timing error, 0 contacts,
  R4 15/15, hallway first goal 12/15 (three timeouts, all from the east; the checkpoint-3 smoke 14/15, its one
  timeout also from the east), F2 p99 121 ms (112 ms) against that profile's 105 ms limit on this host. Five seeds a
  cell do not settle the hallway goal (12 against 14 of 15 is not significant); at 2.5 Hz it is 57/60 (56).
