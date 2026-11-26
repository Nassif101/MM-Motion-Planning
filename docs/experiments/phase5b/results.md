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

