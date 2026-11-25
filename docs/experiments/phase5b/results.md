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
