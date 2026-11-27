# ADR 0021: The hand-over between F2 (medium planner) and B5 (whole-body MPC)

Date: 2026-11-27. Status: accepted (checkpoint 2, user 2026-11-27: "go with A"). Design:
[Phase 5B fixes design](../superpowers/specs/2026-11-25-phase5b-fixes-design.md); plan:
[Phase 5B fixes](../superpowers/plans/2026-11-25-phase5b-fixes.md); record:
[results.md](../experiments/phase5b/results.md), [root_cause.md](../experiments/phase5b/root_cause.md). Builds on
[ADR 0017](0017-slack-gate-absolute-allowance-and-infeasibility-fallback.md) (the gate and the infeasibility
fallback) and [ADR 0018](0018-tracking-model-in-b5-prediction.md).

## Context

F2 plans the base and arm 8 s ahead at 2.5 Hz; B5 tracks that plan at 10 Hz under its own constraints. After the
medium diagnosis (Phase 5A) most passage stalls lived at the hand-over. Phase 5B's root-cause pass found two causes.
F2 planned the base as nearly holonomic, so its plans slid sideways in the last 0.5 m before a passage. B5 read the
plan by arc length, so a turn on the spot had no arc and was either lost (a standstill) or compressed (contacts).
Slice 2 then asked whether the two layers' margins should differ.

## Options considered

- **How B5 reads F2's plan:** by arc length (before Phase 5B); by time only where the plan turns on the spot; by plan
  time throughout (chosen).
- **The margins:** F2 and B5 at the same 0.05 m (chosen); F2 plans wider (0.05 + 0.02 m) and B5 judges a plan by its
  own margin (`feasible_b5`, variant s2a); the same margins but B5 never falls back on F2's infeasible plans (s2c).

## Decision

- **B5 follows F2's plan by time** (`medium_speed_index: trajectory`, the default since checkpoint 1). Heading,
  posture, speed and the lag reference are read at plan time τ = age + k·dt; the lag reference is capped 0.3 m ahead;
  beyond the plan's samples B5 reads by arc. F2 samples its plan every 0.2 s of plan time as well as by arc
  (`sample_dt` 0.2). The two go together, and the session refuses a mismatch.
- **F2 plans the base as a skid-steer robot** (skid weight 5000), so its plans are drivable.
- **One margin.** F2's collision rows and B5's constraints both use 0.05 m for the arm
  (`margins.plan_extra_arm: 0.0`). B5 judges a plan by F2's status (`medium_feasibility: status`) and falls back to
  the route after 2 s of infeasible plans (`medium_max_infeasible_s: 2.0`).
- The planning extra, `feasible_b5` and `medium_feasibility: b5` stay in the code, off by default, for later
  experiments.

## Consequences

- Slice 1: gap stalls fell from 74 (Task 0) to 31 of 160, with no contact run and no standstill in any set. Door
  58/60, beam 20/20. Arrival is 1.23-1.25x slower (the last metre takes 5.4 s to 8.1 s).
- Slice 2, measured and rejected. With a 0.02 m extra, F2 flagged 12-16% of its cycles infeasible even with 0.116 m
  of room, and the cells with room fell from 115 to 99 of 120 (p = 0.0007). With the fallback off, nothing changed
  (115/120): B5's own gate held where it used to fall back.
- The remaining gap stalls are F2 going infeasible at 0.05 m in the two tightest gaps (0.48 m with 0.086 m of room,
  0.42 m with 0.056 m), not a hand-over effect.

## Revisit when

- F2's infeasibility in tight passages is addressed (posture switch timing, heading through the gap, the solver).
- B5's tracking error grows (a heavier payload, a faster profile), so that a planning buffer could pay for itself.
