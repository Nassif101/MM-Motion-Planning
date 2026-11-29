# ADR 0021: The hand-over between F2 (medium planner) and B5 (whole-body MPC)

Date: 2026-11-27, amended 2026-11-28 and 2026-11-29. Status: accepted (checkpoint 2, user 2026-11-27: "go with A";
amended at checkpoint 3, user 2026-11-28: "A"; amended at Phase 5B's close, user 2026-11-29). Design:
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

## Amendment 2026-11-28: passage commitment (slice 3, checkpoint 3)

**Context.** An independent analysis of F2 (2026-11-27) found that the remaining gap stalls were not a margin problem:
F2's 8 s objective has no cost-to-go, so a plan that drives in with the panel face-on and ends at the brace face was
feasible and cheapest. The previous section's last consequence ("F2 going infeasible at 0.05 m in the two tightest
gaps") is superseded: the room existed; F2 committed to a posture that could not use it.

**Decision** (user, checkpoint 3, option A; `passage.commitment: true` in the shipped profiles):
- F2 detects the passage ahead (the route stretch where its comfort pose would conflict) and judges each plan that
  ends committed to it (within 1 m before it or inside it): its last posture must pass the rest of the passage within
  0.10 m of B5's margins, and its base must not end wedged (within the base margin of an obstacle and more than 0.3 rad
  off the route's heading). A plan crossing the whole passage is judged by its own collision rows.
- A committed plan that is blocked is not eligible while another feasible plan is; a blocked incumbent makes the next
  cycle try every pose seed, holding the base first, with the waiting incumbent's iteration share; an unjudged plan
  that does not move, chosen by the rule over a cheaper blocked plan, counts as waiting.
- The homotopy hysteresis compares labels without the passage class.
- The lead term (`weights.passage_lead`, toward a kept passable posture) stays in the code, off: every variant moved the
  door turn earlier but cost the R4 door goal (52-54/60 in three sets that measured a target the kept-posture bug kept
  re-taking, and 37/60 as designed once fixed), as did removing the comfort pulls.
- The switch is on in the three shipped profiles; the code default (`MediumConfig::passage_commitment`) stays false.

**Consequences.**
- Gap 155/160 (slice 1 129, Task 0 86); R4 door goal 59/60 (58); beam 20/20, all 20 without a side swing (14); no
  contact run; F2's cycle p99 within its cap; the 5 Hz profile runs.
- The 5 gap stalls left are in the 0.42 m cells; 3 of them went in with a passable posture and stopped on B5's side (its
  gate held or it fell back), 2 went in blocked.
- The door's half-turn is 2.40 s before the plane (Task 0 1.30 s, slice 1 1.78 s), short of the bar (about 3 s then; restated on
  2026-11-28 as 0.7 m before the plane, against 0.59 m here): an earlier
  arm turn overlaps the base's last turn in R4's 4 cm-a-side slot and wedges the base.
- The hallway first goal is 56/60 (slice 1 60/60): the switch moves the turn-around near R5's door mouth by a few
  centimetres on an arrival that was already marginal (0.15 m tolerance); the arrival line-up is the next step.
- Open: when every feasible plan is blocked, a blocked plan still drives in; reverse motion; a base-heading term before
  narrow doors.

## Amendment 2026-11-29: the passage clearance and the inside side rule (Phase 5B's close)

**Context.** In the user's viewer sessions the robot passed doors by tilting the panel back, and it turned the arm
late. Both follow from F2's cost. The cheapest posture that passes skims the frame at about 5 cm, although upright
keeps 28 cm at the same door. Every plan schedules its own turn late, and the weak carry pull (`weights.comfort`)
rewards the delay. Nearly all failures of the settings that turned earlier had the arm panned to the outside of the
route's turn.

**Decision** (user, 2026-11-29; on in the three shipped profiles, the code defaults off):
- `weights.passage_clearance: 200` with `passage.clearance_m: 0.15`: a hinge on the arm and panel's clearance while a
  plan passes a passage (its samples in it, and its last posture placed beyond its end). The target is capped per
  passage by the best room of any pose the planner knows, so a tight gap asks for no more than it can give. The pose
  list does not depend on the seeds offered.
- `passage.inside_side_rule: true`: at a passage after a turn, a feasible plan panned beyond 0.8 rad to the outside of
  the turn is not eligible while another feasible plan is. The rule is applied before the commitment rule.
- Both carry pulls keep their weights. `rule_w600` (the weak pull off, the term at 600) is the only setting on the
  door-turn bar (0.72 m); it costs gap runs (152/160, one contact run) and stays off.
- Off, kept behind their switches: the seed retry, the pan limit, the lead term, the inside side seed, slice 2, and
  Task 10 (the arrival step: built, not measured).

**Consequences.**
- The panel passes R4's frame at a median 0.100 m (0.053 m), 7 of 57 passes under 0.06 m (55 of 59); under the beam
  0.122 m (0.060 m). Gap 155/160 with no cell clearly worse; beam 20/20; no contact run.
- R4 door goal 57/60 (59; not significant on 60 runs); the failures are the crooked-door stop, a base problem.
- The door's half-turn is 0.64 m before the plane: the 0.7 m bar is not met at the defaults. The early turn is left to
  the whole-route posture profile ([spec](../superpowers/specs/2026-11-29-posture-profile-design.md)).
- F2's p99 at the door is 149 ms (119 ms) against a 210 ms limit.
- Open: the side rule has no bounded fallback and no scenario of its own (review I2), and it judges the whole plan, so
  it stops acting once the arm is already panned outside (I3).
- `docs/experiments/phase5b/medium_c7d.yaml` keeps the checkpoint-3 defaults.

## Revisit when

- A base-heading term before narrow doors lets the arm turn earlier without wedging the base (the door-turn bar: 0.7 m
  before the plane).
- Reverse motion, or a plan for the case where every feasible plan is blocked (a blocked plan still drives in).
- The arrival step (Task 10) changes how the base reaches a goal: recheck the hallway goals with the switch on.
- B5's tracking error grows (a heavier payload, a faster profile), so that a planning buffer could pay for itself.
- The whole-route posture profile replaces the per-cycle posture choice: recheck the clearance term, the side rule and
  the commitment rule with one plan per cycle.
