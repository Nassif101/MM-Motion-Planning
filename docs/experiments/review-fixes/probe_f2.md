# Probe: why F2 comes in beside the door's axis (2026-12-03)

After the door set (results.md, Task 6): at the approach pose (y = 12.95) the base faces the door but stands 0.10-0.12 m outside
of its turn, as F2 plans it. One F2 setting changed at a time, 6 runs each (seeds 12 and 13, the two that failed from the west,
in the three cells; realistic plant, `approach_r4.json`, the door set's flags without the timing), against the same six runs of
the door set. experiment_runs/review_fixes/probe/; settings: `probe_contour.yaml`, `probe_clearance.yaml`, `probe_speed.yaml`.
The user asked for it on 2026-12-03.

Medians (the upper of the two middle values) over the six runs; sideways and heading positive to the outside of the turn and back towards the axis:

| | Control | Contour weight 0.5 -> 5.0 | Clearance target 0.25 -> 0.15 m | Speed fraction 0.8 -> 0.6 |
|---|---|---|---|---|
| Sideways at the approach pose (m) | +0.098 | +0.019 | +0.158 | -0.004 |
| F2's plan there, 5-7 s ahead (m) | +0.186 | +0.067 | +0.216 | +0.073 |
| F2's plan there, under 2.5 s ahead (m) | +0.104 | +0.017 | +0.167 | +0.003 |
| Sideways at the mouth, y = 13.15 (m) | +0.084 | +0.026 | +0.121 | +0.007 |
| Heading at the mouth (rad) | +0.096 | -0.008 | +0.203 | -0.053 |
| Heading 0.45 m before the plane (rad) | +0.122 | -0.008 | +0.194 | -0.016 |
| Sideways at the plane (m) | +0.028 | +0.022 | +0.034 | +0.012 |
| Yaw-rate command, last 4 s before the pose (rad/s) | 0.35 | 0.31 | 0.35 | 0.24 |
| Time to R4 (s) | 33.6 | 34.7 | 33.7 | 41.5 |
| R4 reached (of 6), contact runs | 4, 0 | 5, 0 | 6, 0 | 6, 0 |

Run by run at the pose: control +0.02 to +0.12 m, contour -0.01 to +0.04, clearance +0.10 to +0.18, speed -0.03 to +0.01. Five of
the six runs come in nearer the axis with the contour weight and with the lower speed; the sixth (west, seed 13) was already at
+0.02 in the control and stays within 0.04 m. All six come in wider with the smaller clearance target.

Reading:

- **The clearance hinge is not the cause.** A smaller target makes the overshoot larger (0.098 to 0.158 m): it held the base in
  rather than pushing it out.
- **F2's balance of progress and contour on the arc is, by the speed and the contour setting alike.** At `speed_fraction` 0.6 the
  progress term asks for 0.18 m/s instead of 0.24 and F2 drives within 0.03 m of the route at the pose in every run; with ten times
  the contour weight, 0.019 m. Either way F2 slows on the arc instead of widening it.
- **Not the yaw-rate limit as such** (corrected after the Task 6 review; the first version of this note said so): the control's C1
  runs command the least (0.29 rad/s median of 0.4 allowed) at the lowest speed and overshoot most. The route's tangent over a
  0.6 m chord may add to it; not tested.
- The contour runs' one failure is below.

What it does not show: success rates (six runs; the two seeds were chosen because they failed, so some of the gain in the west
is regression to the mean), or what either setting does elsewhere. Both were changed for the whole run: the lower speed costs
8 s to R4 and a quarter more on goal 1 (east 105 to 134 s of its 150 s limit); the contour weight acts on every route.

**A second effect: an aligned base can turn away again.** The contour run that failed (C1, seed 12) passed the mouth 0.02 m beside
the axis and 0.08 rad off it, better than any control run. At y = 13.09 its panel was 0.063 m from the east jamb (the run beside
it, seed 13: 0.090 m at y = 13.01, the arm about 0.3 rad further on), and within 1.6 s the base turned left by 0.4 rad, against the
near panel-jamb distance, and stood crooked between the jambs; F2's plans then alternate between ok and infeasible and it does not
come free. The two west failures of the door set also arrive near the axis and turn away from it (results.md). One
run each way: a hypothesis, not a result. It fits the known late turn of the panel at this door (Phase 5B). A slower base leaves the
arm more time per metre, so the speed setting may help both effects; the probe cannot tell.

## What this suggests (for checkpoint 1)

1. Before any code: the whole door set with `probe_speed.yaml` (60 runs). It is the cheapest upper bound on what slowing down gives,
   at both effects. If it does not clear 58 of 60 on the R4 goal with no cell below 19, slowing down is not the answer.
2. If it does: slow down only where it is needed. F2's speed reference on the route bounded by its curvature, and possibly
   through the passage; off by default, gated on the door, gap and beam sets. Not the
   global setting: it costs 8 s to R4 and brings goal 1 from the east near its 150 s limit.
3. The contour weight alone is the weaker candidate: it acts on every route and one of its six runs got stuck.
