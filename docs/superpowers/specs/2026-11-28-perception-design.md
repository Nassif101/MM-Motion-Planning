# Perception: lidar-perceived obstacles and workers in the known world (design)

Date: 2026-11-28, re-checked 2026-12-01 after 5B. Branch `perception` (rebased onto main 6bc7f2f: 5B merged as
1fcb578, the posture profile and F1/F3 closed, F2 stays). Status: brainstormed 2026-11-27/28, awaiting the user's
approval.

### Re-check after 5B (2026-12-01)

The code this design builds on did not change between 8a12cd2 and 6bc7f2f: `World`, `CollisionModel`, the routing
package, the plant's lidar, `LidarObservation` / `ObservationQueue`, and `Session::reset`'s `load_routing_inputs` call
(still without known additions). 5B changed F2, B5's configuration and the session's forks. What it changes here:

- **The comparison baselines are 5B's shipped defaults (`tilt_w200`):** R4 door goal 57/60, E3 gap 155/160, beam
  20/20, 0 contacts. The phantom gate (anti-goal 3) compares the perceived condition with given runs of the same code
  and defaults, rerun in this phase, not with these numbers.
- **F2 now reasons about passages from `World`'s boxes** (passage detection, commitment, the passage clearance term
  with its per-passage target, the inside side rule). Perceived boxes enter the same `World`, so these work unchanged,
  but only once a passage is perceived: the mapped range must cover F2's view (`horizon_s` 8 s at 0.8 of v_max, a few
  metres) with room to spare, and detection delay at passages is reported per cell.
- **No shared feasibility contract between router, F2 and B5** (found 2026-11-28 at the 0.90 m core doors; not fixed
  by the user's ruling). Perceived boxes can narrow a passage below what B5 executes (0.77 m robot + 2 × 0.12 m base
  margin) while the router still admits it. In the perceived condition such cases are expected as holds or stalls,
  counted as perception's cost and named in the results; fixing the contract is not this phase's work.
- **Voxel conservatism stacks on B5's base margin** (0.12 m, which already contains 0.08 m for Unity's lidar
  intrusion). Recorded as a known contributor to the perceived condition's loss in tight cells; the margin itself is
  not retuned here.

## Intent

Roadmap step 6. The framework's product claim is a ROS-free MPC + medium-horizon stack with **lidar-only perception**,
and the thesis asks (RQ3) "How can onboard lidar perception feed whole-body collision avoidance, including moving
workers, within the same hierarchy?" (contribution 3, claim I-18 PLANNED). Today everything the planners know comes
from the scenario as ground truth: the site map's boxes, the scenario's obstacles and the movers' true positions
(`MujocoPlant::update_world` feeds `World::update_mover` from the plant). The thesis introduction itself names the gap
this phase must close: where worker motion is predicted, "their states are given or measured by motion capture".

After this phase, anything the planners know beyond the **known world** can come through the plant's Livox Mid-360
model only, and the cost of that (passage lost, delay, safety stops) is measured against the given-information runs on
the same cells.

The known world (the site map plus scenario obstacles flagged known) stays the truth the planners plan against (user,
2026-11-27). Perception adds what the known world lacks. The pose of the robot stays the simulator's ground truth (the
experiments' declared localization assumption; SLAM is future work).

## Goals

1. Unknown static obstacles (a beam, a pallet, gate parts) reach the route planner, F2 and B5 through the lidar only.
2. Workers reach B5 and F2 through the lidar only, as tracks (position, size, velocity) on the existing mover
   interface, with B5's constant-velocity prediction unchanged. 5C's stop/reverse prediction later reads the same
   tracks in both conditions.
3. One independent whole-body stop check in front of every sent command (robot, arm and panel over a braking sweep).
4. Three run conditions on the same cells, so RQ3 is answered by a direct comparison:
   - **given**: today's behaviour, every scenario obstacle and mover as exact ground truth (the control condition);
   - **perceived**: obstacles flagged unknown and all movers are withheld from the planners and arrive only through
     perception;
   - **map error**: the plant moves a known box (e.g. the gap braces 1, 3, 5 cm into the gap) while the planners keep
     the known position; measures where trusting the map stops protecting the robot (user, 2026-11-27).
5. Payload occlusion at its minimum (user, 2026-11-27): the panel's own returns are filtered, the shadowed space counts
   as unobserved (never as free), and the runs count how often a worker or unknown obstacle sits in the panel's shadow.
   That count is the evidence the 2026-11-03 deferral asked for (commit 1d55a4f).

## Non-goals

- Occlusion-aware planning (preferring configurations that keep the view ahead clear): deferred since 2026-11-03,
  revisited only with this phase's occlusion count and 5C.
- An ESDF and sphere-based collision rows (approach B below): possible later from the same voxel layer.
- 5C's stop/reverse prediction, worker-aware panel positioning.
- SLAM, localization error, unknown maps; the ROS bridge (spec 3) and Unity's ROS scene; MoveIt's Octomap.
- Showing perceived boxes and tracks in the Unity plant viewer (a cheap later addition to the stream protocol;
  recorded as a follow-up, not built here).
- Multi-threaded perception (roadmap Section 6 item 3) unless the timing gate is missed.

## Anti-goals (the phase fails even if it "works")

Approved by the user 2026-11-27:

1. **The given condition changes.** With perception built and the given condition selected (stop check off), the
   reference logs stay byte-identical, as every task so far has checked.
2. **Contacts.** The perceived condition may lose cells as stalls, holds or timeouts, never as contact runs (0 contact
   runs, as at every gate so far). The map-error condition is a measurement, not a gate (my call, builder check): its
   offsets are meant to reach past the map-subtraction tolerance, so contacts there are the measured result.
3. **Phantom obstacles.** In cells with nothing unknown (the R4 door corpus, the known-gap cells), the perceived
   condition reaches the goal statistically as often as the given condition (Fisher's exact test, not worse at
   p < 0.05), and no perceived box is exported from the robot's own geometry or from known geometry.
4. **Worker ghosts.** After a worker has passed, nothing it left behind holds or blocks the robot (no persistent cells
   from a tracked worker).
5. **Label leaks.** The plant's ground-truth hit labels (`geom`, `cls`) never reach filtering, mapping, tracking or the
   planners (spec 2 Task 10's rule). They are allowed in validation and metrics only.

Accepted cost (user, 2026-11-27): the perceived condition may lose tight cells; that loss is reported as perception's
cost, not tuned away.

## Constraints

- C++ inside the ROS-free framework (`cpp-ros-packages`); tools stay Python. No ROS, no simulator types in the
  perception core (it consumes `mobile_manipulator_routing::LidarObservation`).
- Deterministic and bit-identical campaigns: simulation time only, stable ordering, perception run synchronously when
  the session drains a scan, its outputs applied after a fixed simulated latency (a measured-latency mode is a later
  option, as for F2).
- CPU budget (user, 2026-11-27): perception p99 ≤ 30 ms per scan on one core of the MacBook Air M4 (20 000 points per
  scan at 10 Hz). Timed in the campaigns, recorded per scan. The plant's ray casting (11.5 ms mean) is the simulator's
  and **not** part of the budget, as the thesis introduction states for the simulator. Ray-based free-space clearing
  over 20 000 rays is expected to be the largest cost; the builder may bound it (clearing range, a coarser clearing
  grid) and records the choice.
- Fanless host: never overlap Play mode with timed runs; ensembles with `caffeinate`.
- Judge every gate on perturbed-run ensembles, never single runs.
- Frozen baselines: changes to B5/F2 inputs go to the roadmap's comparability log; one final baseline run happens
  later.
- Livox blind zone: nothing below 0.2 m within 1.5 m of the sensor. The arm and panel are inside the field of view.

## Approaches considered

### How perceived space reaches the planners (user picked A, 2026-11-28)

F2 and B5 both consume `mobile_manipulator_mpc::World` (known boxes plus movers) through exact FCL distances between
the robot's and panel's primitives and the obstacle boxes; B5 keeps the 8 closest pairs per stage within 0.8 m, and its
diagnostics (`deepest_obstacle`, hull-corner rows, the E1 depth guard) are built on those box pairs.

- **A. Voxel layer exported as merged boxes into `World` (chosen).** Confirmed occupied voxels (about 5 cm) are merged
  into a small number of axis-aligned boxes with stable names and added to `World`. B5, F2 and the stop check need no
  new collision code; the given condition keeps its path untouched; boxes are conservative to the voxel size (the
  accepted cost). Risk: clutter making many boxes crowds the 8-pair budget; handled by merging and by measuring B5's
  `dropped_pairs`.
- **B. ESDF with sphere-based rows in B5 and F2 (rejected for now).** Literature standard (Voxblox, nvblox),
  clutter-independent queries, smooth gradients; but a second collision model in both planners, a sphere model of a
  thin panel that alone consumes the 0.056 m of room in the tightest gaps at 5 cm voxels, the largest change to frozen
  B5, and an ESDF update on the CPU budget.
- **Fitting one box per object (dropped).** A partly seen or non-convex pile gets a box that is too large (closes
  gaps) or wrong (its unseen back side); the large job the user did not want to require.

Reason for A: RQ3 is answered with the planners already tuned and qualified, so every difference between the given
and perceived conditions is perception's, not a new collision model's. The roadmap's "ESDF or voxel map" allows it.

### Safety check (user picked B, 2026-11-27)

- A. No separate check (B5's rows, slack gate and depth guard only): one failure path inside the optimizer.
- **B. One independent whole-body stop check (chosen)**: replaces both spec 2 Task 12's base-only guard and the
  roadmap's "3D safety check beside the collision monitor".
- C. Task 12 as written (base only, 3D later): does not cover the panel.

### Worker sources (user, 2026-11-27)

Both: given tracks (control) and lidar tracks (RQ3), feeding the same interface, so 5C's prediction serves both.

### Payload occlusion (user, 2026-11-27)

Minimum handling plus the shadow count (Goal 5); the method stays deferred for the 2026-11-03 reasons (level carry's
shadow lies above the panel's plane; overcaution risk; Li et al. 2024 p. 11 already state the problem). New since then
and the reason the count is worth taking: 5B's gap cells now pass with the edge-on panel (`vertical_carry`), the case
the deferral note says matters, and perceived workers can stand in its shadow.

## Design (decided parts)

### Pipeline, per drained scan

Input: Task 10's `LidarObservation` from the session's `ObservationQueue` (`Session::take_observations()`, cap 64,
out-of-order refused): points in the sensor frame per acquisition batch, each batch with its sensor pose and the robot
configuration (ground-truth base pose, joint encoders, rigid payload) at its acquisition time.

1. **Frame and stamp check first** (roadmap step 6's first task): fixtures that a known geometry seen from translated,
   rotated and moving (sweep-mode) sensor poses lands where it is in the map frame.
2. **Self-filter**: pose the robot's and the panel's collision primitives from each batch's configuration (the same
   primitive semantics as the plant/B5 models, not oracle hit classes) and drop points inside them plus a tolerance.
   Starts from spec 2 plan Task 11.
3. **Map subtraction**: drop points within a tolerance of known geometry (site boxes, known scenario boxes, ground).
   The tolerance is a parameter (initial value ~3σ of the lidar noise, 0.02 m → about 0.06 m); the map-error condition
   measures its consequence.
4. **Moving versus static**: the remaining (unexplained) points become either worker tracks or static evidence. A point
   set that a track explains never enters the persistent layer; a stopped worker (`v2_worker_stops_in_lane`) stays a
   track, not a wall.
5. **Persistent voxel layer** (map frame, about 5 cm, 3D over the robot's and panel's height band, within the lidar's
   useful range): confirmation, gap and decay (spec 2 Task 11's initial 2 / 1 / 10 s, simulation time). Free space is
   cleared only by rays that pass through it; missing, no-return and shadowed rays leave cells unobserved, never free.
   Stable cell ordering; validated monotonic observation times.
6. **Exports** (after the simulated latency):
   - to `World`: merged axis-aligned boxes of confirmed occupied voxels, stable names (`perceived/<id>`) so B5's
     per-pair state (depth-guard references) stays consistent between cycles;
   - to the route planner: an observed layer on the route grid (projected over the base-relevant band), kept separate
     from known static occupancy; confirmation and expiry update revisions and invalidate affected routes (Task 11),
     re-planning through the existing hold hook and the route-refusal retry;
   - tracks to `World::update_mover` (or `update_box` for full poses), named `track/<id>`, in place of the plant's
     ground-truth mover feed in the perceived condition.

### Tracks

Cluster the unexplained, non-persistent points; associate clusters between scans; estimate position, size and
velocity with a constant-velocity filter. The method is the builder's (see below); the contract is: B5 sees a track as
a mover box exactly like a given mover today, and ground truth is logged beside it for scoring.

### Stop check

Each 50 Hz cycle, before the command is sent: sweep the robot's, arm's and panel's primitives over the command's delay
(command age plus the arm command delay) followed by braking at the active profile's limits, against the known world,
the exported perceived boxes and the tracks predicted over the sweep. A failure (or the check being unavailable) holds
the robot and requests a re-plan; an intrusion at the present state or insufficient stopping room records an incident.
It applies to every command and fallback path and keeps the sent-command / arm-hold feedback contract. Its bounds are
derived from the profile and qualified on bounded MuJoCo braking and turn fixtures with a physics-rate contact
recorder (spec 2 Task 12's requirements, extended to the arm and panel). It has its own switch; the given condition's
byte-identical check runs with it off, and it is measured as a variant in every condition.

### Conditions and scenario format

- Scenario obstacles gain an optional `known` flag, **default true** (today's behaviour, so the given condition is
  byte-identical). The perceived condition withholds obstacles with `known: false` and all movers from the route
  planner, F2 and B5; the plant keeps them all.
- **Route sources (my call, builder check).** Cells run on one of three route sources today: recorded Nav2 routes
  (campaign A's cells: gate, low beams, door then beam), synthetic scenario routes (`corpus_e3_tight.json`) and
  generated lattice routes (`corpus_door.json`). Generated routes today see **no** scenario obstacles: `Session::reset`
  calls `load_routing_inputs` without `known_additions`.
  - In the given condition with generated routes, every scenario obstacle is passed as a known addition (ground truth
    to every planner, as the condition means). In the perceived condition only the known-flagged ones are. No existing
    reference log has scenario obstacles on generated routes (R4 has none), so anti-goal 1 is unaffected; the change
    gets a comparability-log entry.
  - The unknown-static cells of slice 1 run on **generated** routes, so the route grid's observed layer and route
    invalidation are exercised by the gating cells. The `e3_*` cells keep their synthetic routes (comparable with E3
    and 5B); there the route layer is not exercised and a re-plan request means a hold plus F2's own re-plan.
  - Recorded routes are not used in the perception conditions (they were planned by Nav2 with the obstacles visible).
- **Map error (my call, builder check):** a declared per-cell offset applied to the plant's copy of named known boxes
  only, run with perception on (it measures the subtraction tolerance) and the stop check off and on. Offsets span the
  tolerance (for example 1, 3, 5, 8, 12 cm against an initial ~6 cm) so the curve shows where protection ends.
- The condition is a run option recorded in each run's header.

### `World` inputs (my call, builder check)

`World` may gain additive inputs; the given condition's paths stay untouched (anti-goal 1), with a comparability-log
entry. Two are expected:
- a named static set beside `set_static`'s known boxes for the perceived boxes (no velocity, no mover jump/staleness
  logic; replaced per export, bounds precomputed as for the known boxes);
- a track input carrying the tracker's own velocity (B5's constant-velocity prediction is unchanged; only the velocity's
  source differs), with the tracker deciding when a track ends (a worker briefly occluded by the panel coasts in the
  tracker; World's 1 s staleness rule stays for given movers). "Track velocity error" is the velocity B5 uses.

### Measures

Gated: the anti-goals above, per slice. Reported, not gated: passage and time per cell in each condition; detection
delay (an unknown obstacle or worker first exported versus first in the field of view, from validation labels); track
position and velocity error against ground truth; stop-check trips and incidents; B5 `dropped_pairs`; the occlusion
count (per scan, the panel's shadow frustum from the sensor and panel poses, counting ground-truth workers and unknown
obstacles inside it within the lidar's range); the map-error curve over 1/3/5 cm; perception time per scan.

### Cells (my call; the builder may add)

Reuse `scenarios_site_v2.yaml`: unknown statics in `v2_low_beam_*`, `v2_door_then_beam_nav`,
`v2_gate_right_swing_nav` on generated routes (the slice 1 gate) and `e3_beam_*` on their synthetic routes (their
scenario obstacles flagged unknown in the perception corpus); workers in
`v2_worker_crossing_nav`, `v2_worker_late_crossing_nav`, `v2_worker_stops_in_lane_nav`; phantom checks on the R4 door
corpus and the `e3_gap_*` cells with the braces known; map error on the `e3_gap_*` cells. Cells where the panel hides
an obstacle or a worker are added if the occlusion count finds none occurring naturally.

## Slices (my call: compact vertical slices with a user checkpoint each)

1. **Unknown statics end to end**: frame/stamp check, self-filter, map subtraction, persistent layer, box export to
   `World`, the route grid's observed layer, the `known` flag and the perceived condition. Gates: anti-goals 1, 2, 3, 5
   on the unknown-static and phantom cells; timing recorded.
2. **Stop check**: braking fixtures and qualification, then the check on every command path. Gates: no change with it
   off; with it on, 0 contacts and trips reported in the given and perceived conditions.
3. **Workers**: moving-versus-static split, tracks, the perceived mover feed. Gates: anti-goals 2, 4, 5 on the worker
   cells; track errors and detection delay reported.
4. **Map error, occlusion count, timing and results**: the map-error condition, the occlusion count, the timing gate
   (p99 ≤ 30 ms per scan), results document, ADR 0022 (the perceived-space representation), roadmap and claims.

## Records

- ADR 0022: perceived space as merged voxel boxes in B5's world (approach A versus B), and the single stop check.
- Roadmap: step 6 rewritten from this design; the 2026-11-03 occlusion deferral note (commit 1d55a4f, only on
  `thesis-introduction`) ported to main's step 6; decision-log entries for the rulings of 2026-11-27/28;
  comparability-log entry for the `known` flag and the new conditions.
- Per-phase problem/cause/resolution table in the results document.
- Thesis: I-18 stays PLANNED until slice 4's results exist.

## Left to the builder

- Clustering, association and filter choices for the tracks; the moving-versus-static rule (for example ray-based
  free-space evidence, track speed, or both) as long as the ghost and stopped-worker cases pass.
- The voxel data structure, the box-merging algorithm and its limits on box count; the exact height band; the region
  kept.
- Initial values of the self-filter and map-subtraction tolerances, the confirmation/decay times and the simulated
  latency, each recorded with its reason and checked on the slice's ensembles.
- The stop check's sweep discretization and its incident thresholds within the qualified bounds.
- Ensemble sizes per cell, following the earlier phases' practice.
- Test structure (unit fixtures per pipeline stage, campaign fixtures per slice), following the existing packages.
