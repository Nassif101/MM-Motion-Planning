# ADR 0022: Perceived space as merged voxel boxes, one whole-body stop check, workers as tracks

Date: 2026-12-07. Status: accepted (design approved by the user 2026-12-01; approach A 2026-11-28, the stop check
2026-11-27; amended at checkpoints 2 and 3, 2026-12-06). Design:
[perception design](../superpowers/specs/2026-11-28-perception-design.md); plan:
[perception plan](../superpowers/plans/2026-12-01-perception.md) with its Amendment 1; record:
[results.md](../experiments/perception/results.md). Builds on [ADR 0019](0019-route-search-ports-smac-lattice.md) (the
route planner the route layer feeds) and [ADR 0021](0021-medium-b5-hand-over.md) (the F2/B5 hand-over it leaves as
it was).

## Context

RQ3 asks what the pipeline loses when the obstacles it was not told about come through the lidar, not from the
scenario. F2 (the medium planner), B5 (the whole-body MPC) and the route planner were tuned and qualified on a known
world: `mobile_manipulator_mpc::World`, boxes and movers, read through exact FCL distances between the robot's and
the panel's primitives and the boxes. Perception had to add what the map lacks without changing how the planners
collide, so that every difference between the given and the perceived condition is perception's. It also had to
answer for safety: B5's own rows, slack gate and depth guard are one failure path inside an optimizer.

## Options considered

- **How perceived space reaches the planners:** A, a voxel layer exported as merged axis-aligned boxes into `World`
  (chosen); B, an ESDF with sphere-based rows in B5 and F2 (rejected for now: a second collision model in both
  planners; a sphere model of the thin panel alone takes the 0.056 m of room in the tightest gaps at 5 cm voxels; the
  largest change to the frozen B5; an ESDF update in the CPU budget); fitting one box per object (dropped: a partly seen
  or non-convex pile gets a box too large or wrong).
- **Safety:** no separate check; one independent whole-body stop check (chosen); spec 2 Task 12's base-only guard
  (does not cover the panel).
- **Workers:** given tracks only; lidar tracks only; both, through the same interface (chosen: the given condition is
  the control, and 5C's prediction serves both).
- **The known map:** perceive everything; keep the scenario's known boxes as the map and perceive only what is flagged
  unknown (chosen).

## Decision

- **Known world plus perceived obstacles.** A scenario obstacle carries `known: false` when the planners are not told
  about it; the given condition, the ROS nodes and Unity ignore the flag. Known geometry stays the map planned against:
  lidar returns it explains within 0.06 m are subtracted, so known gaps keep their exact room.
- **Per drained scan** (`mobile_manipulator_perception`, ROS-free, no simulator labels): the self-filter removes the
  robot's and the panel's own returns (the collision primitives posed at each batch's configuration, 0.10 m); the map
  subtraction removes the known world's; the tracker takes worker-sized clusters (a moving one becomes a track, a still
  one static evidence after 2 s); the rest goes into a 5 cm voxel layer (confirmed after 5 hits over 2 s, cleared only
  by rays through a voxel, forgotten after 10 s in view without a hit). Confirmed voxels are merged into at most 64
  axis-aligned boxes with stable names and added to `World` (`set_perceived`), after a latency; the route planner gets
  the same layer as cells in its 0.02-0.60 m band. B5, F2 and the stop check need no new collision code.
- **Workers are tracks.** A track (`track/<id>`) reaches B5 and F2 as a mover with its velocity and never enters the
  voxel layer. It ends only when its space is seen free (no return inside its box and 5 rays through its core) or after
  10 s without a detection; a worker that stood still and walked off takes the voxels its standing confirmed along.
- **One stop check on every command** (`mmm::StopCheck`): the command's braking sweep (robot and panel, after the
  transport delay) against the known world, the perceived boxes and the movers; a refused command holds the robot.
  Against a mover a command passes when it is no worse than holding (no sooner into the margin or contact).

## Consequences

- Measured on the MuJoCo plant (results.md, "Phase summary"; both conditions with the stop check, 20 seeds): unknown
  statics 99/100 perceived against 100/100 given, beams 160/160 both, gaps 155/160 both, the door 54/60 both, workers
  54/60 against 55/60; 0 contact runs and 0 phantom boxes in every gated set; perception's p99 at most 18.5 ms a scan
  for the shipped code over the phase (13.7 ms in the final runs) against a 30 ms budget.
- **The map tolerance.** A known box off by less than the 0.06 m subtraction tolerance is corrected only partly and
  late (5 cm: perceived in 45 of 80 runs, mostly after 20 s; 8 of 80 perceived runs touch, 10 of 80 given); from 8 cm perception corrects the map (1 contact run in 160 at 8 and 12 cm,
  0.2 mm, where the map alone touches in 54 and 77 of 80). Known geometry near tight passages must be accurate to within
  the passage's room.
- **The blind window.** A new obstacle is no obstacle until the layer confirms it (2 s); a new worker until its track
  is born (about 1 s). A worker cutting in at 1 m/s from about 1 m that does not yield touches the robot through the
  lidar and not with ground truth (the stress cell, reported as perception's measured latency limit). Candidates handed
  to the stop check, or faster mover detection, would shorten it (future work).
- Boxes are conservative to the voxel and the merge; clutter could crowd B5's 8 pairs per stage (not seen in the
  corpus).
- **Payload occlusion stays at its minimum.** The panel's own returns are filtered and its shadow is unobserved, never
  free; the runs count who stood in the shadow: in the level carry pose a worker or unknown obstacle had a corner in
  it in 0.7-6.5% of the scans in range (an object on the floor cannot be hidden whole while the panel is above the
  sensor); a gap brace at panel height beside the edge-on panel had a corner in it in a fifth of the scans and was
  hidden whole in 6 of 400 runs, none touching it. Occlusion-aware planning stays deferred (2026-11-03).
- ESDF (option B) stays possible later from the same voxel layer.
