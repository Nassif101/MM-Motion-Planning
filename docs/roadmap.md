# MM Motion Planning: Phase Plan, Optimization Roadmap, and Design Decision Log

**Project:** Mobile manipulator carrying a bulky panel through construction-like environments  
**Purpose:** Living reference for the user and Codex. Preserve the agreed thesis architecture, baselines, optimization variants, implementation order, computational strategy, and literature-derived design choices.  
**Status:** Living document. Update it as phases are implemented, benchmarks are collected, or design choices change.

---

## 1. Thesis architecture in one picture

The final intended architecture is hierarchical:

```text
                         NAV2
                long-range base route
                         |
                         v
          MEDIUM-HORIZON OPTIMIZER
    reduced task space + compact trajectory
     base / payload foresight, several seconds
                         |
                         v
          LOCAL WHOLE-BODY MPC / QP
      short receding horizon, high update rate
        base + arm collision-aware correction
                /                   \
               v                     v
          base command            arm reference
           /cmd_vel                 |
               |                    v
               v               ros2_control
         Unity skid-steer       arm controller
```

The final system is **not** one giant long-horizon optimizer running at control rate. Computational feasibility comes from separating long-range routing, medium-range foresight, and short-range reactive whole-body control.

### Non-negotiable architectural principle

Exactly one component may have effective authority over `/cmd_vel` at a time.

- **Phases 1-3:** Nav2 Controller Server owns `/cmd_vel`.
- **Phases 4-6:** custom whole-body MPC owns `/cmd_vel`.
- MoveIt does not own `/cmd_vel` in the main architecture.

The Unity/base actuator interface remains `/cmd_vel -> skid-steer actuator`; the planner changes above it.

---

# 2. Development phases

## Phase 0: Low-level simulation/control foundation

### Goal
Freeze a believable simulator/controller foundation so the thesis can focus on planning rather than repeatedly reopening actuator-control work.

### Existing/accepted decisions

- Mobile base: skid-steer / differential-drive-style platform.
- Manipulator: 6-DOF arm.
- Unity remains the initial simulator, but ROS 2 interfaces should remain simulator-agnostic.
- `ros2_control` is used for the arm-side control interface.
- Arm gravity should be enabled in Unity rather than permanently disabled.
- Arm must hold its commanded configuration while the base moves, as a real mobile manipulator would.
- Gravity feedforward is a possible later enhancement, not a hard requirement for initial controller qualification.
- Freeze the low-level arm controller once it is sufficiently tested. The thesis research contribution is the planner, not endless joint-controller tuning.

### Performance rule
A future real robot may use a ~1000 Hz low-level servo/controller while the optimizer runs more slowly. In Unity, however, a nominal 1000 Hz control calculation only has physical meaning if physics integration/actuator updates support it. Do not confuse controller-thread frequency with actual simulated plant update frequency.

---

## Phase 1: Plain Nav2 base navigation, fixed arm, fixed footprint

### Research purpose
Establish a conventional mobile-base navigation baseline before manipulation changes the geometry.

### Robot state

- Arm remains fixed in a known transport pose.
- Payload is absent or represented by the fixed conservative footprint appropriate to the experiment.
- Current configured footprint in the `nav2-setup` work is approximately 1.2 m x 1.2 m and should be preserved as an explicit baseline until changed intentionally.

### Current repository status before full Phase 1
The current Nav2 work already has static map export, Map Server, Planner Server, NavFn/A*, global costmap, StaticLayer, and InflationLayer. It is a planner-only smoke-test rather than complete autonomous navigation.

### Add for full navigation

- `/odom` as `nav_msgs/Odometry`, including pose and twist.
- Controller Server.
- Local rolling costmap.
- Filtered Livox point cloud input.
- VoxelLayer or appropriate live obstacle representation plus InflationLayer.
- Self/payload/height filtering so the lidar does not treat the robot itself as an obstacle.
- BT Navigator and Behavior Server for ordinary `NavigateToPose` behavior/recovery.
- Complete lifecycle integration.

### Nav2 responsibilities

- Long-range global route from the known static map.
- Local path following and obstacle response.
- Replanning/recovery through its navigation stack.
- Initially keep the exported global map static while live Livox observations primarily feed the rolling local costmap.
- Treat transient workers/carts as local reactive obstacles. If a blockage persists and invalidates the route itself, later provide global-planner awareness through an appropriate global obstacle/custom layer or tracked blockage representation; otherwise repeated global replans against an unchanged static map may simply return the same blocked route.
  - *2026-09-30:* confirmed: with the static-only global costmap, all three controllers failed both the static-obstacle detour (scenario 2) and the persistent blockage (scenario 7), 0/18. An opt-in STVL obstacle layer in the global costmap (`global_obstacles:=true`) made both succeed, 18/18, without regressing open space or the 1.30 m gate (docs/experiments/nav2-navigation). It is the navigation default from 2026-09-30; `global_obstacles:=false` keeps the Phase 1 baseline.
  - *2026-10-01:* the live layer made a crossing worker (scenario 3) a global obstacle and cost 4 of 10 runs; the global costmap now marks only obstacles observed for 2 s (`PersistentObstacleLayer`, `global_obstacles:=persistent`), which passed scenarios 2, 3 and 7 in all 27 runs (docs/experiments/nav2-navigation). Transient workers stay local obstacles; blockages still change the route.

### Controller baselines worth preserving

1. **DWB** as a conventional local dynamic-window baseline.
2. **Nav2 MPPI** as a stronger predictive base-only controller baseline.

Regulated Pure Pursuit may be used for bring-up/path-following qualification, but DWB and Nav2 MPPI are more interesting final comparisons for obstacle-rich navigation.

### `/cmd_vel` owner
**Nav2 Controller Server.**

### Phase 1 measurements

- global planning success/failure,
- path length,
- planning latency,
- controller tracking error,
- static obstacle clearance,
- live obstacle avoidance,
- recoveries/replans,
- traversal time,
- CPU and memory usage,
- local costmap update latency.

---

## Phase 2: Nav2 base navigation + MoveIt arm planning

### Research purpose
Create a decoupled mobile-manipulation baseline: Nav2 handles base navigation, MoveIt handles arm collision-aware planning.

### Architecture

```text
Nav2 global/local navigation -> /cmd_vel -> base
MoveIt MoveGroup planning -> arm trajectory -> ros2_control/JTC -> arm
```

### Accepted design choices

- Prefer standard MoveGroup planning for the baseline.
- MoveIt Servo is optional as a comparison or experiment, not the main architecture.
- MoveIt provides FK/IK, joint limits, PlanningScene, self-collision checks, environment collision checking, and trajectory planning.
- The carried panel should be represented as an attached collision object once grasped.
- Keep MoveIt collision geometry and the Nav2 2D footprint as distinct abstractions.

### Limitation deliberately exposed by this phase
MoveIt may know the arm/panel is safe in 3D while Nav2 still sees only a fixed footprint. This mismatch motivates Phase 3.

### Implemented B3 baseline (2026-10-03)
Decided in the Phase 2 design discussion ([spec](superpowers/specs/2026-10-02-phase2-moveit-b3-design.md), [ADR 0009](adr/0009-moveit-panel-reconfiguration-baseline.md)):

- The base stops and MoveIt plans a collision-free reconfiguration (no arm motion while driving; Phases 4-5 cover that).
- Goals are computed panel poses (panel centre in `base_footprint`, with tolerances) or named SRDF states, given as scripted steps of a `task: mission` scenario.
- Nav2 keeps a fixed footprint while driving; `ReconfigurePanel` switches between the named profiles at standstill after checking that the planned and the measured robot + panel projection fit, and also resizes the collision monitor's stop and slowdown zones.
- MoveIt's world is the known geometry (exported Unity boxes inflated by 0.05 m, scenario boxes, a floor raised to the 0.15 m panel clearance). A lidar Octomap scene source exists (`--scene-source octomap`) but is not usable yet: MoveIt's Octomap misrepresents a box the lidar sees fully (open decision below).
- Missions: `narrow_gate_mission` (scenario 5 at 1.05 m), `wide_gate_mission` (1.30 m), `constrained_reconfiguration_mission` (scenario 6: a box blocks the qualified straight transition, so MoveIt must find another path). Results: [docs/experiments/moveit-arm](experiments/moveit-arm/README.md).

### `/cmd_vel` owner
**Nav2 Controller Server.**

---

## Phase 3: Nav2 + MoveIt + dynamic configuration-dependent footprint

### Research purpose
Implement and reproduce the dynamic-footprint idea from:

**K. Sagar, P. Long, C. G. Santiago, “Convex-Hull Based Dynamic Footprint of Mobile Manipulators for Collision-Safe Navigation in Nav2,” CoDIT 2026, pp. 2872-2878, DOI: 10.1109/CODIT70676.2026.11630999.**

### Paper idea
At each update:

1. Obtain current arm configuration.
2. Project mobile base + manipulator geometry onto the ground plane.
3. Include the grasped payload projection for this thesis.
4. Compute a convex hull of the projected geometry.
5. Publish the changing polygon to Nav2's costmap footprint topic.

The paper describes both lightweight geometric/link approximations and higher-fidelity URDF collision-geometry projection. The reported concept is designed to update Nav2 without rewriting the navigation stack.

### Project adaptation
For this thesis, compute the current 2D projection of:

```text
base + arm links + rigidly attached panel
```

and update the Nav2 footprint.

### Critical limitation
This solves:

> “What shape does the robot occupy now?”

It does **not** solve:

> “What arm/panel configuration should the robot adopt several metres in the future so a route becomes feasible?”

A current dynamic footprint can still cause Nav2 to reject a corridor that would become feasible after future panel reorientation. Future configuration-dependent feasibility is the motivation for whole-body and medium-horizon planning.

### Global planner note
NavFn is useful for initial baseline qualification but has limitations for orientation-dependent non-circular geometry. Smac State Lattice is a later candidate for a skid-steer/non-circular footprint baseline because it reasons in SE(2) with kinematic structure. This still does not add arm joint configuration to the global state.

### `/cmd_vel` owner
**Nav2 Controller Server.**

### Design constraints for later phases (2026-10-04)
- Build the footprint projection (base + arm + panel from the joint state) as a library independent of Nav2: the Phase 4 MPC needs the same geometry as continuous collision constraints, evaluated far more often.
- Keep one source of world geometry (the exported Unity boxes plus scenario obstacles, including overhead ones) read by Nav2's map, MoveIt and later the MPC, so every phase sees the same course.
- Keep the mission task, runner and scoring controller-agnostic so B4-B6 and arbitrary demo goals plug in without rework.

### Phase 3 comparisons

- fixed base-only footprint,
- fixed conservative base+payload footprint,
- dynamic convex-hull footprint,
- optional geometric approximation versus URDF/collision-geometry projection.

Record collision rate, false infeasibility, path length, clearance, footprint-update cost, and controller behavior near narrow passages.

### Implemented B4 baseline (2026-10-04)
Decided in the Phase 3 design discussion ([spec](superpowers/specs/2026-10-04-phase3-dynamic-footprint-design.md), [ADR 0010](adr/0010-dynamic-footprint-ownership.md)):

- Phase 3 is an implementation and qualification phase: B4 is `--footprint-mode dynamic` on any scenario (a short regression on the B3 missions, no B3 rerun campaign, no new B4 missions); the later phases run B4 on their own scenarios. The arm still reconfigures only at standstill.
- `mobile_manipulator_geometry` (no ROS graph) holds the robot model, ground projection, convex hull, exact outward offset (0.02 m; not the paper's centroid push) and the mesh and disc footprint models; `dynamic_footprint_node` publishes the padded hull at 20 Hz on a change above 0.01 m and is the only owner of both costmap footprints and the collision monitor zones (`footprint_mode` static / profiles / dynamic, checked before every run). In dynamic mode `ReconfigurePanel` checks the planned and measured hull against the global costmap (`HULL_IN_COLLISION`).
- Results ([docs/experiments/dynamic-footprint](experiments/dynamic-footprint/README.md)): regression 8/9 B3 missions with RPP, no contact (the failure is the 1.05 m throat stop); footprint strategies (paper Table III analogue, 60 drives): base-only 12/20 with 5 collisions, enlarged (`home`) 20/20 with 11 m detours where vertical carry fits, dynamic 17/20 with no collision (its 3 failures are throat aborts at base-only's rate); update cost 11 µs per evaluation, 43-61 µs per node tick (paper 689-857 µs); the disc model gives the same hull as the mesh model with this panel.
- Found on the way: in `home` the cantilevered panel sways `wrist_1` by up to 19 mrad while driving, so the hull republishes 7-8 times per drive (open decision below); NavFn checks only an inscribed circle and can open the 1.05 m gate for a hull a few millimetres narrower than the profile; Nav2's footprint padding leaves exact-zero coordinates unpadded.

---

## Phase 4: Replace MoveIt as the main motion planner with local whole-body MPC/QP

### Research purpose
Introduce continuous coordinated base-arm motion rather than two separate planners.

### Core state and control concept
A first kinematic formulation may use approximately:

```text
state x = [x_base, y_base, yaw_base, q1 ... q6]
control u = [v, omega, qdot1 ... qdot6]
```

The rigid panel pose is derived from base pose + arm forward kinematics + fixed grasp transform. Do not create independent payload DOFs unless the grasp itself is modeled as flexible.

### Environmental input after MPC enters

Measured limits of the Nav2 stack that the MPC should not inherit (Phases 1-2, 2026-10-04):

- **Costmap quantization.** At 5 cm cells, obstacle cells reach 0.05-0.10 m into a passage (cell quantization plus lidar noise); in the 1.05 m gate that leaves a centred vertical-carry robot 0.02-0.04 m per side. Tight clearances should come from the MPC's own representation (ESDF or exact known geometry), not from the Nav2 costmap; Nav2's resolution stays unchanged for the baselines.
- **Global plan shape.** The Smac Lattice plan S-bends through narrow passages depending on the start pose (17 % of plans through the 1.05 m gate, up to 0.10 m; open decision resolved 2026-10-03). Treat the Nav2 path as a route or corridor and let the medium-horizon layer and the MPC choose the line through tight spots; tracking it tightly would inherit the bend.
- **Yaw breakaway from rest.** The base does not start turning below 0.07 rad/s (0.0375 m/s linear). RPP clamps its in-place turn to the measured yaw rate plus 0.04 rad/s, so from rest it never starts and Nav2 aborts (open decision 2026-10-06, docs/experiments/nav2-navigation). The MPC must model the deadband or command at least the breakaway when it starts from rest; a rate limit applied to the measured velocity stalls the same way.
- **Compute.** Unity and the full stack run at a real-time factor of 1.00-1.04 on the development machine; the Nav2 controllers use about 6 % (RPP), 30 % (DWB) and 35-60 % (MPPI) of a core, `move_group` 3-16 % per reconfiguration, and the Octomap updater degraded arm tracking (arm-tracking CPU headroom, open decision). Measure the MPC budget against this when the solver is chosen.

Do not discard the useful Nav2/perception infrastructure when replacing the Nav2 local controller. The local MPC may consume an appropriate local costmap representation or, preferably for 3D arm/payload constraints, an ESDF/SDF or other obstacle representation produced from the same filtered perception pipeline. Nav2 remains infrastructure and long-range routing; the custom MPC replaces only local command authority.

### Main local MPC objective terms

- follow Nav2 global/reference path,
- track medium/reference state when Phase 5 exists,
- maintain obstacle clearance for base, arm, and panel,
- obey nonholonomic/skid-steer base constraints,
- obey joint position/velocity/acceleration limits as modeled,
- smooth control and state changes,
- maintain favorable arm configurations/manipulability if useful,
- avoid unnecessary arm motion and return toward a default transport posture where appropriate.

### Initial formulation
Start with a **linearized/LTV QP MPC**, not a complicated nonlinear formulation immediately.

At each cycle:

1. Warm start from the previous predicted trajectory.
2. Linearize dynamics/kinematics and collision-distance constraints around the nominal trajectory.
3. Solve one convex QP.
4. Apply the first control.
5. Shift the previous solution and repeat.

This is conceptually close to one-step SQP / sequential convexification / real-time iteration, depending on exact formulation.

### Why this is related to nonlinear SQP-RTI
SQP handles nonlinear problems by repeatedly linearizing/quadratizing and solving QP subproblems. SQP-RTI deliberately performs one real-time SQP iteration per control instant instead of fully converging each sample. Therefore the project's linearized QP MPC is not philosophically opposite to SQP-RTI; it is a simpler point on the same successive-linearization family.

### Key literature baseline

**Y. Wang, R. Chen, M. Zhao, “Whole-Body Model Predictive Control for Mobile Manipulation with Task Priority Transition,” ICRA 2025, DOI: 10.1109/ICRA55743.2025.11127515.**

Relevant lessons:

- whole-body MPC on a nonholonomic mobile manipulator is practical,
- average reported computation cost is about 4.3 ms,
- the reported architecture runs the optimizer at 100 Hz while lower-level control runs at 1000 Hz,
- SQP with Real-Time Iteration is used to keep nonlinear MPC reactive.

Do not treat these numbers as guaranteed for this project; use them as evidence that the target architecture is computationally credible.

### MPC frequency targets

- Bring-up: 20 Hz if needed for debugging.
- Main target: 50 Hz.
- Stretch/final design target: **100 Hz** if p99 timing and deadline behavior permit.

A 100 Hz optimizer has a 10 ms cycle budget. Use p95/p99 and deadline misses, not just mean time.

Prediction discretization does not need to equal optimizer frequency. A 100 Hz solver can predict with coarser time intervals over a 1-3 s horizon.

### `/cmd_vel` owner
**Custom whole-body MPC** (implemented as B5: it is the single upstream publisher into the collision monitor, which remains the only `/cmd_vel` publisher, [ADR 0011](adr/0011-wholebody-mpc-command-ownership.md)).

Disable/bypass Nav2 local controller output as command authority. Nav2 remains a source of the global/reference path.

### Arm command path
MPC outputs joint references/velocities appropriate to the selected `ros2_control` interface. Retain the tested JTC/arm-control pipeline unless measurements show that a streaming controller is necessary.

### Implemented B5 baseline (2026-10-13)
Decided in the Phase 4 design discussion ([spec](superpowers/specs/2026-10-11-phase4-wholebody-mpc-design.md), [ADR 0011](adr/0011-wholebody-mpc-command-ownership.md)); results in [docs/experiments/wholebody-mpc](experiments/wholebody-mpc/README.md):

- **Architecture.** `mobile_manipulator_mpc` (C++): a CasADi-generated kinematic model (unicycle base, six arm joints, panel), a stage-wise LTV QP (horizon 20 x 0.1 s) solved by OSQP behind a solver-agnostic interface, exact FCL distances between the URDF collision primitives (plus the panel box) and the known boxes, linearized through the whole kinematic chain, and `wholebody_mpc_node`, a `FollowPath` action server in its own process. `navigation.launch.py controller:=wholebody` keeps the planner server, behaviour tree and recoveries, drops `controller_server` and `velocity_smoother`, and sends the base command into the collision monitor's input (still the only `/cmd_vel` publisher, ADR 0006). The arm gets the predicted joint trajectory every cycle on the existing JTC.
- **Unscripted is the primary result.** The MPC chooses the arm configuration itself on every scenario: a posture preference blends continuously between `home` and `vertical_carry` by the clearance `home` would have along the horizon, and the collision constraints adjust from there. Scripted panel references from the B3 mission steps exist only as a labelled control row (`--references scripted`).
- **Safety layer.** `footprint_mode: wholebody` (ADR 0010 amendment): base-only costmap footprints and stop zone, a slowdown zone that is the hull swept by the MPC's predicted configurations, lidar points 0.05-0.60 m. B4 gains the grow-only footprint rule.
- **Prerequisites measured** (arm qualification): the arm path error stays under 0.10 rad up to a CPU load of 10 busy threads (the whole VM); combined arm and base motion qualified at 0.60 rad/s and 0.61 rad/s^2 (`wholebody_arm`); `wrist_2` bounded to 1.77 rad; JTC streaming works at 20 and 50 Hz when each trajectory starts at the commanded reference and ends in a braking tail.
- **Results** (campaign 2026-10-12/13, 143 runs in 45 cells, B5 at 50 Hz, no robot-environment contact in any run):
  - Phase 1 driving scenarios: B5 23/24 against RPP 22/24, DWB 22/24, MPPI 12/24. From a `home` start B5 raises the panel by itself and drives the 4.65 m line through both gates (37.7 s and 32.5 s) where RPP and DWB detour 11 m (44-45 s) and MPPI is 0/3.
  - B3 missions as one drive (route start to goal, arm moving, no standstill): 9/9 unscripted and 9/9 scripted, 8.5-11.8 s faster than B4 and 10-14 s faster than B3 RPP (not like for like: B3/B4 stop and reconfigure).
  - Overhead course (gate, then a beam at 1.70 m, then a 90 degree turn): B5 3/3 and 3/3 with a worker, passing under the beam in transit with the panel descending; B1/B2/B3/B4 fail by construction (the 0.05-2.0 m costmap band forbids the lane under the beam; B1/B2 also meet the beam outside the lidar's range). B5 knows the scenario boxes, so this compares knowledge as much as control.
  - Worker scenarios: `worker_stops_in_lane_nav` 3/3 (detour, 0.07-0.15 m from the worker); `worker_late_crossing_nav` **0/3**, a deadlock with the worker in the lane (open decision).
  - Timing at 50 Hz: p99 of the cycle 10.6-14.9 ms in the cell medians (period 20 ms), 49 of 54 runs under the period; the exceptions are two of the three late-crossing runs and the three scripted constrained-mission runs, with sustained collision slack. The MPC used 27-44 % of a core in the campaign (43-47 % in the fix-round rate probe). Free drive from RViz: 4/4 goals, including one behind the robot (the MPC starts the turn from rest at the breakaway).
- **Found on the way.** Streaming only the plan's stages re-anchored the JTC reference on the measured joints every cycle, so a gravity-loaded joint crept (ruling R24: stream from the commanded reference). The collision monitor's slowdown zone halves B5's command for 79-93 % of the moving time in the gate drives, while the MPC assumes the unscaled command. 17 of 60 B5 runs had a 3D clearance between 0.030 and 0.046 m, below the 0.05 m margin, without contact. Final errors sit at the goal tolerance (0.145-0.150 m in 51 of 56 successes). One unscripted narrow-gate run was held 75 s by the stop zone on an off-centre route; the Smac plan, not the MPC, caused it.

### Items carried from the Phase 4 design (2026-10-13)
- CasADi symbolic model with generated C code: done in Phase 4 and shared with a later B6.
- A Bézier-parameterized local MPC (Du et al.) is a Phase 6 ablation against the stage-wise LTV QP, to be discussed again with B5's numbers in hand.
- Li et al.'s flat-output yaw and Du et al.'s axis-angle panel orientation go to Phase 5 (medium-layer representation).
- Moving obstacles with prediction join the Phase 5 conditional-computation trigger list (see the `worker_late_crossing_nav` open decision).
- Perception baseline (distance field from the lidar in place of the known boxes) together with a 3D safety check beside the collision monitor: unscheduled; the MoveIt Octomap fault stays open and gates perceived obstacles.
- Actuation rate: the controller manager and Unity physics run at 50 Hz, so an MPC above 50 Hz only shortens the state-to-command latency (Phase 4B).

---

## Phase 4B: MPC performance qualification before medium horizon

Do not stack Phase 5 on an unmeasured Phase 4.

Benchmark:

- N = 10/15/20/30 or other justified horizons,
- 20/50/100 Hz optimizer rates,
- collision-model fidelity,
- warm start on/off,
- QP solver choice,
- prediction-grid spacing,
- solver status/failure handling.

If MPC p99 is already near its deadline, optimize it before adding medium-horizon computation.

Inputs from Phase 4 (2026-10-13): the controller manager and Unity physics run at 50 Hz, so an MPC above 50 Hz only shortens the state-to-command latency; compare 20 and 50 Hz on the cells where the campaign's R26 conditions failed (open decision: MPC rate); the 20 Hz and 50 Hz cycle times in the campaign are not shorter at the slower rate (median 7.6 against 5.2 ms), so the host's clocking is a candidate worth measuring. Two B5 behaviours to revisit with the sweep: (a) a cancel or a planner failure steps the base command to zero in one cycle (the node sends zero and resets the controller's sent command), where B1-B4 ramp down through the velocity smoother, which B5 does not run; (b) the arm's stage-0 u_prev in the QP is the command the controller clamped and sent, not the velocity v0 of the streamed spline at point 0, so the smoothness and rate rows of stage 0 can be off by up to qdd_max dt per joint. *Both done in Phase 4B-A (below): the stop ramps down, and the arm's u_prev is the streamed reference's velocity, sampled once per cycle and clamped.*

Phase 4B is split in two (user decision 2026-10-18): **4B-A**, behaviour fixes, then a rerun and the freeze of B5; **4B-B**, the performance sweep above on the frozen formulation.

### Phase 4B-A outcome (2026-10-22)

[Design](superpowers/specs/2026-10-18-phase4b-a-b5-behaviour-fixes-design.md) · [results](experiments/wholebody-mpc/phase4b-a.md) · B5 frozen at the tag `b5-frozen-2026-10-22` (`ae3f640`).

What changed, in `footprint_mode` `wholebody` only:
- **Safety envelope.** StopZone base hull + `padding_m` 0.02 + 0.02 m (was + 0.05), no SlowdownZone, FootprintApproach kept.
- **Base margin.** The MPC's base margin is 0.12 m (padding 0.02 + StopZone 0.02 + measured lidar intrusion 0.08 m).
- **Executed-command feedback** and a stop ramp.
- **Blocked detection.** A hold, then FollowPath fails after 3 s without motion.
- **Mirrored tight poses.** `vertical_carry_right` was qualified 21 of 24; the 50 Hz all-joint stream is a commanded panel/upper-arm contact (B5 has no panel-vs-arm rows).
- **Side picker.** It scores the first-conflict window, a clearance guard against comfort, and a rigid probe along the route up to 6 m ahead when both sides are eligible.
- **Collision-checked arm braking hold.**
- **Slack weights.** The slack of arm and panel rows already inside their margin is weighted 30 times.
- **Arm stream.** One reference sample per cycle, clamped, and arm control as a stale-state input.

Exit campaign (42 runs on the frozen code):
- No contact; V1 15 of 15; right swing 3 of 3; zero arm-reference sign flips.
- **V2 17 of 20.** The failures:
  - the late crossing, deferred;
  - one R4 run in the crooked-door dead end (R4 extra runs 2 of 2, store S 3 of 3);
  - the gravel goal stop. The two terrain scenarios were then removed (V2 19 scenarios, on featureless ground for now; 21 with the two low-beam demonstrations added after the freeze).
- **Clearance.** Four runs below the 0.045 m criterion (scripted constrained 0.0325 / 0.0446 m, store S 0.034 / 0.042 m). The criterion is kept and the fix goes to 4B-B.
- **Narrow gate.** The symmetric gate swung right in 2 of 3 runs; either side is accepted.

The user ruled on every failed criterion (results file).

Found on the way:
- **A Task 4 regression.** The QP's arm starting velocity and the stream's first point came from two readings of the spline, up to 40 ms apart. Their sign disagreement made the plans alternate until a 2.13 rad/s target was rejected, arm control stopped and the panel touched a shelf. Fixed: one reading per cycle, clamped, and the arm-control guard.
- **The lag check.** It did not explain the clearance shortfall (24 of 24 runs).
- **R4's first abort** was first blamed on the side choice (a window tie taken to the turn side). The final campaign does not confirm it: both R4 aborts, with a right and a left swing, stalled in the same crooked pose in the throat, and a right swing succeeded. The route probe stays (user decision 2026-10-19); its benefit at R4 is unproven live.

### Handed to Phase 4B-B (2026-10-22)

- The MPC rate (open decision 2026-10-13), horizon, grid, solver (OSQP against HPIPM / partial condensing), warm start, collision fidelity and failure handling; B6 go/no-go; F4 before Phase 5; V2 timing at 50 Hz on the frozen formulation.
- 3D clearance below the 0.045 m criterion: a second QP iteration per cycle (the linearization error), rechecked on the scripted constrained mission and store S's turn on the spot.
- Panel-against-arm-link collision rows (the `vertical_carry_right` stream finding).
- The arm stream's rate bound: one sample per cycle converges at 50 Hz, rings (damped) at 20 Hz, alternates below about 15 Hz; keep the sweep at or above 20 Hz or re-check.

### Phase 4B-B outcome (2026-10-24)

[Design](superpowers/specs/2026-10-22-phase4b-b-performance-sweep-design.md) · [results](experiments/wholebody-mpc/phase4b-b.md) ·
[Phase 4B-C](experiments/wholebody-mpc/phase4b-c.md) · B5 re-frozen at the tag `b5-frozen-2026-10-24`.

What changed (installed `wholebody_mpc.yaml`; the frozen predecessor is `test/data/frozen_wholebody_mpc.yaml`):
- **Solver.** HPIPM, one QP per cycle, N 20 at dt 0.1 s ([ADR 0013](adr/0013-mpc-solver-iterations-and-rti.md)).
- **Rate.** 50 Hz is B5's default (launch and runner). Every B5 run names its rate.
- **Collision.** Panel-against-arm-link rows (`collision.self_rows`). The arm/panel margin stays 0.05 m: 0.065 m
  stalled the 1.05 m doors.
- **Unity arm.** Gravity and motion feedforward, on by default; no setpoint preview; no arm stream lead
  ([ADR 0014](adr/0014-arm-actuator-feedforward.md)).
- **New tools.** The offline replay bench (`mpc_replay`, `tools/mpc_sweep.py`) and a golden test pinning the frozen
  B5.
- **Phase 4B-C switches, off by default.** Mid-stage collision rows, a dense arm stream, an arm/panel gate tolerance
  and an entry slack weight. They fix the plan layer of the clearance shortfall, but not the measured clearance.

Campaign 2 (34 runs):
- **Timing.** MPC p99 3.5-9.1 ms, misses below 0.1 %.
- **Arm.** Arm tracking within 0.034 rad and zero arm-reference sign flips.
- **Success.** 30 of 34. The R4 and store S failures are the crooked-door dead end (2 of 3 each). The late-crossing
  worker deadlock is the known limitation.
- **One contact.** A 1.1 mm contact with a worker that reversed and stopped (constant-velocity mover prediction;
  the frozen B5 plans identically).
- **Clearance.** Four runs below 0.045 m: the scripted constrained cell 0.028-0.044 m and store S 0.043 m, in the
  execution layer.

The user accepted the contact and the clearance runs as documented limitations (2026-10-24).

---

## Phase 5: Medium-horizon foresight + local whole-body MPC

### Research purpose
Give the planner enough foresight to start reorienting the panel before a future narrow passage while preserving a fast reactive local controller. The intended medium layer remains a continuous trajectory-optimization layer in the TrajOpt/SCP family conceptually, regardless of which compact trajectory representation is ultimately selected.

### Final hierarchy

```text
Nav2 global route
      |
      v
Medium-horizon optimizer
      |
      v
Local whole-body MPC
      |
      +--> /cmd_vel
      +--> arm references
```

### Key design choice: reduced task space
Do not automatically optimize dense `[x, y, yaw, q1..q6]` samples far into the future.

The medium layer should primarily decide what must be known early, for example:

- progress along Nav2 route,
- lateral base offset,
- base yaw,
- desired payload/end-effector position,
- desired payload/end-effector orientation,
- timing of panel reorientation,
- possibly a compact arm posture descriptor if task-space information alone is insufficient.

The local MPC should resolve the exact joint configuration whenever feasible.

This is a major computational design choice: long horizon = lower-dimensional task-space foresight; short horizon = high-dimensional whole-body feasibility.

### Key 2026 hierarchical-MPC paper

**W. Du, R. Long, J. Moura, J. Wang, S. Samadi, S. Vijayakumar, “Efficient Whole-Body Model Predictive Control for Online Compliant Dual-Arm Mobile Manipulation,” Journal of Field Robotics, first published 17 Aug 2026, DOI: 10.1002/rob.70320.**  
Preprint: arXiv:2410.22910, originally titled “An Efficient Representation of Whole-body Model Predictive Control for Online Compliant Dual-arm Mobile Manipulation.”

Relevant lessons:

- Bilevel/hierarchical MPC separates long-horizon task-space planning from shorter-horizon whole-body motion generation.
- Bézier parameterization uses a small set of control points as decision variables.
- Position, velocity, and acceleration are analytically related to the same control points, removing many transition/equality variables.
- Bézier convex-hull properties can simplify bounds on state/velocity/acceleration control points.
- Their comparison reports task-level MPC decision variables reduced from 224 under direct discretization to 96 in their Bézier formulation, with average compute reduced from 60.8 ms to roughly 6.2 ms in that experiment.
- Their whole-body comparison with a 5 s horizon reports 936 variables / 60.1 ms for dense discretization versus 108 variables / 12.5 ms for the Bézier representation in the dense-knot comparison.
- In a narrow-space experiment, the long layer uses up to a 15 s horizon while the whole-body layer uses 3 s; average compute is reported around 5.5 ms and 13.2 ms respectively, with a 20 ms control-loop period.

These results motivate compact continuous parameterization and dimensional separation. They do not require copying the paper's dual-arm formulation.

### Medium-horizon trajectory parameterization candidates

#### A. Piecewise Bézier
**Current first candidate to investigate.**

Advantages:

- very few optimization variables,
- analytic derivatives,
- convex-hull bounds,
- strong evidence from the Du et al. hierarchical MPC paper,
- piecewise segments reduce the global-coupling problem of one high-order Bézier curve.

Questions to benchmark:

- number of control points,
- segment count,
- continuity order,
- orientation representation for the panel,
- collision constraints between control points / continuous-time safety,
- sensitivity to local replanning.

#### B. MINCO
Strong second candidate because it is demonstrated in a 2026 payload-carrying mobile-manipulator planner very close to this thesis.

Advantages:

- piecewise polynomial trajectory,
- smoothness/continuity handled structurally,
- intermediate waypoints and segment durations can serve as compact optimization variables,
- supports time allocation optimization.

#### C. B-spline
Keep as a candidate when local support is valuable.

Advantages:

- changing a control point affects only a local trajectory region,
- useful for local medium-horizon replanning and incremental shape changes.

#### D. Dense direct discretization
Keep as a baseline for scientific comparison and debugging, not as the preferred final architecture unless benchmarks unexpectedly favor it.

### Carried from Phase 4 (2026-10-13)

- Orientation and yaw representation for the medium layer: Li et al.'s flat-output yaw and Du et al.'s axis-angle panel orientation, evaluated against the MPC's log-map orientation error.
- Conditional-computation triggers include moving obstacles with prediction: B5 deadlocks with a crossing worker (open decision) and its horizon is 2 s.
- The medium layer should also choose a route and arm configuration early enough for the cases where unscripted B5 came within 0.04 m of an obstacle (the beam, the tall box) or was held at the gate by the stop zone on an off-centre route.

### From Phase 4B-A (2026-10-22)

- (a) The medium layer must be initialized from candidate configurations, at least the mirrored tight poses: a local optimizer cannot choose the swing side (B5's `comfort_only` and `none` modes cannot find the pan pivot: one-shot linearization, a small pan helps one gate post and hurts the other).
- (b) Open: whether the comfort-pose preference stays as a weak posture term once panel references come from the medium layer (the tight attractor goes away).
- (c) Open: a configuration-dependent or swept footprint to check medium-layer routes in 2D (B5's route uses the base-only footprint, so Nav2 can keep routing B5 into a space no configuration passes).
- (d) Sequencing of closely spaced narrow and low sections: start the reconfiguration and slow the base before the 2 s horizon sees the second section.
- Documented B5 limitations for the medium layer:
  - **Crooked-door dead end.** The base enters a 1.05 m door 24-40° off its axis right after a 90° turn (R4 with either swing side, store S), and the forward-only base cannot back out. The medium layer should approach doors aligned.
  - **Late-crossing worker deadlock** (decision 2026-10-13, below).
  - **Reversing or stopping movers** (Phase 4B-B campaign 2, user ruling 2026-10-24). B5 predicts movers at constant
    velocity. In `overhead_course_worker_nav` the worker walked into the lane, reversed and stopped. The plans
    followed it at the margin of where it was going, and the panel touched it (1.1 mm, 1 of 34 runs). The frozen
    4B-A B5 plans identically. Mover prediction with stop and reverse hypotheses belongs to the medium layer's
    trigger list.
  - **Low passes** (Phase 4B-A Section 10A, user decision 2026-10-22). Under a beam B5 passes only by a side pivot. The tight attractor's pull, bent under the beam by the collision rows, swings the panel about 72° to the side, tilted and lowered. It needs about 1.3 m beside the robot and loads the shoulder at 71-79 Nm against the qualified 19-22 Nm. It is kept in the frozen B5 as a limitation. In `comfort_only` the local MPC does not discover the fold. The nearest-pair gradient favours pulling back, the posture term resists the fold, and one linearized QP sees only local moves. The medium layer must choose and time the lowered configuration: fold (a level top at 1.20 m inside the footprint, about 22 Nm), extend forward or extend backward (with base speed limits for an extended arm). Details in [the results](experiments/wholebody-mpc/phase4b-a.md#why-the-local-mpc-does-not-fold-the-arm-comfort-only-sweep).
  - **Goal stop on rough ground.** On the gravel patch B5 stopped 0.154 m from a goal (tolerance 0.15 m) and from rest sent only the 0.07 rad/s turn breakaway, which does not move the base there. Terrain testing is removed for now (user decision 2026-10-22); when Tier 2 returns, this needs a forward breakaway near the goal or an approach aimed inside the tolerance.

### From Phase 4B-B (2026-10-24)

- **The local layer's budget.** B5 uses 3.5-9.1 ms (p99) of its 20 ms period at 50 Hz and about 25 % of one core.
  The medium layer runs beside it on the same host.
- **Mover prediction.** Movers that stop or reverse (the campaign 2 contact) and the late-crossing deadlock.
  Prediction with stop and reverse hypotheses belongs to the medium layer's triggers.
- **Doors.** Approach the 1.05 m doors aligned (the crooked-door dead end, about 1 in 3 at R4 and store S).
- **Clearance.** The execution-layer shortfall (state below the margin before each plan) is a Phase 6 item and does
  not block Phase 5. Medium-layer references keep the 0.05 m margin as their contract.

### F4 brief (decide before Phase 5)

- **What F4 is.** The fourth medium-layer representation of the baseline matrix (Section 8): a B-spline over the
  medium horizon, beside F1 dense, F2 piecewise Bézier and F3 MINCO, all above the same local MPC. Its properties:
  local support (moving a control point changes a few segments), the convex-hull property for conservative collision
  checks, and C2 continuity by construction.
- **What it would show.** Against F2/F3 it shows whether local support and built-in continuity pay off in re-plan
  cost and reference smoothness. Against B5 (no medium layer) it shows the same foresight question as F1-F3.
  Piecewise Bézier and B-splines convert into each other, so F4 shares F2's collision and constraint machinery.
- **Cost.** Incremental if F2 exists: a different basis and knot handling in the medium optimizer, the conversion
  for the local MPC's references, and a campaign row per scenario set. Without F2 it is a full medium-layer
  variant.
- **What the campaign data say.** The main B-spline argument (smooth references) is weak at the local layer: the
  local layer's arm stream is already smooth. Campaign 2 shows zero sign alternations in 34 runs, the point-0
  velocity within the 0.60 rad/s clamp, and arm path error within 0.034 rad. F4's value would be in the medium
  layer's own re-planning (locality) rather than in the arm stream.
- **Recommendation.** Optional: build it after F2 if time allows. The user decides.
- **Decided (user, 2026-10-29): optional, at 5B.** F2's basis code keeps knots and degree general, so a B-spline basis
  can be added without rework.

### Phase 5A outcome (2026-11-02)

[Design](superpowers/specs/2026-10-29-phase5a-medium-horizon-design.md) · [results](experiments/medium-horizon/phase5a.md) ·
[ADR 0015](adr/0015-medium-horizon-layer.md) · F2 frozen at the tag `f2-frozen-2026-11-02` (B5 unchanged at
`b5-frozen-2026-10-24`; its default `reference_source: nav2` is the frozen B5).

What was built:
- **The medium layer.** `medium_horizon_node` (`mobile_manipulator_medium`, `medium:=bezier`, runner `--medium bezier`)
  plans base and all six arm joints as cubic piecewise Bézier (formulation 1b, 6 segments, 8 s) by SCP on DAQP, with
  pose seeds over homotopy classes; B5 follows its plans by arc length and falls back to the frozen B5 per cycle.
- **Rate profiles.** 2.5 Hz with a 0.28 s cap on the MacBook Air (`medium.yaml`), 5 Hz with 0.14 s for a faster host
  (`medium_5hz.yaml`); never pooled.
- **Prerequisites.** Unity base breakaway friction feedforward (on by default), the qualified `fold` pose, the
  `v2_door_then_beam_nav` sequencing scenario, static-torque limits at 60 % of the rated efforts.
- **Tools.** The open-loop and closed-loop medium bench (`medium_bench`, `tools/medium_bench.py`; an SCP iteration
  budget per cycle for reproducible hot-host runs), `tools/medium_run_stats.py`.

Results (the four limitations handed to Phase 5):
- **Campaign A** (7 cells x 3): F2 20/21, B5 alone 12/21. Aligned doors: room_r4 3/3 (B5 1/3), store_room 2/3. Swing
  side: one side per run after the label fix. Low passes 6/6 (B5 0/6) with the shoulder's static torque within the
  limit (peak 0.99). Sequencing: door_then_beam 3/3.
- **Campaign B** (campaign 2's 34 runs, no regression): 33/34 against 30/34, no contact against one. The only failure
  is a wedge aligned in store_room's door S, accepted with campaign A's (user rulings 2026-11-01 and 2026-11-02).
- **Final review.** Same-goal Nav2 replans left B5 on the frozen B5 until the next medium solve; the medium layer now
  carries its plan on to the replan's route at once. Recheck: store_room 3/3, room_r4 and door_105 2/2 each.
- **Clearance.** F2 threads the panel at the 0.05 m margin at every tight passage (about 0.045 m where B5 alone kept
  0.10-0.15 m), and the execution shortfall takes 7 of 34 campaign B runs below 0.045 m (lowest 0.0407 m). Accepted
  until the execution work.
- **Timing.** B5 p99 2.9-8.0 ms at 50 Hz beside the medium layer; medium p99 at most 0.285 s of the 0.30 s limit.

Handed on: the clearance at the tight passages and the door S wedge if it recurs (execution work, after the MuJoCo plant); the
stopping worker 0.025 m (campaign 2: 0.06 m) and the late crossing (5C); F1 and F3, F4 optional, 5 Hz on the Mac (5B).

### Important terminology

- Bézier / B-spline / MINCO = trajectory representation.
- SCP / SQP / SQP-RTI = optimization strategy.

They are not mutually exclusive. Example: a B-spline or piecewise-Bézier trajectory may be optimized by SCP with linearized collision constraints.

---

## Priorities after Phase 5A and the simulation test bed (user decisions 2026-11-01)

The target product is a motion-planning framework (local whole-body MPC + medium horizon, in whatever version lands)
that runs without ROS 2 in known and unknown environments, with lidar-only perception. Earlier baselines matter for the
thesis statistics, not as products. Campaign A showed the 3D clearance shortfall persists with F2 (execution, Phase
4B-C), and the fanless host limits live campaigns. Order of work:

1. **Finish 5A:** campaign A ruling, campaign B on Unity as planned (like-for-like with campaign 2), documents, ADR 0015
   and the F2 freeze.
2. **MuJoCo campaign plant** (below). **Done 2026-11-07:** accepted ([ADR 0016](adr/0016-mujoco-campaign-plant.md), [acceptance](experiments/mujoco-plant/acceptance.md)); its gate R findings are in step 3.
3. **Execution fixes:** delay-aware MPC (plan from the state predicted at actuation), base tracking, continuous-time
   collision rows; developed on the MuJoCo plant's realistic mode, confirmed on Unity (the door cells), then B5
   re-frozen (comparability log).
   - **Findings from the MuJoCo plant's gate R (CP4, 2026-11-07; docs/experiments/mujoco-plant/replicas_notes.md):**
     (a) B5 ignores the base's sideslip: in store_room's 1.05 m door the wheel-contact base arrives 2-3 cm inward (about
     55 mm of inward sideslip built up in the turn) and B5 holds or stalls on every route (0/35; Unity's base did so on
     1 route of 4) — part of the tracking-aware B5 below; (b) the slack gate's allowance steps from 5 mm outside a
     pair's margin to 0.1 mm inside it, so a hold at the margin locks; (c) F2 runs starting left at gate_right_swing
     fail 3 of 4 (not significant against Unity's 0 of 3); (d) executed slack plans brushing door_105's frame (1 of 20
     mission runs, 0.4 mm). Judged on the plant's ensembles (tune-with-ensembles).
   - **Plant behaviours that change planner results, to handle here (user, CP5 2026-11-07).** The realistic MuJoCo
     plant's base and arm differ from what B5 and F2 assume; each is measured and documented, and the execution fixes
     must make the planners robust to them (judged on the plant's ensembles), not tune them away:
     - inward **sideslip** in turns (about 55 mm in the body frame entering store_room's door; 0/35 B5 runs pass there);
     - **understeer** of gentle and fast in-place turns (x0.79 at (0.3, 0.1), x0.87 at (0.0, 0.6); turns 0.88-1.02 and
       gentle turns 0.67-0.77 across arm poses; commissioning.md);
     - **turning chatter**: yaw jumps up to about 2 mrad and 1 mm per 20 ms cycle while skid-turning, growing with grip;
     - **grip sensitivity**: outcomes in tight cells move with contact_mu (store_room F2 7/20, 5/20, 18/20 at mu 0.4, 0.6,
       0.8);
     - **speed tracking** near the command (0.99) where Unity's base reaches 0.93, and lag through the 30 ms arm command
       delay and the wheel loop;
     - the slack gate's **lock at a margin** these effects trigger (5 mm allowance outside, 0.1 mm inside).
     Not execution items, kept with their own specs: route replanning around movers (spec 2), the collision monitor
     and Nav2 recoveries (spec 3), how much sideslip and understeer are realistic (a hardware reference; the effective
     track's open question).
   - **Tracking-aware B5 (user decision 2026-11-03).** Three parts: (a) motion feedforward (inverse dynamics along the
     reference) in the plant's arm control, beside the gravity feedforward; (b) the actuation delay and the closed-loop
     arm and base lag in B5's prediction model (B5 plans what the controllers will do); (c) a state-dependent tracking
     margin in the collision rows, learned from many MuJoCo plant runs as a function of the commanded motion, in place
     of the fixed 0.05 m (Dynamic Tube MPC, Compton et al. ICRA 2025, does this for a hopping robot; tube MPC, Mayne et
     al. 2005; FaSTrack). Targets the measured shortfall (state 7-15 mm inside the margin before each plan, arm 7-9 mm
     behind its command). Literature check of part (c) (2026-11-03): learned tubes exist as a method (Fan et al. RSS
     2020; Compton et al. 2025); not found applied to the collision rows of a whole-body mobile-manipulator MPC carrying
     a payload, so the contribution is the application and its evaluation against the fixed margin on the same cells.
   - **E1 outcome (2026-11-09; [e1.md](experiments/execution-fixes/e1.md), ADR 0017).** The gate's absolute
     inside-margin rule and the infeasibility fallback adopted: on the plant F2's contacts 4 -> 0 and the step locks
     19 -> 0 with reached within noise; the measured-depth guard built, left off (its 2 mm trigger held 18 runs for
     good). Found: of 15 rounding-level outcome flips only 2 are discrete choices, 13 are the medium planner amplifying
     sub-millimetre state differences (to 5B); the contacts' mechanism is a depth ratchet (every plan predicts the pair
     leaving, the nearly stationary base ends each 0.1 s 1-2 mm deeper; B5's base model against the plant, or
     sub-breakaway commands: E2's first measurement); finding (c) is the left swing failing on 2 of 3 seeds (to E2).
   - **E2 outcome (2026-11-14; [e2.md](experiments/execution-fixes/e2.md), ADR 0018).** The depth ratchet was B5's
     breakaway lift re-kicking the old turn (`breakaway_follows_plan` adopted everywhere). The plant's base turns with
     a grip-dependent gain about a centre that follows the centre of mass: B5 predicts with that model on the plant,
     correcting the turn gain online (the ROS node keeps the unicycle until E5). store_room B5 alone 0 -> 20 of 20, the
     gate's left swing passes, deep holds near 0, reached up in every set (fresh seeds confirm). Exceptions recorded:
     clearance medians (13 cells; none a margin regression where measured), the correction's cost at mu 0.6, B5
     alone holding for good at the low beams (to the approach/hold policy, deferred to Phase 6: revisit at E5 if
     Unity's doors hold, or earlier for the live click-to-goal demo).
   - **Decision robustness (finding 2026-11-05).** F2 + B5 branch on rounding-sized differences: store_room and
     low_beam_123 time out under a 1e-15 rad start perturbation. Measure the failure rate per cell over perturbed runs
     on the MuJoCo plant, replay a failing run (bit-identical) to find the decision that flips, and make such decisions
     commit (sticky choices, tie-breaking, timers) so noise cannot toggle them; judged on outcome distributions.
4. **5B:** F1 dense and F3 MINCO (F4 optional), with the compute question (MINCO's cheaper iterations could bring 5 Hz
   back on the Mac).
   - **F1 and F3 (2026-12-01): F2 stays.** Fixed-duration MINCO (quintic C4) 54/60 door, 152/160 gap against F2's 57 and
     155; F1 dense out on compute; no time allocation (decision log 2026-12-01).
   - **Posture profile (2026-11-29 to 2026-12-01): stopped.** A whole-route arm posture profile and a base line beside
     the lattice route reached the R4 goal in 48 of 60 door runs against 5B's 57-60 (decision log 2026-12-01).
   - **Late panel turns at doors (user observation, 2026-11-20, plant viewer).** F2 plans 8 s ahead but turns the
     panel just before the door frame: the comfort term pulls to `carry` at every sample, the clearance hinge acts only
     within 0.25 m, and nothing rewards turning early. No contact occurs, but it reads as a near-collision. A 5B
     design question; candidates:
     - a lead-time or pre-alignment term toward the passage configuration;
     - a weaker or time-varying comfort term near passages;
     - a larger panel `d_target`;
     - `vertical_carry` as the comfort pose in narrow sections.
   - **A door stall with a correct plan left unexecuted (user observation, 2026-11-21, plant viewer 4B-1).** At one
     door the robot stalled with no plan to follow, although F2's ghosts showed a correct vertical swing through the
     door. F2 planned it; the next layer did not execute it. A 5B diagnosis question: which layer refused (B5's gate or
     hold, a medium fallback such as `no_plan`, plan adoption)? 4B-2's B5 prediction overlay (key 7) shows whether B5
     executed or held the plan; the margin overlays were deferred. No run log of that session was kept: rerun the demo
     server with `--log` (its log carries the Prediction frames), or `plant_campaign --prediction` for a campaign run.
     *Diagnosed (2026-11-25, diagnosis.md):* a speed standstill: F2's plan starts at the measured zero speed, B5's
     command stays under its 5 mm/s dead band; no layer refuses. Reproduced once from the hallway's east part.
   - **The low-beam pivot (user observation, 2026-11-21, plant viewer 4B-1).** At the 1.23 m low beam the robot
     passed with a side pivot that works but is likely unnecessary. A rear arm extension (the panel carried behind,
     low) would be more realistic. F2 already has a `fold_back` seed, so first find why it was not chosen there: the
     viewer's telemetry seeds table (T) shows each seed's merit and feasibility per plan (infeasible from the static
     torque or a collision, or feasible but costlier through the comfort pull, progress or the homotopy hysteresis).
     Then a 5B candidate: a rear-extension seed or pose, within the static-torque limits.
     *Diagnosed (2026-11-25, diagnosis.md):* `fold_back` is tried every fifth cycle, infeasible in 76 of 138 tries
     (mostly the beam), and costlier when feasible (comfort and progress, unconverged).
5. **5C:** mover prediction (stop and reverse), the late-crossing deadlock, conditional triggers.
   - **Worker-aware panel positioning (user decision 2026-11-03).** The medium layer's seed choice and cost use the
     predicted worker motion, not only the obstacles: prefer the swing side, fold or orientation that keeps the panel
     away from the worker's predicted path. An application of human-aware manipulation costs (Sisbot and Alami 2012;
     Mainprice et al. 2011) to the carried object; a 5C feature, not a headline contribution.
     *Not built (user decision 2026-12-08, Phase 5C checkpoint 2; results.md "Task 6"):* with people first and the
     0.4 m clearance the panel already stays 0.83 m or more from a crossing worker, and the close cases are the
     too-late ones, where a pose preference cannot act. Future work; contribution 3 of the thesis introduction is
     reworded to what is built.
   - **Built (Phase 5C, 2026-12-07 to 2026-12-09; [ADR 0023](adr/0023-workers-in-the-medium-and-route-layers.md),
     [results](experiments/phase5c/results.md)).** One switch (`workers.policy`, on by default): people first at
     crossings (F2 keeps clear of where a walking worker may be, and waits short of it), a 0.4 m clearance to workers
     in F2 and the route planner, a standing worker in the way as a block in the route map (a short way round at once,
     a long way after 10 s, "blocked" as a report with the goal kept), no backing up, and standing people as workers
     with perception too. B5 and the stop check are unchanged. Conditional triggers were not part of this phase.
   - **Amended (2026-12-09, ADR 0023's last section).** A worker who stopped inside the robot's clearance left it
     standing (the perceived yielding cut-in, 6 of 20). Now the robot backs straight off after the wait until it can
     turn, at most 0.6 m, and turns the panel away first when it is in the way. 20 of 20 reach; nothing else changed.
6. **Perception:** lidar to a local distance field (ESDF or voxel map) in C++ inside the framework, feeding B5's
   whole-body collision rows (base, arm, panel) and the medium layer's persistent part, in the **known world plus
   perceived obstacles** (the known boxes stay the map; perception adds what it does not know); a 3D safety check beside
   the collision monitor. Movers stay tracked objects (the 5C interface). Fixing MoveIt's Octomap is no longer a
   prerequisite (it matters only for B3 with perceived obstacles); the first task is checking the point cloud's
   frames, stamps and robot self-filter, which every lidar consumer needs. Known hard parts: the arm and panel in the
   lidar's field of view, the Livox blind zone (below 0.2 m within 1.5 m), noise and latency against the 1.05 m doors.
   - **Starts from spec 2's deferred lidar tasks (user decision 2026-11-19).** The plant's self-filter, persistent
     observed layer and observed-base command guard (spec 2 plan Tasks 11-12, milestone C; spec 2 Amendment 2) moved
     here. They build on spec 2 Task 10's acquisition-time observations (`LidarObservation`, the session's
     `ObservationQueue`), which have no consumer until then. Until this step, generated routes plan on the static map
     plus declared obstacles only.
   - **Built (perception phase, 2026-12-01 to 2026-12-07; [ADR 0022](adr/0022-perceived-space-as-merged-voxel-boxes.md),
     [results](experiments/perception/results.md)).** A voxel layer exported as merged axis-aligned boxes into B5's and
     F2's `World` (approach A; the ESDF stays possible from the same layer), in the known world plus the obstacles
     flagged unknown; workers as tracks through the same mover interface as the given ones; one whole-body stop check on
     every command, replacing the base-only guard and the 3D safety check beside the collision monitor. Open: the blind
     window (a new worker is no obstacle for about 1 s, a new static shape for 2 s).
   - **Payload occlusion: deferred (user decision 2026-11-03, later the same day; ported from the 2026-11-03 note on
     the thesis-introduction branch).** Dropped for now; whether it is a real problem is judged once perception and 5C
     exist. Feasibility notes: in the level `carry` pose the shadow lies above the panel's plane (ahead at panel height
     stays visible), so it matters mainly for vertical or tilted panels; a plate's shadow from the sensor is a convex
     frustum computable from the two poses; the risk is overcaution and cells where occlusion matters only by
     construction. Li et al. 2024 already state the problem and avoid it by not rotating the panel. The perception
     phase kept the minimum (user decision 2026-11-27): the panel's own returns are filtered, its shadow is unobserved,
     never free, and the runs count who stood in it (perception plan Task 10: per worker and unknown obstacle, scans
     with any corner and with every corner in the shadow). The original plan follows. The carried panel shadows part of
     the lidar's field of view, often where the panel is going. Handle it explicitly: filter the panel's own returns
     (self-filter with the panel box), track the shadowed volume as unobserved rather than free, and plan so that the
     robot's and panel's swept volume lies in observed space (visibility-aware planning, Goretkin et al. 2020; arXiv
     2605.02487 does it for a limited-view camera, not for a carried occluder); the medium layer may prefer
     configurations that keep the lidar's view ahead clear. Campaign cells where the panel hides an obstacle or a
     worker are part of the perception run.
7. **Campaign revision (user decision 2026-11-03), before the final baseline run.** Revise the campaign sets for what
   steps 3-6 add (execution fixes, worker stop/reverse prediction, perception and payload occlusion) and add
   **irregular passages that need a tilted panel**: openings with roll or pitch, an inclined beam, a skewed gap, where
   the panel passes only pitched or rolled (the 6-joint mask's wrist seeds; first written here as wrist_1 for pitch
   and wrist_3 for roll, corrected 2026-12-09 against the URDF's axes: with the arm forward the roll comes from
   wrist_1 alone, which turns about the forearm's axis; pitch comes from lift, elbow and wrist_2, which both masks
   have; wrist_3 only spins the panel in its own plane). Builds on the tilted
   openings and richer V2 of Phase 6 "From Phase 5A" (obstacle boxes with roll and pitch through the scenario format,
   the known world, B5's `World` and the Unity scene). Since 2026-12-05 those are built here, before the freeze
   (Phase 6 scope, decision log).
8. **Phase 6** (what remains), then the final baseline run. A statistics and ablation phase on the finished pipeline,
   with no new implementation (user decision 2026-12-05; scope in the Phase 6 section).
- The RViz click-to-goal demo is dropped (user, 2026-12-09): the Unity plant viewer is the demo of the main pipeline,
  and F2 + B5 through ROS is a functional proof only (spec 3). The MuJoCo ROS 2 bridge is required: MuJoCo carries the
  final thesis tables (user decision 2026-11-07); built in spec 3 (2026-12-09, ADR 0024).
- **The plant's remaining specs (user decisions 2026-11-07, refined 2026-11-18), each before the step that needs it:**
  spec 2 (our own ROS-free route planner, costmap and lidar self-filter) now precedes spec 4 for destination-first
  interactive demos; 5C needs its replanning and perception builds on its costmap. Recorded routes remain an explicit
  mode for reproduction and like-for-like ensembles. Unity stays the live ROS end-to-end check until spec 3;
  spec 3 (the ROS bridge: real Nav2 and
  MoveIt on the plant, the collision monitor switchable) after perception and before the campaign revision and the
  final baseline run, **required** (user decision 2026-11-07, below: the plant carries the final tables and the live
  end-to-end check); spec 4 (the Unity viewer of the plant) follows spec 2 on `plant-routing-unity-viewer`,
  beginning with the full hierarchy and minimap destinations. See the
  [phase brief](superpowers/specs/2026-11-18-plant-routing-unity-viewer-brief.md) and
  [approved spec 2 design](superpowers/specs/2026-11-18-plant-route-planner-design.md). Order
  (refined by the user 2026-11-18 and 2026-11-22, see the decision log): execution fixes (E4 dropped), spec 2 and
  spec 4 (done), the medium-planner diagnosis, 5B, perception, 5C, spec 3, the campaign revision (with E5's B5 re-freeze),
  Phase 6 and the final baseline run. E5's Unity check is decided when the thesis's results chapter is planned. The
  Husky second robot is deferred to later (user, 2026-11-07).
- **Campaign revision outcome (2026-12-10, branch `campaign-revision`;
  [results](experiments/campaign-revision/results.md),
  [design](superpowers/specs/2026-12-09-campaign-revision-design.md)).** Step 7 as built:
  - *Orientation through the data path.* A scenario obstacle takes `roll` and `pitch` beside its `yaw` (R = Rz Ry Rx):
    the scenario format and its check, the planners' world, the plant, the route map, the map subtraction, the
    perception audit, the stream protocol's Hello and both viewers. The site itself stays upright; "richer V2" is closed (user, 2026-12-09: V2 is rich
    enough with the cells added since 2026-10-30).
  - *Two tilted cells* (`tilt_beam_nav`, `tilt_gap_nav`; `corpus_tilt.json`): a lane under a beam sloping sideways and
    a leaning gap, passable only with the panel rolled by the forearm. Named outside `v2_*`, the set B1-B4's tools
    walk: those tools take upright boxes only, so B1-B4 do not run on the tilted cells. F2 as it was reached 10 and 4
    of 20, the four-joint mask 0 of 20, B5 alone 0 of 20, none with a contact.
  - *Tilt seeds* (`passage.tilt_seeds`, on by default): two rolled pose seeds, offered in front of a passage where
    their room exceeds every other offered pose's by 0.02 m. F2 then reaches 20 of 20 and 19 of 20 (perceived, lidar,
    stop check, no contact). The one miss is a hold under the beam after the rolled plan is lost; the way back to it
    inside a passage is future work (user, 2026-12-10).
  - *The showcase* (`showcase_nav`, not a campaign cell): an unknown pallet, both tilted passages, a low beam, a
    brace gap and a crossing worker in one world for the Unity plant viewer, with a scripted tour of twelve goals
    (5 of 5 tours over five seeds, no contact) and `plant_demo_server --perception perceived --stop-check`.
  - *E3's measurement on the tilted cells:* the fixed-margin sweep (320 runs, no contact; the clearance follows the
    margin) and CP1's tables on the rows against the tilted boxes. The tracking error is under CP1's size and the
    plan's features do not predict it: the no-go of 2026-11-18 holds, the margin stays 0.05 m, and the rerun E3 owed
    on irregular passages is done.
  - *B5 alone on generated routes* (user, 2026-12-10): the session's and the campaign tool's guards are lifted, so
    F2 and B5 alone drive the same route source in every cell of the final run.
  - *The final corpus* (`docs/experiments/campaign-revision/corpus_final.json`): forty-six cells in six sets (core,
    low passes, tightness, workers, unknown, tilted), the methods of each cell, each method's expected outcome and
    the route source. Each baseline plans with its own footprint and map layers: that is the method.
- **Spec 3 outcome (2026-12-09, branch `spec3-ros-bridge`; [ADR 0024](adr/0024-live-ros-stack-on-the-plant.md),
  [results](experiments/spec3/results.md)).** The real Nav2, MoveIt and collision monitor run on the MuJoCo plant
  through `plant_bridge` (Unity's topic contracts, the arm's controller manager inside the bridge's physics loop, instant
  scans; user rulings 2026-12-09: functional checks only, one run per cell; the Unity viewer stays the demo).
  B1/B2 on four cells, B3/B4 on `v2_door_105_mission`, and F2 + B5 as a ROS node (`framework_node`, the same session
  code) beside in-process runs on four cells with the same outcomes (times within 1.02 s, clearances within 0.021 m); no
  contact anywhere; the stack kept up at 1x (B1 also at 2x and 3x). Failures are the baselines' own: B1's DWB abort near
  the chicane's goal and B2's MPPI overshoot (as in Unity), B3/B4's stall at door B (a plant-vs-Unity difference: a
  first drive ending 5 cm off centre, the 0.05 m stop zone, 0.02 m lidar noise). The runner (`run_nav_scenario.py
  --sim plant`) is ready for the final baseline run; running stacks side by side and a 1x-versus-3x check are the final
  run's planning.
- **Spec 4A outcome (2026-11-20, branch `plant-routing-unity-viewer`, not merged).** The plant viewer runs as a
  macOS player of the live MuJoCo/F2/B5 backend (ADR 0020). It offers minimap destinations, cancel, run, pause,
  step, speed, reset, four cameras, a HUD and a view journal. It met the 30 FPS target at the Balanced level (p99
  30.0 ms at 1920 x 1080 with a recorder). A scripted demo take reached its destination.
  - Fixed after review: the robot's stutter (a smoothed display clock; decision log 2026-11-20).
  - Found: fullscreen slowed the containerized backend to about 0.65x; windowed it keeps 0.99x, so record windowed.
  - The user's hand check in the player passed (2026-11-20): keys, minimap click and drag, and a windowed take; five
    goals, no contact. 4A is complete.
  - Next: 4B (inspection) and 4C (replay, qualification, Windows).
- **Spec 4C outcome (2026-11-22, branch `plant-viewer-4c`, not merged).** A clean defense video without the Mac's live
  limits (user, 2026-11-21: approach B, direct the shots in a replay):
  - **Record once:** the demo server's `--log` keeps one file per session, written to disk at a pause, a stop and every
    5 s; or a campaign's `run.mmlog`.
  - **Direct:** `-replay LOG` plays the run with play, pause, speed and restart. Each take's journal names its log by
    hash and records the cameras (orbit angle and zoom, free-camera poses, still markers), presets, overlays, legend and
    minimap.
  - **Render:** `-render` with `tools/plant/render_video.py`: 60 FPS by frame count, High Fidelity, 1920 x 1080, disk
    checked, H.264 via ffmpeg, frames deleted. A 20 s clip of a door run rendered in about 70 s.
  - Overlays now sit at the displayed time, live and in replay; four legend and minimap look fixes; the deferred 4A and
    4B items that the replay and render depend on.
  - **User video check:** pending.
- **Spec 4D (deferred, user 2026-11-21):** the full FPS qualification across workloads and the Windows player, only if a
  live PC demo is wanted. A live demo is the viewer against the server and needs no replay.
- **Spec 4B-2 outcome (2026-11-21, branch `plant-viewer-4b2`, not merged).** New backend data for the viewer, schema
  3 with capabilities:
  - **B5's prediction:** a Prediction frame (10 Hz while B5 solves; opt-in `plant_campaign --prediction`, on in the
    demo server for clients that accept it); overlay 7 draws B5's 2 s plan, violet when executed, red when held.
  - **F2's plan in time:** display samples every 0.1 s (Plans block 1), so the ghosts sit at plan times and the sweep
    follows an arm turn with the base at rest.
  - **Exact lidar:** each point's time (Scan block 2).
  - **Campaign identity:** the prediction on or off gives identical runs, and the display samples are computed
    outside the timed section.
  - Task reviews fixed: phantom and frozen predictions while idle, a reused plan's display samples, and scans dropped
    by a float rounding at `t_end`.
  - **Pacing:** in the player, Diagnose with overlay 7 is steady at 60 (99.3%), and overlay 7 alone at 60 (99.9%).
  - **Deferred, to raise before Phase 6:** the active safety margins overlay and F2's losing candidates' paths
    (user, 2026-11-21).
- **Spec 4B-1 outcome (2026-11-21, branch `plant-viewer-4b1`, not merged).** Inspection from schema-3 data:
  - **Overlays:** the travelled path, F2's plan path, ghosts and planned panel sweep, lidar points, a legend.
  - **Panels:** telemetry and a diagnostic console.
  - **Presets:** Off (the 4A picture), Demo and Diagnose, with a 60 FPS or vsync-locked 30 FPS pace.
  - **Pacing:** in the player, Demo is steady at both paces and every preset is steady at 60, after the lidar budget
    went to 10,000 points.
  - **Hand check passed** (user, 2026-11-21); final whole-branch review fixed. Merged to main 2026-11-21. 4B-2 (new
    backend data) is the user's decision.
- **Spec 2 outcome (2026-11-20, branch `plant-routing-unity-viewer`, not merged).** The plant plans its own routes:
  a C++ port of Smac Lattice 1.3.13 (Amendment 1, ADR 0019; equal to the installed Smac on the qualification cases),
  with a goal manager for submitted, scheduled, replaced and replanned destinations, schema 3 Goal and Route frames,
  and acquisition-time lidar observations (Task 10). Campaign B, both conditions rerun on one build after Amendment 3
  (a smaller footprint for the conservative sweep check): recorded routes 91/95, generated routes 91/95, no reported
  contacts; the conditions are kept apart (comparability log 2026-11-19). A search tick costs about 5-6 ms of wall time on the MacBook Air; a 1x demo keeps real time with
  the lidar on. The lidar self-filter, persistent observed layer and base guard moved to perception (Amendment 2).
  Record: [implementation.md](experiments/plant-routing/implementation.md); the viewer's inputs:
  [viewer-handoff.md](experiments/plant-routing/viewer-handoff.md). Next: spec 4.

### MuJoCo campaign plant (plan)

- **Why:** fast (faster than real time, parallel across cores), deterministic, CPU-only (runs on the M4 and in the
  container), no Unity or thermal drift; MuJoCo is a reference engine in robotics research; cross-simulator agreement
  (Unity/PhysX vs MuJoCo) strengthens the thesis results.
- **In-process, no ROS:** B5 (`Controller`), the medium planner and `run_closed_loop` are ROS-free C++ libraries; the
  closed-loop bench's kinematic plant becomes a MuJoCo plant. Routes: recorded per cell (as the bench does) or a small A*
  on the site map. The framework is a library with one interface (state, goal/route, known map, perceived obstacles in;
  base and arm commands out) and adapters: MuJoCo in-process (the test plant), ROS 2 (today's nodes), later Isaac Sim
  and a real robot.
- **A thin low-level layer** in place of the ROS chain: arm trajectory interpolation and PD on MuJoCo's joint
  actuators with its exact gravity torques (the gravity feedforward), the current gains and limits; a skid-steer base
  with friction and the smoother's limits (or, first, a calibrated commanded-versus-achieved velocity model); a
  configurable latency between the plant and the framework. With a ROS bridge the real JTC and controller manager would
  run against MuJoCo through a ros2_control hardware interface instead.
- **Two modes:** *ideal* (perfect tracking, no delay: planner issues in isolation) and *realistic* (calibrated delay,
  drive lag and droop, base friction: where the execution fixes are judged). Delay and tracking errors belong to any
  real robot, not to Unity; Unity's own artefacts (the JTC path error's 20 ms report offset, PhysX friction behaviour,
  the repeating lidar noise) are not modelled. Calibration target: a plausible real robot (datasheets where known),
  Unity measurements as the stand-in.
- **Geometry:** the same site V2, never a new world. Today Unity owns it (`ConstructionSiteV2.unity`;
  `PlanningBoxExporter` writes the 604 boxes and the 2D map from 632 colliders, with a checksum; scenario obstacles in
  `scenarios_site_v2.yaml`). Step 1: the MuJoCo model is generated from that export and the scenario boxes (never by
  hand), so MuJoCo collides with exactly the boxes the planner knows. Step 2, once Unity is optional: the source of
  truth moves to a neutral site description that generates the MuJoCo model, the Nav2 map, the planner boxes and the
  Unity scene layout.
- **Acceptance (no glitches):** the generated model read back against the export (all 604 boxes: centre, size, yaw) and
  its checksum in every run summary; a 5 cm rasterization against the Unity-exported map, cell by cell; MuJoCo ray casts
  against exact ray-box intersections from the boxes file and MuJoCo distances against the FCL distances B5 uses;
  course fixtures (the 1.05 m gate and doors, the 1.23 / 1.30 m beams); recorded Unity runs replayed through MuJoCo
  (smallest clearances, contacts); lidar points on known geometry within the modelled noise, coverage and blind zone;
  a visual check in MuJoCo's viewer and an overlay against the Unity scene. A plant that disagrees is not accepted.
- **Lidar:** ray casts against MuJoCo's geometry (`mj_multiRay`) with the Livox scan pattern, range noise, dropouts,
  the blind zone and self-hits modelled explicitly and seeded; obstacles that appear mid-run as bodies reserved in the
  model and moved into place. MuJoCo knows the true geometry, so contacts and true clearance are scored against ground
  truth while the robot sees only through its lidar (for perception and later SLAM).
- **Staging:** (1) the plant in the C++ bench, headless; (2) a MuJoCo-ROS 2 bridge (`/clock`, `/odom`,
  `/joint_states`, TF, scan; `/cmd_vel` and the arm through ros2_control) so the full stack and B1-B4 run there, on sim
  time; (3) Unity as a renderer of MuJoCo state.
- **Unity as renderer only:** MuJoCo owns physics and the lidar; Unity draws the V2 site at the poses MuJoCo streams
  (robot, movers, obstacles that appear) and overlays point clouds and plans; it has no physics or sensors and nothing it
  does feeds back (cameras would bring Unity sensors back, from the same site definition). The lidar hits the collision
  boxes, so where a box is coarser than its art the drawn points sit off the visible surface (finer boxes where it
  matters). This changes AGENTS.md's ownership rule: an ADR and a user decision when it comes.
- **The robot is data:** the plant and the framework take a robot as a URDF plus a robot profile (joint order and
  limits, qualified poses, static-torque limits, collision primitives, payload, operating envelope, sensor mounts), not
  as code, so a second robot (below) is a new profile; built in from the start (cheap now, costly to retrofit).
- **Effort (estimate):** the robot model (base, arm, panel payload) 1-2 days; the plant adapter and calibration 2-3
  days; the campaign runner and the scoring exist.
- **Risk:** fidelity (MuJoCo's friction and drive models are not PhysX's): calibrate, then check that F2 and B5 rank
  the cells the same way as on Unity; MuJoCo results are their own profile and never pooled with Unity results.

### Second robot: a Clearpath Husky with an arm (later, user idea 2026-11-02)

Beside the custom robot (not replacing it), an off-the-shelf mobile manipulator to show the framework transfers to a
real platform by a robot profile alone, and to open real-world validation if one becomes available (none yet).
- **Candidate:** Clearpath's current build, the Husky A300 with a Universal Robots UR5e (990 x 698 x 372 mm, 80 kg,
  skid steer with four motors, 2 m/s, ROS 2 Jazzy); else the Husky A200 with a UR5e. Same base class as ours (skid
  steer, forward-only in B5), and a six-joint arm in the UR joint order ours already uses, so the medium layer's
  six-joint messages fit (a seven-joint arm such as the Kinova Gen3 7-DOF or a Franka would not).
- **Available models:** the container's `clearpath_platform_description` (a200, a300), `clearpath_manipulators_description`
  (UR, Kinova Gen3, Franka) and `ur_description`; MuJoCo Menagerie's UR5e.
- **Work:** a robot profile (generated model, collision primitives, qualified poses re-qualified with the 3 kg panel
  against the UR5e's wrist torques of about 28 N m, envelope, lidar mount); UR joints turn +-2 pi (seeds and side labels
  must handle the wrap); scenario heights tuned to our panel may need retuning; skid-steer contact in MuJoCo is the
  fidelity risk for both robots.
- **Order:** after the MuJoCo plant is verified on the custom robot (never a new simulator and a new robot at once), as
  its own mini-phase, MuJoCo only at first, Unity import later for demos.
- **Open (deferred by the user):** thesis rows (its own qualification and campaigns) or a portability demonstration.

### Later variants of the test environment

The test environment of the framework is the known world with lidar perception for whole-body local avoidance
(Priorities, step 6). Kept open beside it: unknown environments with SLAM (the MuJoCo lidar sees only through its rays,
so mapping can be scored against ground truth), the Isaac test bed (below), the second robot (above) and real-world
validation.

### Isaac test bed (later, on the user's PC)

A second simulator to show the framework's independence from the simulator, on the user's PC (Isaac Sim and Isaac
Lab need an NVIDIA RTX GPU on Linux or Windows; not the MacBook Air). Isaac Sim (PhysX, RTX lidar, the ROS 2 bridge,
headless) is the direct fit for the ROS stack; Isaac Lab's parallel environments could drive the ROS-free libraries
directly for batch campaigns. Same ROS contracts (topics, frames, clock, QoS, joint order) and an ADR. Candidate NVIDIA
catalog skills (not installed; install needs Node/npx on the PC and the user's approval): physical-ai-physics-selection
(PhysX vs Newton and others), omniverse-cad-to-simready (assets, e.g. from Blender, to SimReady USD),
omniverse-usd-performance-tuning, omniverse-realtime-viewer (ovrtx rendering, headless paths). No catalog skill covers
Isaac Sim / Lab setup itself.

---

## Phase 6: System optimization and ablation, not architectural rescue

### Purpose
The full planner already works. Phase 6 determines which optimizations actually matter and produces the computational evaluation chapter.

### Scope (user decision 2026-12-05)
Phase 6 runs statistics for the thesis on a pipeline that is finished by then (5C, spec 3 and the campaign revision
before it); it adds no implementation and changes no part of the pipeline. The items below were sorted accordingly:
- **Stays in Phase 6** (runs over switches that exist): F2 at 2.5 against 5 Hz; `parallel_seeds` 1 against more (the
  parallel medium multistarts, built 2026-12-04); F1 and F3 against F2 (the f1-f3 results); six against four arm
  joints; mid-stage and contact-point collision rows on and off; solver settings and the prediction grid where B5 has
  the switch; timing and CPU for the computational chapter; the stop check on and off.
- **Moves before the freeze:** the tilted openings, the richer V2 and the wrist seeds into the campaign revision (step
  7); the approach/hold policy (deferred 2026-11-14) into 5C.
- **Future work** (each a new implementation): acados SQP-RTI, the Bézier-parameterized local MPC, the asynchronous
  medium planner, perception threads, real-time scheduling, friction feedforward (it would change every baseline; B5
  models the breakaway since E2).
- Not pipeline: the viewer's active-margins overlay and F2's losing candidates' paths are raised at 5C.
- The remaining execution items below (motion feedforward, a simulation-time watchdog, a delay-aware MPC) are checked
  against E1 and E2 when Phase 6 is planned; what is still open follows the same rule (a switch that exists: ablation;
  a pipeline change: future work).

### Candidate ablations

- local QP vs acados SQP-RTI,
- stage-wise LTV QP vs a Bézier-parameterized local MPC (Du et al.; discuss again with B5's numbers),
- OSQP vs HPIPM or other structured QP choices,
- full vs partial condensing,
- preparation/feedback RTI split,
- AS-RTI if justified,
- uniform vs nonuniform prediction grid,
- 50 Hz vs 100 Hz MPC,
- medium-horizon dense vs Bézier vs MINCO vs optional B-spline,
- control-point count and segment count,
- medium planner always-on vs conditional activation,
- collision stages on/off,
- simple geometry vs higher-fidelity geometry,
- one solver thread vs multiple threads,
- default Linux scheduling vs CPU affinity / real-time scheduling,
- sequential vs parallel/asynchronous medium-planner execution.

### Multithreading, re-scoped (user decision 2026-11-06, after the MuJoCo plant's Task 8)

The MuJoCo plant changed what threading buys (measured on the plant's smoke campaign: each run 3-5x real time on one
core, the planners the bottleneck, MuJoCo's physics about 100x real time). Re-scoped plan, in order of value:

1. **Parallel medium multistarts.** Solve the medium planner's candidate starts (left, right, lowered) on separate
   threads and pick by the same rule as now: the same plan, earlier (deterministic). Motivation: capped medium cycles
   (33 of 233 in a door_105 run) and the 2.5 Hz Mac profile; fewer caps and possibly 5 Hz on the Mac change F2's
   results.
2. **The asynchronous medium planner of Section 6.2, for live use.** The medium solve on its own thread behind a
   timestamped reference buffer, so it never stalls B5's 50 Hz loop: the plant's live demo, the ROS bridge, a real
   robot. Campaigns keep the deterministic simulated latency (plans arrive a fixed latency after they are asked for;
   bit-identical runs); the plant gains an optional measured-latency mode, judged on ensembles, for the computational
   evaluation chapter (Section 7.1).
3. **Perception threads** once the perception phase's lidar costmap exists (moved from spec 2, 2026-11-19): ray casting and costmap updates split by rays or tiles
   (deterministic).

Not pursued unless timing data asks for it: threading inside B5's QP solver (B5 used 27-44 % of one core at 50 Hz;
Section 6.4's warning applies) and the Section 6.3 real-time ladder (affinity, SCHED_FIFO, PREEMPT_RT), which matters for
hardware jitter, not simulated campaigns. Campaign throughput stays process-parallel (one run per process,
tools/plant/plant_campaign.py); threading inside a run would not raise it. The candidate ablations "one solver thread
vs multiple threads" and "sequential vs parallel/asynchronous medium-planner execution" above are measured on the
plant (no Unity or ROS timing noise, ensembles).

### From Phase 4B-B (user decision 2026-10-23)

The 3D clearance shortfall of the frozen B5 (4 of 42 runs between 0.032 and 0.045 m, no contact) has two measured
causes of about 1 cm each (docs/experiments/wholebody-mpc/phase4b-b.md): the plan dips between its 0.1 s collision
stages (0.038-0.042 m between stages where the stage points keep 0.047 m), and the simulated arm tracks its reference
0.005-0.018 rad behind. Whatever margin Phase 4B-B settles on, both fixes are kept for here:

- **Continuous-time collision avoidance** in the local MPC: rows between the stages (mid-stage points or swept volumes)
  or a finer early grid, instead of a larger margin.
- **Better arm tracking**: the JTC and Unity arm control (feedforward, gains), or the tracking lag modelled in the MPC.
  First candidate: **gravity feedforward** at the actuator-effort boundary, deferred since the arm's qualification
  ([ADR 0004](adr/0004-ros2-control-unity-arm-actuation.md) "Revisit", [unity-arm-controller.md](unity-arm-controller.md)):
  the feedback-only actuator accepts a gravity droop (hold sag about 0.015 rad), the same size as the 0.005-0.018 rad
  lag behind the reference measured in the shortfall runs. This is the evidence those documents asked for.
  Gravity feedforward moved into Phase 4B-B (user decision 2026-10-23); it removes only the static sag (measured in
  carry: shoulder 0.003, elbow 0.008 rad). **Motion feedforward** (the torque to accelerate the arm along its reference,
  inverse dynamics) stays here: most of the measured lag arises while the arm moves.
- **From the Unity controller review (2026-10-23):** base wheel drives are velocity damping only against joint friction,
  hence the start-from-rest deadband (0.0375 m/s, 0.07 rad/s) every controller works around: **friction feedforward**
  (or a small integral term) would remove it (changes every baseline: do it before the final baseline run). The arm and base
  watchdogs use wall-clock time while commands carry simulation time, so a host stall can trip the arm's hold although
  simulation time barely moved: a simulation-time watchdog.

- **From Phase 4B-C (2026-10-24):** the plan-side clearance fixes exist behind switches (mid-stage rows, dense arm
  stream, arm/panel gate tolerance, entry slack weight; [phase4b-c.md](experiments/wholebody-mpc/phase4b-c.md)). The
  measured shortfall left is execution: the robot's state is 7-15 mm below the margin before each plan (base
  tracking, arm lag) and the arm loses 7-9 mm against its command in the scripted cell. Candidates: a delay-aware MPC
  (the measured actuation delay in the model), base tracking (friction feedforward above), then the switches again.

### From Phase 5A (2026-10-30)

- **Tilted openings and a richer V2 (user decision 2026-10-30), together, before the final baseline run.** Obstacle
  boxes with roll and pitch through the scenario format, the known world, B5's `World` (its collision model already
  takes a full pose) and the Unity scene, with Nav2's 2D footprint conservative; more obstacles in V2, which becomes
  the only testing ground for the baselines. With them: medium seeds that use wrist_1 and wrist_3 (panel pitch and
  roll) for the 6-joint mask, to show the panel fitted through tilted openings.
  *Closed (campaign revision, 2026-12-10):* built as scenario obstacles with roll and pitch, two tilted cells and two
  tilt seeds; "richer V2" closed without further additions (user, 2026-12-09). The joints' roles above were wrong:
  the roll comes from wrist_1, pitch from lift, elbow and wrist_2; wrist_3 does not tilt the panel.
- **The collision linearization for the SCP:** contact-point rows (`collision.contact_points`, off in B5 and in the
  medium layer) give a consistent model at parallel faces and penetrating pairs but on R4 cost 45 % more time for no
  feasibility gain; a remaining jump of the worst intrusion at tiny steps is unexplained (not the pair budget, not the
  penetration axes). FCL's GJK witness points also bias rotational derivatives by about 1 % (B5's rows as well).
- **The arm masks:** six joints are the default since the Task 9 follow-up (15 iterations), four joints the comparison
  option; both are judged in the closed loop and shown in free drive. The wrist seeds wait for the tilted openings
  (built as the tilt seeds of the campaign revision, 2026-12-10).

The goal is to identify causal improvements, not merely report an opaque “optimized version.”

---

### Future work (recorded, not scheduled)

- **Medium planners that need no initial guess (user, 2026-12-01).** F2 is a local optimizer: its pose seeds stand in
  for the discrete choices it cannot make (swing side, fold, base placement), and the seedless runs wedge at the door
  post. Candidates that make those choices themselves:
  - search over a whole-body lattice (base poses x candidate postures x time; A*/ARA*, the SBPL family): deterministic,
    picks the homotopy; the state space limits it to coarse postures and a short window;
  - sampling planners (RRT*, BIT*, PRM): no start guess, but slow in 9-D with the panel's 3D checks; a front end, not a
    2.5 Hz layer;
  - Graphs of Convex Sets (Marcucci, Tedrake et al., 2023): offline convex regions of the free configuration space,
    one convex optimization choosing the route through them and the trajectory together; the 9-D regions with a 1.2 m
    panel are the hard part, movers stay with B5; the most principled and the riskiest;
  - sampling MPC (MPPI, CEM): explores without gradients, still local around the last plan; about 0.8 s per cycle per
    core on the CPU at 1,000 rollouts (RQ4's compute question);
  - a search front end with an optimizer back end (the Fast-Planner / EGO-Planner family; the 2026 payload planner with
    MINCO): a guess computed every cycle instead of fixed seeds; the lowest-risk step from F2.
  Any of them needs a recovery for a start already inside B5's margin, where the seedless runs failed. The two worth
  taking up first: a search front end that hands F2 its guess (practical), Graphs of Convex Sets (novelty).
- **From the posture profile (2026-12-01):** the route planner with B5's base margin near doors (the lattice route
  itself is inside it at the R4 door in 10 of 15 runs); footprint prediction (Phase 3's future work); a clearance hinge
  target taken from a planned clearance instead of a fixed 0.25 m.
- **From the campaign revision (user, 2026-12-10): a way back to the rolled plan inside a tilted passage.** F2's tilt
  seeds are offered only before a passage begins. A robot that enters a tilted passage without the rolled plan, or
  loses it there, holds under the obstacle without contact and does not recover. In the tilted cells (4 m of straight
  run before the beam) this was 1 of 40 runs; in the showcase, leaving a dead-end bay with under a metre of straight
  run after the turn, 2 of 9 exits. The showcase's tour turns the robot on the spot first (10 of 10); driving by
  hand needs the same step. A fix offers the seeds inside the passage as well, up to the obstacle, with the room
  measured over the whole passage; the first rule of that kind changed the existing cells' plans on the passage's
  last half metre, so it needs Task 7's tests, review, reference logs and ensembles again
  (`docs/experiments/campaign-revision/results.md`).

# 3. Computational optimization strategy

## 3.1 acados and solver escalation

acados is an optimal-control solver framework rather than merely one QP solver. It supports structured OCP-NLP/QP formulations, code generation, RTI, advanced-step RTI, nonuniform grids, warm starts, and partial condensing. Its documented default structured QP backend is `PARTIAL_CONDENSING_HPIPM`.

Reference: https://docs.acados.org/

### Recommended ladder

1. Basic linearized QP MPC.
2. Warm start from shifted previous trajectory.
3. Benchmark a simple QP backend.
4. Evaluate structure-aware HPIPM / partial condensing.
5. If nonlinear treatment materially improves robustness, evaluate acados SQP-RTI.
6. Split RTI into preparation and feedback phases to reduce control latency.
7. Use nonuniform prediction grids if distant horizon states can be coarser.
8. Evaluate AS-RTI only if ordinary SQP-RTI still leaves a useful performance/robustness gap.

### Why SQP-RTI is relevant
A nonlinear problem can be approximated locally as a QP using model Jacobians and linearized collision constraints. Classical SQP may solve several QPs per sample. RTI performs one major SQP step per control instant and relies on the next measurement/control cycle to continue the process.

### Partial condensing
MPC QPs have chain structure across shooting stages. Partial condensing groups stages to trade sparse horizon structure against denser smaller problems. This can outperform a generic dense treatment, but the optimal condensed horizon/block structure must be benchmarked rather than assumed.

---

## 3.2 Conditional computation

### Principle learned from recent whole-body payload planning
Do cheap work first and invoke expensive coupled/refinement computation only when geometry requires it.

Possible final behavior:

```text
open/easy region
    -> Nav2 reference + default panel posture + local MPC

predicted narrow/confined region or current solution becoming infeasible
    -> activate medium-horizon whole-body/task-space optimization

candidate trajectory comfortably far from obstacles
    -> cheap collision validation

candidate near critical geometry / cheap validation fails
    -> high-fidelity collision refinement
```

### Implementation order
Design the interfaces for conditional operation early, but initially run the medium planner deterministically/always-on during validation. Add condition triggering only after the full hierarchy is correct, otherwise failures become difficult to diagnose.

### What may trigger higher computation
Possible signals to research/benchmark:

- predicted footprint/path clearance below threshold,
- local MPC slack variables rising,
- repeated local MPC infeasibility,
- curvature / corridor-width changes ahead,
- current panel orientation predicted to collide with future geometry,
- distance-field gradients indicating narrowing free space,
- Nav2 route entering tagged manipulation/narrow-passage regions,
- failure of a cheap swept-volume validator.

Do not hard-code a final trigger before experiments establish useful thresholds.

---

## 3.3 Staged collision checking

Collision checking is expected to become one of the largest compute consumers.

### Preferred architecture

```text
all map geometry
      |
      v
broad-phase spatial filter
      |
      v
nearby obstacle candidates
      |
      v
cheap collision / distance approximation
      |
      v
critical link-obstacle pairs only
      |
      v
high-fidelity gradient / swept-volume evaluation
```

### Candidate techniques

- axis-aligned bounding box broad phase,
- spatial hash / voxel neighborhood filtering,
- primitive approximations (capsules, spheres, boxes),
- ESDF/SDF distance and gradient queries,
- MoveIt/FCL for baseline exact/discrete checks,
- bit-packed voxel kernels / early exit,
- later swept-volume or kinematically coupled SDF methods if justified.

### Payload representation
Treat the grasped panel as a rigid link attached to the end effector. Preserve its thin, extended geometry. A single huge bounding sphere may create false infeasibility in narrow passages.

---

# 4. Lessons from the 2026 payload-carrying whole-body planner

**Y. Li, L. Yin, T. Zhang, R. Xue, H. Zhu, N. Chen, S. Liang, Y. Liu, F. Zhang, “Real-time Whole-Body Motion Planning for Mobile Manipulators Carrying Arbitrarily Shaped Payloads via Kinematically-Coupled SVSDF,” arXiv:2608.07005v1, 7 Aug 2026.**

Reference: https://arxiv.org/abs/2608.07005

This paper is much larger than the intended master's scope. It should be mined for computational/architectural lessons, not reproduced wholesale.

## 4.1 Their planning hierarchy

1. **Front end:** Hybrid A* for the mobile base + Multilayer Constrained RRT*-Connect for manipulator configurations.
2. If decoupled search fails, invoke whole-body RRT* fallback.
3. **Mid end:** convert discrete waypoints to a smooth/kinematically feasible continuous trajectory.
4. If that trajectory is already collision free, execute/bypass expensive back-end refinement.
5. **Back end:** use KC-SVSDF trajectory optimization for continuous high-fidelity collision safety.

### Lesson for this thesis
Use cheap/low-dimensional computation where it is sufficient and spend coupled whole-body compute only in difficult geometry. The thesis remains optimization/MPC based; there is no requirement to copy their A*/RRT* stack.

## 4.2 Their collision strategy

- Chain-decomposed kernel per mobile base/manipulator link.
- Payload treated as an additional rigid link attached to the end effector.
- Precomputed voxelized kernels and bit-level queries.
- Forward kinematics resolves current link transforms.
- Early exit on collision.
- KC-SVSDF back end propagates collision-avoidance gradients consistently along the kinematic chain.

### Lesson for this thesis
Collision geometry should be hierarchical and link-aware. Do not make the local MPC query every raw point-cloud point against every mesh triangle at every horizon node.

## 4.3 MINCO trajectory parameterization
Their unified variable is based on base planar translation plus arm configuration and is parameterized with MINCO piecewise polynomials. Intermediate waypoint parameters and time allocations determine polynomial coefficients while boundary/continuity conditions are satisfied structurally.

### Lesson for this thesis
MINCO is a serious medium-horizon candidate, particularly if smoothness and optimized segment timing are valuable.

## 4.4 Important difference from this thesis
Their reported complete planner may require seconds in difficult scenarios. Therefore it is a reference for medium/global planning architecture, initialization, collision optimization, and conditional refinement, **not** the timing model for a 50-100 Hz local MPC.

---

# 5. Lessons from the 2026 hierarchical MPC paper

**Du et al., Journal of Field Robotics 2026, DOI 10.1002/rob.70320.**

Reference: https://doi.org/10.1002/rob.70320

### Their high-level idea

```text
MPC-T: long horizon, lower-dimensional task-space trajectory
                     |
                     v
MPC-W: short horizon, whole-body trajectory
```

This closely supports the thesis decision to use a reduced medium-horizon representation feeding a short whole-body MPC.

### Bézier-specific lessons

- Only control points need to be optimization variables.
- Derivative curves are analytic functions of the same control points.
- Dense evaluation/time knots do not require equally dense decision-variable sets.
- Convex-hull bounds can provide efficient sufficient conditions for state/velocity/acceleration limits.
- Compact representation makes long horizons computationally possible.

### Why piecewise Bézier is now a primary candidate
A single Bézier segment has global support, which may be awkward for local replanning. Piecewise Bézier can preserve compact analytic representation while localizing modifications through multiple segments and continuity constraints.

### Why MINCO remains competitive
MINCO naturally handles piecewise smooth polynomial trajectories and segment time allocation and is validated in the 2026 bulky-payload planner.

### Why B-spline remains a candidate
B-spline control points have local support, attractive for incremental re-planning near a changing obstacle. Benchmark rather than assume.

---

# 6. Multicore, scheduling, and asynchronous execution

## 6.1 Conceptual CPU separation
Exact core assignments depend on the machine, but the software should permit a structure such as:

```text
Core/group A: low-level control
Core/group B: local whole-body MPC
Core/group C: medium-horizon optimizer
Core/group D: perception/filtering/SDF
Core/group E: Nav2/costmaps
Other cores: ROS/DDS/OS/Unity as available
GPU: Unity rendering and any GPU-accelerated perception if later used
```

### Important
Wall-clock compute of the stack is not the sum of all component runtimes because many modules run concurrently.

## 6.2 Asynchronous medium planner
Never block the fast MPC while the medium horizon is solving.

```text
medium planner computes candidate trajectory
                 |
                 v
          timestamped reference buffer
                 |
                 v
       local MPC consumes latest valid reference
```

While a new medium plan is being computed, the local MPC continues using the last valid reference.

## 6.3 Linux optimization ladder
Initially:

- ordinary scheduling,
- sensible ROS 2 callback groups,
- separate processes where isolation is useful,
- preallocated solver structures where easy.

Later, only if timing data justifies:

- dedicated CPU affinity,
- `SCHED_FIFO` / real-time priorities,
- PREEMPT_RT kernel,
- `mlockall()` / page-fault avoidance,
- eliminate dynamic allocation from hot loops,
- reduce logging/I/O in control threads,
- explicit executor/thread-count tuning.

## 6.4 Multithreading warning
Do not assume a QP/NLP solver should consume all CPU cores. Small structured MPC problems can lose time to synchronization overhead. Benchmark one solver thread on a dedicated core versus internal multithreading.

---

# 7. Computational evaluation plan

Computational performance is a thesis result, not an implementation footnote.

## 7.1 Per-component timing
Instrument at minimum:

- input message timestamp,
- compute-start timestamp,
- linearization duration,
- collision-processing duration,
- solver duration,
- compute-end timestamp,
- command/reference publish timestamp,
- medium-planner duration,
- perception/map/SDF update duration,
- end-to-end state-to-command latency.

## 7.2 Statistical reporting
For every real-time-relevant component report:

- mean,
- median,
- p90,
- p95,
- p99,
- max,
- deadline miss count/rate.

Do not evaluate real-time performance using mean latency alone.

## 7.3 Resource reporting

- CPU utilization overall and by major process/thread if possible,
- memory usage,
- solver iterations/status,
- warm-start failures,
- fallback/recovery counts,
- local map update rate,
- planner update rate.

## 7.4 Task-performance metrics

- navigation success rate,
- minimum base/arm/payload clearance,
- collision count,
- false infeasibility / rejected feasible corridor rate,
- path length,
- executed trajectory length,
- traversal time,
- base tracking error,
- arm/end-effector/payload tracking error,
- control smoothness / acceleration / jerk where relevant,
- replanning count,
- time spent in constrained/expensive planning modes,
- percentage of medium-horizon calls avoided by conditional computation.

## 7.5 Fixed benchmark scenarios
Build and keep deterministic scenes such as:

1. Open-space navigation.
2. Static obstacle detour.
3. Worker/cart crossing local path.
4. Narrow gate rejected by conservative footprint.
5. Passage feasible only after payload reorientation.
6. Passage requiring coordinated base yaw + arm motion.
7. Persistent blockage requiring route-level replan.
8. Dense clutter stressing collision evaluation.
9. Infeasible environment.
10. Rapidly changing obstacle near the current MPC horizon.
11. Obstacle course with overhead obstacles that the arm and panel must avoid while the base drives through (for the MPC and medium-horizon phases; the decoupled baselines can only stop and reconfigure or detour). Needs 3D obstacle knowledge for the arm while driving: known geometry, or the lidar once the Octomap insertion fault is fixed or replaced by the MPC's ESDF; the Livox does not see below 0.2 m within 1.5 m.

Use identical scenarios to compare variants.

Live demonstration (MPC and medium-horizon phases): an arbitrary goal anywhere on the map, set interactively (RViz "2D Goal Pose" or equivalent), reached with the full stack. This needs arm-configuration decisions without scripted mission steps, handling of unreachable goals and goals in tight spots, and RViz reaching the container from the macOS host.

---

# 8. Baseline matrix to preserve

| ID | Base global planner | Base local controller | Arm planner/controller | Footprint / geometry | Medium horizon |
|---|---|---|---|---|---|
| B1 | Nav2 | DWB or RPP bring-up | fixed arm | fixed | none |
| B2 | Nav2 | Nav2 MPPI | fixed arm | fixed | none |
| B3 | Nav2 | Nav2 controller | MoveIt | fixed | none |
| B4 | Nav2 | Nav2 controller | MoveIt | dynamic convex-hull (`footprint_mode:=dynamic`, 2026-10-04) | none |
| B5 | Nav2 (route, behaviour tree, recoveries) | custom LTV QP MPC / OSQP, 50 Hz in the campaign (rate is an open decision) (`controller:=wholebody`, implemented 2026-10-13); unscripted arm is the primary row, scripted references a control row | MPC streamed to the JTC | whole-body collision model (URDF primitives + panel, known geometry); base-only costmap footprint, swept-hull slowdown zone | none |
| B6 | Nav2 | acados SQP-RTI MPC variant | MPC + ros2_control | whole-body collision model | none |
| F1 | Nav2 | custom MPC | custom MPC | whole-body predicted geometry | dense medium baseline |
| F2 | Nav2 (route, behaviour tree, recoveries) | B5 following the medium plan by arc length (`reference_source: medium`) | B5, posture targets from the medium plan | B5's whole-body collision model; the medium layer plans with the same geometry and margins | piecewise Bézier, base + six joints, SCP on DAQP, 2.5 Hz on the Mac / 5 Hz profile (`--medium bezier`, implemented 2026-11-02, ADR 0015) |
| F3 | Nav2 | custom MPC | custom MPC | whole-body predicted geometry | MINCO |
| F4 | Nav2 | custom MPC | custom MPC | whole-body predicted geometry | B-spline if implemented |

Additional switches for ablation:

- conditional medium planner on/off,
- staged collision checking on/off,
- low/high fidelity payload geometry,
- solver warm-start on/off,
- 50/100 Hz local MPC,
- default/pinned CPU scheduling.

---

# 9. Key design decisions already accepted

1. **Continuous final planner:** no fundamentally discrete mode planner.
2. **Hierarchical horizons:** Nav2 long range, medium-horizon continuous optimization, short-horizon MPC/QP.
3. **Nav2 retained:** it remains the long-range base-routing tool in the final architecture.
4. **MoveIt is a baseline/tool, not the final local planner.**
5. **Dynamic footprint is a baseline and current-shape safety mechanism, not future configuration planning.**
6. **Current footprint changes should use Nav2's native footprint update mechanism rather than inventing a custom costmap layer solely for current geometry.**
7. **Custom costmap/planning costs remain useful for future state-dependent feasibility, manipulation zones, predicted swept-volume penalties, or route-level information that native current footprints cannot encode.**
8. **Local whole-body MPC eventually owns `/cmd_vel`.**
9. **Medium-horizon planner provides a reference; local MPC is allowed to correct it reactively.**
10. **Default payload posture is desirable:** carry the panel in a favorable transport configuration when possible and deviate only when geometry requires, then return when practical.
11. **Payload is modeled as rigidly attached geometry.**
12. **Collision computation must be hierarchical/staged if it becomes a bottleneck.**
13. **Compact medium-horizon trajectory parameterization should be present from first real Phase 5 implementation.**
14. **Piecewise Bézier is the current first candidate to test; MINCO is the key comparison; B-spline is retained as a local-support candidate.**
15. **SCP/SQP is compatible with any of these trajectory representations.**
16. **Local MPC starts simple:** linearized QP first, acados/SQP-RTI later if justified.
17. **100 Hz local MPC is a design target, not a guarantee; 50 Hz is an acceptable fallback.**
18. **Low-level control may target ~1000 Hz on real hardware, but simulator physics rate limits what is meaningful in Unity.**
19. **Medium planning is asynchronous and must not block the local MPC.**
20. **Conditional computation is designed in early but enabled only after deterministic full-hierarchy validation.**
21. **Structural optimizations early; micro-optimizations late.**
22. **Phase 6 is an optimization/ablation phase, not a rewrite.**
23. **Computational evaluation is mandatory and uses tail latency/deadline statistics.**
24. **Do not let multiple modules publish competing base commands.**
25. **Preserve baselines rather than deleting old implementations after improvements.**

---

# 10. Literature and technical references

## Dynamic footprint baseline
K. Sagar, P. Long, C. G. Santiago, “Convex-Hull Based Dynamic Footprint of Mobile Manipulators for Collision-Safe Navigation in Nav2,” 12th International Conference on Control, Decision and Information Technologies (CoDIT), 2026, pp. 2872-2878. DOI: **10.1109/CODIT70676.2026.11630999**.

## Whole-body SQP-RTI MPC
Y. Wang, R. Chen, M. Zhao, “Whole-Body Model Predictive Control for Mobile Manipulation with Task Priority Transition,” IEEE International Conference on Robotics and Automation (ICRA), 2025, pp. 13356-13362. DOI: **10.1109/ICRA55743.2025.11127515**.  
Project page: https://wbmpc.github.io/

## Payload-carrying whole-body planner
Y. Li, L. Yin, T. Zhang, R. Xue, H. Zhu, N. Chen, S. Liang, Y. Liu, F. Zhang, “Real-time Whole-Body Motion Planning for Mobile Manipulators Carrying Arbitrarily Shaped Payloads via Kinematically-Coupled SVSDF,” arXiv:2608.07005v1, 7 Aug 2026.  
https://arxiv.org/abs/2608.07005

## Hierarchical / bilevel MPC with Bézier representation
W. Du, R. Long, J. Moura, J. Wang, S. Samadi, S. Vijayakumar, “Efficient Whole-Body Model Predictive Control for Online Compliant Dual-Arm Mobile Manipulation,” *Journal of Field Robotics*, first published 17 Aug 2026. DOI: **10.1002/rob.70320**.  
Earlier preprint: arXiv:2410.22910.  
https://doi.org/10.1002/rob.70320

## acados
Official documentation: https://docs.acados.org/  
Relevant features: SQP, SQP-RTI, preparation/feedback split, Advanced-Step RTI, nonuniform grids, partial condensing, HPIPM, code generation.

## Nav2 footprint support
Nav2 footprint setup/tuning documentation: https://docs.nav2.org/  
Nav2 supports polygon footprints and runtime footprint updates through the costmap footprint topic for state-dependent robot shape changes.

---

# Open decisions

Decisions deliberately deferred; resolve them explicitly and record the outcome in the log below.

- **2026-09-28 - Baseline-matrix scope (Section 8).** Decide which baselines are core thesis results and which are optional. Candidate optional items: B6 (acados SQP-RTI) and F4 (B-spline). Until decided, treat B3-F4 as provisional.
  - *Resolved for B6 (2026-10-13):* B6 is optional; the Phase 4 formulation is separate from the solver (stage-wise QP interface, CasADi-generated model shared with an acados build), so adding it stays cheap and its go/no-go belongs to Phase 4B. *Phase 4B-B (2026-10-24):* the in-house HPIPM met the timing bar, so B6 is deferred to Phase 6 as optional (ADR 0013). F4 (B-spline) is **still open**: decide whether it is core or optional before Phase 5. *Resolved for F4 (user, 2026-10-29):* optional, decided at 5B (Phase 5A spec Section 1).
  - *Resolved for Phase 1 (2026-09-28):* Regulated Pure Pursuit is the bring-up controller; both DWB (B1) and Nav2 MPPI (B2) are kept as Phase 1 controller baselines. Initial recoveries are limited to wait and clear-costmap until spin/backup are qualified against the payload footprint.

- **2026-09-28 - Local-costmap ghost clearing.** Removed obstacles leave 50-65 % of their voxels marked in open directions because the simulated Livox reports misses as directionless zero points (docs/experiments/local-costmap). Options: Spatio-Temporal Voxel Layer with time decay (new container dependency), or Unity encoding misses as max-range points at fixed message size for clearing-only rays. Needed before dynamic-obstacle scenarios (3, 10).
  - *Resolved (2026-09-28):* Spatio-Temporal Voxel Layer with 10 s linear decay and a +/-7.2 deg, 1.5-6.0 m clearing frustum; all removed obstacles cleared within 11 s.

- **2026-09-28 - 1.05 m gate with pre-rotated panel.** Standard Nav2 (RPP, STVL, Lattice) stops at the throat because lidar range noise narrows the local-costmap opening to 0.85 m (0.14 m nominal margin per side).
  - *Resolved (2026-09-28):* kept as a Phase 1 baseline finding; a 1.30 m comparison gate (`WideGate_1p30m`, 0.265 m per side in vertical carry) was added and passes.
  - *Update (2026-09-28, controller baselines):* the throat is marginal rather than impassable: 5 of 9 runs passed (RPP 2/3, DWB 2/3, MPPI 1/3), and the failures stop under the collision monitor without contact (docs/experiments/nav2-navigation).

- **2026-09-28 - Arm feedback timeout vs. Unity stream pauses.** Unity's `/clock` and `/arm/state` reach ROS with pauses of 0.25-0.4 s about once a minute and occasionally 0.6-1.0 s, clustered around Nav2 launches and shutdowns. The ROS arm hardware's 0.5 s feedback timeout then latches a fault until arm control restarts; this cost 3 of the 45 batch runs (the runner now restarts arm control between runs). Options: find and remove the pause source (Unity main thread or ROS-TCP endpoint), or revisit the 0.5 s timeout in the arm safety contract. Decide before long unattended runs or arm motion during navigation (Phase 2).
  - *Resolved (2026-09-29):* the pauses come from the ROS-TCP endpoint, whose single thread forwards every Unity stream and blocks inside Fast DDS publish for about 0.3 s whenever ROS processes start or die uncleanly (docs/experiments/ros-tcp-stalls). The 0.5 s timeout is kept; stale feedback now deactivates the arm hardware and a supervisor re-activates it (ADR 0005 amendment). Nav2 already shuts down cleanly on SIGINT, and an orderly lifecycle shutdown did not reduce the pauses; a middleware comparison (2026-09-30) found no pauses with Cyclone DDS, and the ROS side now uses it (ADR 0008); the recovery supervisor stays as a safety net.

- **2026-09-28 - MPPI baseline (B2) tuning.** Stock Nav2 MPPI, forward-only, cuts corners on the home-footprint detours (cross-track p95 0.16-0.33 m, lowest clearance 0.075 m) and ends 0.18-0.50 m from the goal when the final heading change is large, because it turns on a forward arc after the stateful goal checker has latched the position. Keep it stock as the B2 baseline, or tune it (for example allow reversing within the envelope, weight the goal critics, or use a non-stateful goal checker) and keep stock MPPI as a variant.
  - *Resolved (2026-09-29):* keep stock MPPI as the B2 baseline with no further tuning; its corner cutting, goal overshoot, and CPU cost are reported as baseline results. RPP and DWB are the primary Phase 1 baselines.
  - *Update (2026-10-04):* the overshoot is now scored as a failure (`off_goal`, decision log 2026-10-04) instead of a success with a large final error; with the stateful goal checker kept, stock MPPI reaches 12/24 in the Phase 1 rerun and 5/9 in B3.

- **2026-10-01 - Global costmap and transient obstacles (scenario 3 vs. 7).** With live lidar obstacles in the global costmap (the navigation default since 2026-09-30) a crossing worker's walked line stays in the global costmap for the 10 s decay, and the replan-if-invalid tree immediately detours around its far end, where the worker is going: 6/10 successes with 13-20 m paths, against 9/9 on a near-straight 7.9 m route with the static global costmap (docs/experiments/nav2-navigation). The same layer is what makes the persistent blockage (scenario 7) solvable (9/9 against 0/9). Options: (a) keep the default and report both scenarios as Phase 1 baseline behaviour; (b) make the static global costmap the default again and accept scenario 7 failing; (c) keep the global layer but have the tree wait before rerouting around a newly blocked path (for example, replan only after the path has stayed invalid for a few seconds), so transient obstacles are handled locally and persistent ones still reroute; (d) a shorter decay or marking threshold in the global layer only. (c) and (d) change the Nav2 baseline and would need the full scenario set rerun.
  - *Resolved (2026-10-01):* a variant of (c)/(d) at the costmap level: `PersistentObstacleLayer` marks a global-costmap cell only after 2 s of observations (gaps up to 1 s) and clears it 10 s after the last one. Default for navigation from commit `1d04eb4`; 33/33 runs succeeded across scenarios 2, 3, 7, open space and the 1.30 m gate with RPP, DWB and MPPI. Decided before Phase 2 because every later phase follows the Nav2 global route, so the baselines are recorded with this layer from here on; `global_obstacles:=live` and `static` remain for comparison.

---

- **2026-10-03 - MoveIt Octomap insertion fault (Phase 2 Octomap scene source).** With `--scene-source octomap` the filtered Livox cloud contains the whole tall box beside the robot, but MoveIt's Octomap holds only 9-16 voxels on it and a ~5 m^2 artefact layer at 1.0-1.25 m; MoveIt planned through the box and the panel touched it in all 5 runs (docs/experiments/moveit-arm). Find the cause (frame or stamp handling in the point-cloud updater, the Livox cloud layout, MoveIt's self-filter) before any experiment uses perceived obstacles; the B3 baseline uses known geometry. Rechecked after the lidar noise fix (2026-10-03): unchanged (10 voxels on the box, panel contact), so the repeating noise was not the cause.
- **2026-10-03 - CHOMP post-processing for B3.** The B3 pipeline is OMPL RRTConnect with time-optimal parameterization and Ruckig smoothing. CHOMP after OMPL would add obstacle clearance and smoothness (planned clearance to the inflated boxes in `constrained_reconfiguration_mission` was often below 0.02 m). Decide whether to add it as a B3 variant measured on the same missions. Smoothing can also push a grazing OMPL path into the box, which MoveIt then rejects (3 of 12 constrained reconfigurations on 2026-10-03); `ReconfigurePanel` now re-plans up to 3 times within the planning deadline, which CHOMP would make less necessary.
  - *Resolved (2026-10-03):* deferred. With the re-plan B3 needs no smoothing aid, and the B3 baseline stays OMPL + TOTG + Ruckig; CHOMP can be added later as a separately labelled variant on the same missions.
- **2026-10-03 - Arm-tracking CPU headroom (before Phase 4).** With the Octomap scene source, move_group's extra ~35 % of a core pushed the arm controller's path error past the 0.15 rad acceptance in Unity (docs/experiments/moveit-arm). A 50-100 Hz whole-body MPC will load the same container. Measure how much CPU the arm control path can lose before tracking degrades (for example with a synthetic load beside a qualified transition) and decide core pinning or a CPU budget before Phase 4.
  - *Resolved (2026-10-13):* the arm qualification (docs/experiments/wholebody-mpc, "CPU headroom") put the budget at 10 busy threads, the whole 10-core VM: the path error grows from 0.017 to 0.04-0.05 rad median, and the first run above 0.10 rad was a sporadic Unity stall at 12 threads. The MPC used 27-44 % of one core at 50 Hz in the campaign, no core pinning was needed, and stale-feedback braking stays in the node.
- **2026-10-03 - Phase 1 rerun with the persistent global layer.** The B1/B2 controller baselines were recorded before `PersistentObstacleLayer` became the navigation default; only scenarios 2, 3, 7, open space and the 1.30 m gate were rerun with it. Rerun the full Phase 1 scenario set so B1/B2 sit on the same footing as B3 and later baselines. Phase 1 was also recorded with the repeating lidar noise and the 4 sigma self-filter band (decision log 2026-10-03), so every Phase 1 scenario needs the rerun, not only the gates.
  - *Resolved (2026-10-04):* all eight driving scenarios x RPP, DWB, MPPI x 3 and the five plan-only scenarios rerun at `849f19b` with the persistent layer, the corrected lidar noise and the stricter drive scoring (decision log 2026-10-04): RPP 22/24, DWB 22/24, MPPI 12/24 (11 of its failures `off_goal`), no contact; the 1.05 m vertical-carry throat 8/9, the 1.30 m gate 9/9 (docs/experiments/nav2-navigation, `runs-2026-10-04`). These are the B1/B2 baselines from here on.
- **2026-10-03 - The 1.05 m gate under realistic lidar noise.** With independent 0.02 m range noise the gate posts' returns reach about 0.09 m into the throat, which leaves 0.14 m per side in vertical carry; 3 of 9 B3 throat drives failed (RPP 1/3, DWB 2/3, MPPI 3/3) and DWB needed up to 140 s. The local and global voxel layers mark single returns (`mark_threshold: 0`, `voxel_min_points: 0`). Options: keep the gate as the deliberately marginal scenario and report it; require a minimum number of returns per voxel (changes every navigation baseline, so with the Phase 1 rerun); or rely on the 1.30 m gate for comparisons. Decide before Phase 3, whose B4 runs the same missions.
  - *Resolved (2026-10-03):* keep the gate and the stock planner unchanged; the gate is the deliberately tight stress test and the 1.30 m gate the main comparison. Two mechanisms decide a throat drive. (1) The Smac Lattice plan: in the narrow gate it often S-bends (about 0.10 m to one side, then 0.04-0.07 m off centre at the posts) depending on the start pose to the millimetre, with the gate centreline on a costmap cell boundary; 334 of 1925 plans on a grid of starts (-1 to -5.5 m) and goals (-8.4 to -12 m) bent, 26 of 55 on the mission route, none at the wide gate or in open space. It is already in the raw lattice path (primitives: 0.15 m straight steps, smallest lateral move 0.10 m; analytic expansion only within 3 m of the goal), so the smoother is not the cause. `non_straight_penalty` 2.0 with `analytic_expansion_max_length` 6.0 cut it to 1.4 % (0 on the scenario routes) but brought obstacle detours 0.07-0.19 m closer to the box in a live A/B pilot, and no expansion cost limit separates the two (gate cells cost more than the detour shortcuts); `non_straight_penalty` 2.0 alone left 5.5 %. The planner therefore stays stock and the S-bend is a property of the B1-B3 baselines. (2) The effective opening: post cells reach 0.05-0.10 m into the throat (cell quantization plus noise), leaving a centred robot 0.02-0.04 m per side, so a robot reaching the posts a few centimetres off centre or a few degrees turned is stopped (RPP), creeps (DWB) or hesitates (MPPI); this is the fixed-footprint limitation the later phases address. A footprint-switch race found on the way (the mission sent the drive goal before the global costmap had re-inflated for the new footprint) is fixed, but it did not cause the bends: plans made after the fix bend the same way.

- **2026-10-04 - Dynamic footprint updates while driving in `home` (B4).** With the panel horizontal (`home`), `wrist_1` sways by up to 18.9 mrad under base acceleration and turning (vertical carry at most 3.2 mrad), which moves the hull by more than the 0.01 m publish threshold: 35-40 publishes over 5 drives at each gate, each re-inflating both costmaps; no drive failed from it (docs/experiments/dynamic-footprint). Options: keep it (the footprint reflects the measured arm); a larger threshold; grow-only while the base moves (publish only a hull that is not inside the current one grown by the threshold, shrink only at rest) — recommended by the final review: the current rule compares against whichever sway extreme was last published, so the opposite extreme triggers again, and a hull published at the inward extreme can briefly be smaller than the swinging panel (the 0.02 m offset absorbs about one sway amplitude); low-pass or median filtering of the arm joints; or footprints from the arm controller's reference instead of the measured joints. Changing it changes B4, so the regression and the dynamic strategy drives would be rerun. Decide before the later phases compare against B4 on drives in `home`.
  - *Resolved (2026-10-13):* grow-only while the base moves (ADR 0010 note). The motion signal is a non-zero `/cmd_vel` (|v| >= 0.01 m/s or |omega| >= 0.02 rad/s, held 0.5 s) rather than `/odom`, because the arm rocking the simulated base during a reconfiguration flipped the `/odom` rule to grow-only at rest. Reruns recorded in docs/experiments/dynamic-footprint on the final code (`5458e0f`): 9 regression missions 8/9 (the failure is the known 1.05 m throat), no `grow` in any mission and none inside a mission drive; 20 strategy drives 20/20 with no collision; `home` drives publish 4-5 times (2-3 grows, 8 and 12 over the two gates' ten drives against 35 and 40 before), so the sway is real and the aim of at most one publish per drive was dropped.

- **2026-10-13 - MPC rate: 50 or 20 Hz (Phase 4B).** Ruling R26 chose 50 Hz after fix round 1 if p99 < 20 ms, misses < 1 %, no run inside the 0.05 m margin and joint tracking within 0.10 rad. Not all of them held in the campaign (docs/experiments/wholebody-mpc, "Timing"): p99 and misses failed in two cells (`worker_late_crossing_nav`, the scripted constrained mission; runs with sustained collision slack and 400-500 OSQP iterations), 17 of 60 B5 runs were inside the 0.05 m margin, and 20 Hz does not repair the margin (the three 20 Hz overhead runs reached 0.043-0.046 m); tracking held (0.050 rad). Outcomes, times and paths were the same at 20 and 50 Hz, and cycle times are not shorter at 20 Hz, so the slower rate buys CPU share (18-22 % against 34-44 %), not cycle time. Options: keep 50 Hz as the campaign rate, switch to 20 Hz, or keep 50 Hz and change the margin handling (below). Decide in Phase 4B with the horizon, grid and solver sweep.
  - *Resolved (2026-10-24, Phase 4B-B):* 50 Hz is B5's default rate (launch and runner). With HPIPM the MPC p99 is
    3.5-9.1 ms live, and misses are below 0.1 % in every campaign 2 run. Campaign 1's 20 Hz runs also met the
    timing rule, so 50 Hz is a latency choice, not a necessity.
- **2026-10-13 - B5 does not yield to a crossing worker.** `worker_late_crossing_nav` is 0/3 for B5 (RPP, MPPI and B4 3/3; DWB 0/3, which stopped while the worker crossed and then aborted with error 103): all five controllers were at the same place at the worker's trigger and RPP, DWB, MPPI and B4 then held 0.12-0.20 m from the worker's box, but B5 kept creeping at about 0.1 m/s into the lane, ended with its footprint polygon touching the worker's box (no physics contact was recorded) and deadlocked (the worker waits for the lane; the stop zone zeroed the MPC's 0.05-0.10 m/s). The cause was not isolated; candidates are the MPC's prediction of the worker (constant velocity from the Unity ground truth, or a static box) and the route-progress term pulling the base forward. Candidate fixes for Phase 4B/5: a time-to-collision or yield cost with the predicted mover, a larger margin for movers, a progress term that gives way when the stop zone holds the base (the MPC cannot tell it is being held), and prediction-aware moving obstacles in the Phase 5 triggers.
  - *Moved to Phase 5 (2026-10-22, user decision 2026-10-18):* a documented B5 limitation. Since Phase 4B-A the blocked detector ends it as a FollowPath failure (`blocked`, error 105) instead of a silent standstill (V2 `v2_worker_late_crossing_nav` aborted in the exit campaign, 673 blocked cycles).
- **2026-10-13 - The slowdown zone and the B4/B5 comparison.** The collision monitor scales the command to 0.5 in its slowdown zone, which for B5 is the swept hull of the MPC's own plan; the MPC assumes the unscaled command. The zone halved the command for 79-93 % of the moving time in the gate drives (the base moved at 0.46-0.47 of the speed the plan assumed), so B5 was 8-12 s slower than B4 in the vertical-carry gate drives (38.0 against 26.0 s narrow, 32.5 against 24.9 s wide), where B4's zone follows the footprint. B4/B5 times are confounded until this is resolved. Options: give the MPC the scaling as an input and model it, drop B5's slowdown zone (the 3D constraints and the stop zone remain), or compare B4 with a matching zone. A run with the zone off would also show how much it changes tracking and margins (not measured).
  - *Resolved (2026-10-22, Phase 4B-A):* B5's slowdown zone is off by default (`slowdown_zone:=""` false for `wholebody`; `slowdown_zone:=true` is the ablation), and the MPC's base previous control is the executed `/cmd_vel` after the monitor. B4 keeps its zone and the 0.05 m StopZone; the B4/B5 times are compared in the final baseline run with that envelope difference reported (comparability log).
- **2026-10-13 - 3D clearance below the 0.05 m margin.** 17 of 60 B5 runs had a 3D clearance of 0.030-0.046 m without contact: the overhead beam (0.038-0.043 m), the tall box in the constrained mission (0.042-0.045 m; scripted 0.030-0.034 m) and the blocked gate (0.042-0.045 m). The MPC's collision rows hold at the commanded reference (slack at most 0.05 mm in the unscripted runs) while the measured arm lags by 0.004-0.018 rad (of the order of the 0.015 rad hold sag), which is about the 0.005-0.012 m shortfall. I did not compute the panel displacement with forward kinematics. Options: add the reference-to-measured offset to the collision rows, add 1.5-2 cm to the margin, or measure the offset's contribution first. Decide before Phase 5, which relies on the margin when it shapes the arm early.
  - *Resolved in part (2026-10-22, Phase 4B-A):*
    - **The offset does not explain it.** Forward kinematics on the recorded bags put the commanded reference below the margin too (24 of 24 runs).
    - **The cause.** Slack planned on pairs already inside the margin, plus the linearization error.
    - **The change.** The slack of arm and panel rows inside the margin is weighted 30 times (`weights.slack_inside` 3000; base rows keep 100, user decision 2026-10-19), and the criterion is 0.045 m. Unit loop under a 1.34 m beam: 0.036 → 0.051 m.
    - **Exit campaign.** Four of 42 runs remain below 0.045 m (scripted constrained 0.0325 / 0.0446 m, store S 0.034 / 0.042 m), with no contact.
    - **Open for 4B-B:** a second QP iteration per cycle.
  - *Resolved (2026-10-24, Phase 4B-B / 4B-C):* not by a second iteration (it never raised the clearance, ADR 0013)
    or a larger margin (0.065 m stalled the doors). The 4B-C decomposition puts the remaining 1.5-2 cm in execution:
    the state below the margin before each plan, and the arm's lag. The plan-side switches stay off. Campaign 2's four
    runs below 0.045 m were accepted (user ruling); the fix goes to Phase 6 (delay-aware MPC, base tracking).

- **2026-10-17 - Site V2 findings and open items (Phase 4B and later).** From the V2 smoke runs (docs/experiments/site-v2/smoke-runs.md):
  - B5 stalls about 0.3 m before the 1.05 m door of `v2_door_105_nav` in `vertical_carry` from a carry start: the arm reconfigures, the MPC status is `ok` on all 2629 cycles and the command is near zero. A Phase 4B item with the 3D clearance and slowdown-zone decisions above. *Resolved (2026-10-22): `v2_door_105_nav` succeeds in every Phase 4B-A campaign (safety envelope, executed-command feedback).*
  - B1 with RPP reaches the `v2_chicane_nav` goal position and stops at the known RPP rotate deadlock (decision 2026-10-06); B5 passes the same scenario.
  - B1-B4 stop before the H1 scaffold ledger by construction (the local costmap band 0.05-2.0 m marks it); only B5 passes under it. Report it as a property of the 2D baselines, not a regression.
  - H2 (an overhead member that needs reorientation) was dropped on 2026-10-16: FK tops are `home` 1.565 m, `vertical_carry` 1.920 m, `carry` 1.320 m, and the lowest qualified held pose (`lowered`, 1.458 m) is higher than `carry`. It returns when a pose below `carry` is qualified.
  - MPC timing on V2: p99 49.0 / 52.2 / 46.5 / 50.4 ms at 20 Hz (50 ms period) on the tunnel, door, chicane and rough-spine runs, with 15 and 21 deadline misses on the tunnel and chicane runs. Not isolated between site size (about 600 planning boxes) and the 20 Hz bring-up rate; measure it in the Phase 4B sweep before relying on V2 for timing.
  - The missions' MoveIt reconfiguration from the `carry` start is not physically qualified; every V2 scenario starts in `carry` (user decision 2026-10-17).
  - Not built: a switchable cross-fall (1-2 degrees) on one lane section; slopes and ramps (Tier 3, break the planar-base assumption, need their own phase); visual worker figures on the mover boxes.
  - Usability check 2026-10-17 (docs/experiments/site-v2/usability-check.md), items for Phase 4B:
    - (a) B5 stop-zone deadlock at doors entered obliquely: the MPC plans 0.05 m from the real boxes while the collision monitor's StopZone (base hull + 0.05 m against noisy lidar) stops the base; the MPC keeps commanding, slack stays 0 and nothing recovers (the monitor is silent after `stop_pub_timeout`). Seen at the V2 interior 1.05 m doors R4 and store S (20 cm off-centre, 22-29 degrees off-axis) and, before the approach lanes, at door B. Candidate fixes: base clearance in the MPC at least the stop zone margin plus the lidar noise, or the stop zone as an MPC constraint, plus a recovery when commands are blocked. *Resolved (2026-10-22, Phase 4B-A): the StopZone base hull + 0.02 m, the MPC base margin 0.12 m and blocked detection. R4 and store S pass in most runs; what remains is the crooked-door dead end, a Phase 5 limitation.*
    - (b) The posture blend's tight attractor is the fixed `vertical_carry` pose (shoulder pan +90 degrees), so B5 always swings the panel to the left when tight (user observation 2026-10-17). Candidate fix: offer both mirrored tight poses (pan +-90 degrees) and choose by clearance, or a side-free clearance-driven posture. *Resolved (2026-10-22, Phase 4B-A):*
      - **Pose.** `vertical_carry_right` was qualified and added.
      - **Picker.** The side picker scores the first-conflict window, a clearance guard against comfort, and the route ahead.
      - **Results.** `v2_gate_right_swing_nav` swings right 3 of 3; the symmetric gate may take either side.
    - (c) The MPC collision prefilter landed on `site-overhaul` (ee83ae3): the V2 collision step fell from 7.8 to 0.1 ms with identical outputs, so 50 Hz holds on V2 (this supersedes the 20 Hz timing line above).
  - One final baseline run on the final site (and its scenario set) before the thesis tables, which resolves the comparability-log rows.

# Comparability log

The recorded baselines B1-B5 are frozen at the tag `baselines-2026-10-13` (commit `c7dcd3d`):
Phase 1-3 results (docs/experiments/nav2-navigation, moveit-arm, dynamic-footprint) and the
Phase 4 campaign (docs/experiments/wholebody-mpc). Later structural changes are not rerun on
every step; instead each change is listed here with the comparisons it affects, and those
comparisons are provisional until one final baseline run on the final map and poses (before
the thesis tables). When that run is done, each entry is marked resolved with the
like-for-like numbers; the entries stay as the record of what changed.

| Date | Change | Affects | Status |
|---|---|---|---|
| 2026-10-13 | Collision-monitor slowdown zone can be switched off (`slowdown_zone:=false`) | B5 runs with the zone off vs B1-B5 recorded with it on (time, speed, margins) | provisional |
| 2026-10-13 | MPC posture modes (`posture_mode`, `comfort_pose`) and an optional clearance cost | B5 runs with non-default settings vs the recorded B5 (`blend`, straight `home`, no clearance cost) | provisional |
| 2026-10-13 | New qualified bent-arm pose `carry` = `[0, 0.968, -1.735, 0, 0.767, 0]` (qualified 2026-10-13, wholebody-mpc README "carry pose qualification"), now the default `comfort_pose` of B5 (`home` unchanged for B1-B4); the recorded B5 used straight `home` and no slack gate (`--comfort-pose home --no-slack-gate` reproduces it, `--mpc-rate-hz 50` for the campaign rate) | B5 with `carry` vs B1-B4 (and the recorded B5) carrying in straight `home`: different panel height (top 1.32 m against 1.565 m), arm stiffness and sway; same footprint | provisional |
| 2026-10-13 | Slack gate (`slack_gate`, default on): B5 holds instead of executing a planned penetration (slack in the first 1.0 s beyond 5 mm for a pair outside the margin, beyond the current violation for a pair inside it); resumes after 0.2 s of plans clean over 2 s; `--comfort-pose home --no-slack-gate` reproduces the recorded B5 (`--mpc-rate-hz 50` for the campaign rate) | the recorded `worker_late_crossing_nav` B5 rows and the scripted constrained-mission rows (slack up to 0.14 m and 0.19 m), and the `comfort_only` follow-up runs; default B5 runs had slack <= 0.05 mm and should not change | provisional |
| 2026-10-17 | V2 site (`construction_site_v2`, branch `site-overhaul`): 50 x 40 m map (V1 is 40 x 40 m), new scenario set `scenarios_site_v2.yaml` (20 scenarios, all starting in the `carry` pose and footprint profile), switchable Tier 2 disturbances, per-site 2D map band (V1 0.02-3.2 m unchanged, V2 0.02-0.60 m; planning boxes 0.02-3.2 m for both), and `site` selection through the stack ([ADR 0012](adr/0012-site-selection-and-box-proxies.md), [docs/experiments/site-v2](experiments/site-v2/README.md)). V1, its maps and `scenarios.yaml` are unchanged and remain the recorded B1-B5 reproduction site | every V2 scenario: no recorded baseline exists on V2; V2 smoke runs (RTF 1.004 against V1 1.000) are not baseline numbers. B1-B4 at the H1 scaffold ledger stop before it (their 0.05-2.0 m band marks it lane-blocking), B5 passes | provisional until the final baseline run |
| 2026-10-22 | Phase 4B-A safety envelope for B5 (`footprint_mode` `wholebody` only): StopZone base hull + `padding_m` 0.02 + 0.02 m (was + 0.05), SlowdownZone off by default (`slowdown_zone:=true` restores it and turns off the executed-command feedback), FootprintApproach unchanged; MPC base margin 0.12 m (was 0.05); blocked detection (FollowPath fails after 3 s blocked); stop ramp ([ADR 0011](adr/0011-wholebody-mpc-command-ownership.md) amendment) | every B5 run against the recorded B5 (times no longer halved by the slowdown zone; wider base clearance in doors and beside walls); B4/B5 times | provisional until the final baseline run |
| 2026-10-22 | Phase 4B-A B5 formulation: executed `/cmd_vel` as the base's previous control; mirrored tight poses (`vertical_carry_right`) with a side picker, clearance guard and route probe; collision-checked arm braking hold; arm/panel slack weighted 30 times inside the margin (`weights.slack_inside` 3000; arm and panel rows only since `b2c87ae`); one reference sample per cycle for the arm stream, clamped to 0.6 rad/s, and stale arm control as a stale state; no lag compensation (Task 2: the arm lag does not explain the clearance shortfall, so the spec's step 2a was not taken). B5 frozen at `b5-frozen-2026-10-22` ([results](experiments/wholebody-mpc/phase4b-a.md)) | every B5 run against the recorded B5 (swing side, clearance, holds, timing); the recorded B5 is reproduced from `baselines-2026-10-13` only | provisional until the final baseline run |
| 2026-10-22 | V2 scenario set: `v2_gate_right_swing_nav` added (Phase 4B-A), the two Tier 2 terrain scenarios `v2_spine_rough_nav` and `v2_scaffold_tunnel_rough_nav` removed (user decision 2026-10-22: featureless ground for now); 19 scenarios | V2 counts and tables (none recorded as baselines yet) | provisional until the final baseline run |
| 2026-10-23 | Unity arm gravity feedforward (Phase 4B-B, user decision 2026-10-23): `ArmActuatorController` shifts each drive target by the joint's static holding torque over its stiffness (statics of the carried links); on by default since 2026-10-23 (user decision; run suffix `-gff`), the frozen arm with `run_nav_scenario.py --no-arm-gravity-feedforward` or `unity command arm_gravity_feedforward --enabled false`; qualified in the carry suite ([phase4b-b.md](experiments/wholebody-mpc/phase4b-b.md) "Gravity feedforward") | runs with it on vs every recorded run (arm sag removed: carry hold error 0.0075 -> 0.0009 rad; worst tracking error 0.036 -> 0.028 rad; gravity-assisted moves slightly worse). Final baseline run: one arm setting for every baseline | provisional until the final baseline run |
| 2026-10-24 | Unity arm motion feedforward, on by default (Phase 4B-B, user decision after the carry qualification; [ADR 0014](adr/0014-arm-actuator-feedforward.md)): the JTC sends its acceleration (`/arm/command` is a one-point `JointTrajectory`), the actuator adds inverse dynamics of the reference (realized acceleration) and the base's commanded motion; `--no-arm-motion-feedforward` gives the earlier arm (run suffix `-mff` when on). Setpoint preview exists but is off (`-spv` when on) | runs with it on vs every recorded run. Final baseline run: one arm setting for every baseline | provisional until the final baseline run |
| 2026-10-24 | B5 re-freeze configuration installed (Phase 4B-B Task 11, campaign 1): HPIPM backend, panel-vs-arm-link rows, arm/panel margin 0.05 m (unchanged), 50 Hz default (`mpc_rate_hz`, runner `--mpc-rate-hz`; every B5 run now names its rate, `-50hz` / `-20hz`), and the arm stream led by the measured 40 ms actuation delay (`arm_stream_lead_s` 0.04; user decision, option A). The frozen B5 is `test/data/frozen_wholebody_mpc.yaml` / tag `b5-frozen-2026-10-22` | every B5 run against the recorded B5 (timing, clearance, tracking). The lead compensates only B5's own actuation delay, not B1-B4's: state it with any B4/B5 comparison | provisional until the final baseline run |
| 2026-10-24 | B5 arm stream lead back to 0 (`arm_stream_lead_s`, Phase 4B-C, user decision; ADR 0014): the re-freeze configuration of 2026-10-24 without the lead. Phase 4B-C switches added, off by default (`collision.midstage_rows`, `stream_dense_s`, `slack_gate_arm_tolerance_m`, `weights.slack_entry`; their defaults are the frozen behaviour) | B5 runs with the lead (campaign 1 / 1b, the 4B-B lead runs) against later ones | provisional until the final baseline run |
| 2026-10-26 | Demo only: B5 can avoid boxes dragged in the Unity editor (`draggables_topic`, off unless `tools/demo.py drive` sets it; ground truth, like the known movers) | none: scenario runs never set it; the golden test pins the defaults | n/a |
| 2026-10-29 | Unity base breakaway friction feedforward, on by default (Phase 5A Task 1): each wheel's velocity target gets an offset of the measured breakaway (0.268 rad/s) in the command's direction, fading to zero with the measured wheel speed; `--no-base-friction-feedforward` gives the earlier base (run suffix `-bff` when on). Every command from 0.01 m/s / 0.02 rad/s now starts the base; 0.3 m/s and 0.4 rad/s steps unchanged ([phase5a.md](experiments/medium-horizon/phase5a.md)). The operating envelope's breakaway values (0.0375 m/s, 0.07 rad/s) are unchanged in Phase 5A | every baseline (B1-B5) against runs without it: starts from rest, slow approaches, turns on the spot (the RPP rotate deadlock, the gravel goal stop). Final baseline run: one base setting for every baseline | provisional until the final baseline run |
| 2026-10-30 | V2 scenario set: `v2_door_then_beam_nav` added (Phase 5A Task 3, spec Section 5.3): a walled 1.05 m gate in the delivery yard with a 1.23 m beam 1.3 m behind it (scenario obstacles), so the panel must pass the gate vertical and be lowered below 1.18 m right after it; 22 scenarios | V2 counts and tables (none recorded as baselines yet); the Phase 5A campaign A sequencing cell. B1-B4 cannot pass the gate in carry or home and are not a meaningful row here (like the low passes: the beam is above their 2D band) | provisional until the final baseline run |
| 2026-10-30 | Qualified pose `fold` = `[0, 1.236, -2.156, 0, 0.920, 0]` (Phase 5A Task 2; level panel, top 1.20 m) registered in `qualified_payload.json`, the MoveIt SRDF, the runner's poses and Unity's `scenario_place`; a medium-layer seed, not one of B5's posture targets | none recorded: B5's targets are unchanged; runs started in it (`--arm-pose fold`) are new rows | n/a |
| 2026-11-02 | F2, the medium layer above B5 (Phase 5A, `--medium bezier`, run suffix `-f2`; [ADR 0015](adr/0015-medium-horizon-layer.md)), at the 2.5 Hz profile on the MacBook Air (`medium_5hz.yaml` for a faster host) | F2 against B5: campaign 2 (B5) ran without the base friction feedforward, F2's campaigns with it, so the like-for-like B5 row comes from the final baseline run; campaign B's constrained mission ran unscripted where campaign 2 had three scripted runs; F2 runs of different profiles or hosts are never pooled | provisional until the final baseline run |
| 2026-10-22 | Two low-beam demonstration scenarios `v2_low_beam_130_nav` and `v2_low_beam_123_nav` (after the freeze, spec Section 10A); 21 V2 scenarios. Demonstrations, not baseline cells: B5 passes by a side pivot that loads the shoulder outside the qualified envelope; B1-B4 plan through (the 2D band does not see the beam) and would hit the beam; exclude them from baseline runs (`run_nav_scenario.py --site construction_site_v2` with no names runs them) | V2 counts | demonstration only |
| 2026-11-07 | MuJoCo campaign plant accepted ([ADR 0016](adr/0016-mujoco-campaign-plant.md), tag `mujoco-plant-accepted-2026-11-07`): planner campaigns run in process on MuJoCo (ideal and realistic modes; the realistic base on its wheels, URDF-based) | every MuJoCo campaign: its own profile, never pooled with Unity's; differences documented in docs/experiments/mujoco-plant (calibration_notes, commissioning_notes, replicas_notes) | standing rule (no rerun needed) |
| 2026-11-09 | B5 after E1 of the execution fixes ([ADR 0017](adr/0017-slack-gate-absolute-allowance-and-infeasibility-fallback.md)): the slack gate bounds an inside pair's depth (`slack_gate_inside: absolute`), B5 leaves infeasible medium plans after 2 s (`medium_max_infeasible_s: 2.0`); the measured-depth guard off | every B5 and F2 run after it against the frozen tags (`f2-frozen-2026-11-02`, `b5` freezes): MuJoCo F2 contacts 4 -> 0 and step locks 19 -> 0, reached within noise; Unity not rerun (E5) | provisional until E5's re-freeze and the final baseline run |
| 2026-11-14 | B5 after E2 of the execution fixes ([ADR 0018](adr/0018-tracking-model-in-b5-prediction.md)): `breakaway_follows_plan: true` everywhere; MuJoCo plant runs predict with `tracking_model_mujoco.yaml` and correct the turn gain online unless the config names a model | every plant run after it against E1's tags (`absinf`, `abs`) and earlier: reached up in every set, store_room B5 0 -> 20; reproducing an older run needs `--tracking-model none` (the scripts pass it); Unity runs the follow switch, not re-measured (E5) | provisional until E5's re-freeze and the final baseline run |
| 2026-11-19 | Generated routes on the plant (spec 2): the session plans with the Smac Lattice port (`plant_campaign --routes lattice`, run names `-lattice`, summary `routes`) instead of replaying a bag's recorded Nav2 route. A new condition: the recorded routes came from the same planner with Nav2's costmap timing (map updates, TF, start-pose quantization), and the wrapper's conservative swept validation (geometric padding only, Amendment 3) can still reject a plan Nav2 would execute ([Task 13](experiments/plant-routing/implementation.md): campaign B at `e2ff548`: 91/95 recorded, 90/95 lattice; rerun complete at `a1de482` after spec 2 Amendment 3 (a smaller footprint for the conservative sweep check): 91/95 recorded (unchanged), 91/95 lattice, 14 lattice runs with changed times; the conditions also differ in `v2_open_yard_nav`'s goal heading, 3.4 degrees) | every plant run with generated routes against recorded-route runs; tables group by route condition and never pool them | separate condition |
| 2026-11-28 | Phase 5B fixes ([ADR 0021](adr/0021-medium-b5-hand-over.md)): slice 1 (checkpoint 1, 2026-11-26) B5 follows F2's plan by time (`medium_speed_index: trajectory`) and F2 plans skid-steer (skid 5000) with time samples (`sample_dt` 0.2); slice 3 (checkpoint 3) `passage.commitment: true` in F2's shipped profiles | every F2 (medium) plant run after 2026-11-26 against Phase 5A and the medium diagnosis (gap stalls 74 -> 31 -> 5 of 160; door and beam reached about equal; arrivals about 1.25x slower; the door turn earlier); B5-only runs are unchanged | provisional |
| 2026-11-29 | Phase 5B close ([ADR 0021](adr/0021-medium-b5-hand-over.md)): F2's shipped profiles turn on the passage clearance term (`weights.passage_clearance: 200`, `passage.clearance_m: 0.15`, capped per passage) and the inside side rule (`passage.inside_side_rule: true`) | every F2 (medium) plant run after it against checkpoint 3 (`c7d`): the panel passes R4's frame at 0.100 m instead of 0.053 m and the beam at 0.122 m instead of 0.060 m; R4 57 against 59 of 60; gap 155/160 both; `docs/experiments/phase5b/medium_c7d.yaml` reproduces checkpoint 3; B5-only runs are unchanged | provisional |
| 2026-12-01 | Perception Task 1: with generated (lattice) routes the route planner's map includes the scenario's obstacles inside its 0.02-0.60 m band (given: all; perceived: the known ones); scenario obstacles may carry `known: false` (ignored by the given condition, the ROS nodes and Unity) | lattice runs of scenarios with obstacles in that band (`v2_gate_right_swing_nav`, `v2_door_then_beam_nav`, `v2_unknown_pallet_nav` given); other runs and the reference logs byte for byte unchanged ([perception results](experiments/perception/results.md) "Comparability log") | provisional |
| 2026-12-05/06 | Perception Task 7 and checkpoint 2: the whole-body stop check on every command (`plant_campaign --stop-check`, off unless passed; the hold's room after the transport delay, B5's adapted turn map) | runs with the switch; given with it against without: reached equal in every cell of statics, beams, gaps and door; runs without it unchanged | provisional |
| 2026-12-06 | Perception Task 8 (D1-D3): F2 places movers where they are when the robot arrives at the nominal speed; F2's passage logic sees the static geometry only; movers are predicted at most 2 s ahead, then held | every run with movers (the given worker cells: the stopping worker 12/20 -> 15/20, 0 contacts); runs without movers and the reference logs byte for byte unchanged | provisional |
| 2026-12-04 | Perception Task 6b step 3a (29e12b73): the robot model's self-contact pairs (the panel and the arm links against the arm and the base, in robot.xml and robot_wheels.xml) | every plant run: a self-contact now collides and counts in plant_contacts and plant_substep_contacts (none in the recorded runs: the smallest self clearance 4.9 cm); added after the whole-branch review's I7 | provisional |
| 2026-12-04/05 | Perception Task 6b steps 1b-1e (d65b6f50, a485a155, cff3c27d): the route search's refusal retries spare the start's marks (Leg::retry), the adoption connector is checked directly within 1 mm, the blocked connectors capped | lattice runs with a refusal retry or a connector, given and perceived; the reference logs EQUAL; added after the whole-branch review's I7 | provisional |
| 2026-12-09 | Phase 5C ([ADR 0023](adr/0023-workers-in-the-medium-and-route-layers.md)): the worker policy is the shipped default (`workers.policy: true` in `medium.yaml`, `medium_5hz.yaml`, `medium_4joint.yaml`; `plant_campaign --no-worker-policy` for a run without it). With it F2's planning world holds reserved boxes for workers (a walking worker's strips, 0.4 m around every worker), the stepper holds for workers, and the route map has a layer of standing workers' blocks | every plant run with movers after it against the perception phase and earlier (the stopped worker 15/20 -> 20/20 given, 14/20 -> 20/20 perceived; the yielding cut-in 0/20 -> 20/20 given, 20/20 -> 14/20 perceived; crossings 2.9-4.4 s slower). Given runs without movers and every run with `--no-worker-policy`: frame-equal, the reference logs EQUAL. Perceived runs with a worker-sized unknown static shape can differ (`v2_unknown_pallet_nav`, `v2_gate_right_swing_nav`: 4 of 18 control runs, all reached) | provisional |
| 2026-12-09 | Phase 5C: a goal can report "blocked" (`GoalEventKind::Blocked`, the summary's `worker_policy`): a report, not an end; the goal keeps its state and deadline. A wait for a worker is not a stall | runs in which a worker stays in the way now end at the goal's deadline (`timeout`) with a "blocked" report where they ended `failed` (stalled) before; counts of stalls and timeouts in worker cells are not comparable across the change | provisional |
| 2026-12-09 | Phase 5C: scenario movers can pause at their ends (the dwell) and yield or not (`--movers-no-yield`); new cells `v2_worker_cuts_in_nav` (yielding), `v2_worker_walks_in_nav`, `v2_worker_hallway_leaves_nav`, `v2_worker_hallway_stays_nav`, `v2_worker_hallway_detour_nav`; the summary's `worker_stats` (contacts while the robot moved or stood, distances) | new cells have no earlier runs: their baselines are this phase's policy-off sets (`b_given`, `b_perc`, `final_off_*`); the existing scenarios are unchanged (28 scenarios in site V2) | provisional |
| 2026-12-09 | Phase 5C amendment (ADR 0023): after the wait a robot inside a standing worker's block backs straight off (at most `workers.backoff_m` 0.6 m) and may turn the panel away first (`workers.backoff_swing_rad` 0.3 rad); events `worker_backoff_start`, `worker_backoff`; the summary's `worker_policy` gains `backoffs`, `backoff_m`, `backoff_swing_rad` | the perceived yielding cut-in: 6 of 20 runs differ from the closing runs (14/20 -> 20/20 reached); every other run of the amendment's set (174) is frame-equal; `backoff_m: 0` is Phase 5C as merged | provisional |
| 2026-12-08 | Phase 5C whole-branch review: the tracker keeps a worker known standing as a worker when they step aside and are seen partly (829eac6e); not behind the policy switch. Cycles held for a worker are no longer counted as stop-check refusals (8e52db78) | perceived runs with a standing worker, also with the policy off (the 12 policy-off control runs of the closing set: frame-equal); stop-check refusal and ghost-hold counts in worker cells against checkpoint 2 and earlier | provisional |
| 2026-12-09 | Spec 3 ([ADR 0024](adr/0024-live-ros-stack-on-the-plant.md)): B1-B4 run on the MuJoCo plant through the ROS 2 bridge (`run_nav_scenario.py --sim plant`): the plant's base, arm servo and lidar (instant scans) instead of Unity's; the real JTC holds the arm; a contact no longer cancels the drive (counted, as in the in-process runs); the plant's ground truth (`plant_contacts`, `plant_min_clearance_m`) in place of Unity's contacts. In-process F2/B5 unchanged (reference logs EQUAL). | every B1-B4 comparison against B5/F2: the final baseline run moves B1-B4 to the plant (Unity's recorded runs become the cross-simulator check) | provisional until the final baseline run |
| 2026-12-10 | Campaign revision: scenario obstacles take `roll` and `pitch` (the planners' world, the plant, the route map, the perception audit); F2 ships two tilt seeds (`passage.tilt_seeds`, offered only in front of a passage where their room exceeds every other offered pose's by 0.02 m; an admitted seed counts toward the passage clearance's target). On upright cells no change was found where it was checked: the reference logs EQUAL at every task, 5C's 24 perceived control runs (no tilt seed in a seed row, every medium plan equal) and 40 runs on two of E3's cells (no tilt seed named in a log). The rule allows a seed wherever its room exceeds the other poses' by 0.02 m, and the other upright cells are not checked: the final run reports the tilt seeds admitted per cell (their names are in every run log). | F2 on the tilted cells against F2 before the seeds (10 and 4 of 20 against 20 and 19 of 20); F2's numbers on any cell where a tilt seed is admitted; B1-B4 do not run on tilted cells | provisional until the final baseline run |
| 2026-12-10 | Campaign revision Task 11: B5 alone (`--b5-only`, the b5 kind) runs on generated routes; before, only on recorded ones. Generated and recorded routes stay separate conditions (2026-11-19). On three core cells, realistic, 20 seeds, generated routes: door 105 20 of 20, right-swing gate 20 of 20, store room 14 of 20 (the hold at the store's door), no contact; the recorded runs at the same commit were not made (the bags are on a backup drive): Task 11 is closed on the generated half (user, 2026-12-11). | every F2 against B5-alone comparison of the final run (both on the same route source); B5-alone numbers on recorded routes from earlier phases are not like for like with it | provisional until the final baseline run |
| 2026-12-11 | The pipeline is frozen at the tag `pipeline-frozen-2026-12-11` (campaign revision; E5's B5 re-freeze is this freeze). The shipped defaults at the tag: `parallel_seeds: 1`, `workers.policy: true`, F2 at the 2.5 Hz profile (`medium.yaml`; `medium_5hz.yaml` is the 5 Hz profile), `passage.tilt_seeds` on; the final runs take the stop check (`--stop-check`, off in the binary unless named). Reference logs: `docs/experiments/campaign-revision/reference_logs.json` (phase 5B's three runs, unchanged since that phase's close, and one perceived run per tilted cell), the default of `check_reference_logs.py`. Phase 6 decides `parallel_seeds`' default and F2's rate on its host (user, 2026-12-11): a value other than the tag's is a named condition of those runs. The final corpus: `docs/experiments/campaign-revision/corpus_final.json`. | every run of the final baseline run and of Phase 6: they start from this tag; a change to a default after it is a new row here | frozen |
| 2026-12-11 | Phase 6 Task 6: `v2_door_105_mission` has one more step, `navigate: [16.275, 2.5, 1.570796]`, between the reconfiguration and the drive through door B (the alignment in front of the lane). On the plant, B3 and B4 pass the door with it (6 of 6; 0 of 6 before: the door drive stalled in the lane, 5 cm west of the centre line). No tolerance, controller, costmap or collision-monitor value changed; the in-process runs do not read a mission's steps (the reference logs are EQUAL). | B3 and B4 on `v2_door_105_mission`: runs before this date (spec 3's checkpoint 2, Unity's Phase 3 runs) drove the mission without the step and are not comparable with the final runs' | open: resolved by Phase 6's final baseline runs |

# 11. Decision/benchmark log template

Append entries chronologically rather than silently overwriting history.

```markdown
## YYYY-MM-DD - Decision title

Phase:
Component:
Problem / hypothesis:
Variants considered:
Decision:
Reason:
Benchmark scenario(s):
Metrics before:
Metrics after:
Trade-offs / regressions:
Keep old variant as baseline? yes/no
Follow-up:
References:
```

## 2026-10-03 - B3: MoveIt panel reconfiguration at standstill

Phase: 2
Component: `mobile_manipulator_moveit_config`, `mobile_manipulator_manipulation` (ReconfigurePanel), mission scenarios
Problem / hypothesis: A decoupled Nav2 + MoveIt baseline can pass a gate the home footprint cannot by reconfiguring the panel at standstill, while exposing the fixed-footprint limitation.
Variants considered: arm motion while driving (dropped; Phases 4-5), named poses only vs computed panel-pose goals, scripted vs route- or failure-triggered reconfiguration, fixed vs switched vs computed Nav2 footprint, known geometry vs Octomap ([spec](superpowers/specs/2026-10-02-phase2-moveit-b3-design.md)).
Decision: Reconfigure at standstill to computed panel poses in scripted mission steps; switch named footprint profiles (costmaps and collision-monitor zones) after checking the planned and measured projection; known geometry first ([ADR 0009](adr/0009-moveit-panel-reconfiguration-baseline.md)).
Reason: Cleanest decoupled baseline inside the qualified arm envelope; leaves Phase 3 (dynamic footprint) one seam to replace.
Benchmark scenario(s): `narrow_gate_mission` (5), `wide_gate_mission`, `constrained_reconfiguration_mission` (6); RPP, DWB, MPPI x 3.
Metrics before: Phase 1 home footprint detours around the gate in 41-46 s (11 m path); panel pre-rotated crosses in 26-34 s.
Metrics after (rerun 2026-10-04 at `849f19b`, with the lidar noise fix, the re-plan, the footprint refresh wait and `off_goal` scoring): 21/27 missions (RPP 9/9, DWB 7/9, MPPI 5/9), 49/49 reconfigurations (no re-plan needed), no contact, every Unity arm check passes; reconfigure + cross 33-41 s at the 1.30 m gate against 43-45 s for the Phase 1 home detour and 27 s with the panel already vertical; the 1.05 m throat drive passed 7 of 9 (DWB failed twice); three MPPI drives ended `off_goal`; planning 0.02-0.72 s, motion 2.0-5.6 s, `move_group` 3-16 % of a core and 70-71 MB per reconfiguration; MoveIt transitions 19/20 within arm acceptance (the 20th a Unity feedback stall) ([results](experiments/moveit-arm/README.md)). Earlier series are superseded: 2026-10-02 (25/27, repeating lidar noise) and 2026-10-03 at `e4dbc1d` (23/27 as reported, 21/27 rescored).
Trade-offs / regressions: Fixed profiles leave a vertical-carry panel goal +/-0.01 m and +/-0.01 rad; KDL gives a different arm configuration every run; the collision monitor zones must be dynamic for missions; the 1.05 m throat is marginal, and its Smac Lattice plan S-bends depending on the start pose (open decision resolved 2026-10-03: kept as the stress test).
Keep old variant as baseline? yes (Phase 1 B1/B2 unchanged; `dynamic_monitor_zones` defaults to false, since 2026-10-04 `footprint_mode` static)
Follow-up: fix the Octomap insertion fault before using perceived obstacles; CHOMP post-processing (deferred 2026-10-03); Phase 3 B4 on the same missions.
References: docs/experiments/moveit-arm, ADR 0009.

## 2026-10-03 - Independent lidar range noise and a 6 sigma self-filter band

Phase: all (simulation sensor contract)
Component: Unity lidar (`IidNoiseRaycastLiDARSensor`), `livox_robot_filter`
Problem / hypothesis: B3 runs depended on the Play session: in some sessions the robot's own cell was marked in the global costmap at every stop ("Start occupied"; MPPI failed the narrow gate 0/3). UnitySensors' noise job restarted one random sequence every scan, so the "Gaussian" range noise was a fixed per-session pattern (about 3,200 distinct values per 20,000-point scan, never beyond about 3.5 sigma); a large draw on the arm mount leaked through the self-filter in the same spot every pattern cycle.
Variants considered: widen the filter only (keeps the wrong noise); embed and patch the package (500 MB of scan patterns in the repository); a project sensor reusing the package's public jobs with its own noise.
Decision: The robot uses `IidNoiseRaycastLiDARSensor` (noise a pure function of session seed, scan and point index; installed by `configure_mobile_manipulator`), and the self-filter band is 6 sigma (0.12 m) because about 21,000 self-returns a second made 4 sigma leak about 16 a minute (8 in 30 s) into the 10 s voxel memory.
Reason: Every consumer of the lidar (costmaps, Octomap, a later ESDF for the MPC) needs the documented sensor model; the filter must hold with genuine Gaussian tails.
Benchmark scenario(s): B3 missions (27 runs).
Metrics before: 3,177 distinct noise values per scan, identical scan to scan; self-marked frames in whole sessions (old RPP batch, interim MPPI batch).
Metrics after: 19,998 distinct values per scan, sigma 0.0200, 3.3e-5 beyond 4 sigma (Gaussian 3.2e-5); no self-return leak in 600 scans; no self-marked costmap frame in 27 B3 runs.
Trade-offs / regressions: Obstacles within 0.12 m in front of the robot's own surfaces along rays that hit the robot are dropped (inside the robot envelope); realistic noise tails make the 1.05 m throat harder (open decision). The package's depth and RGB-D cameras share the noise bug; any camera added later needs the same treatment.
Keep old variant as baseline? no (the old noise was a defect); Phase 1 must be rerun on the new sensor.
Follow-up: Phase 1 rerun; the 1.05 m gate decision (both done 2026-10-04 and 2026-10-03).
References: docs/experiments/moveit-arm ("Lidar noise and the self-filter").

## 2026-10-04 - A drive succeeds only if the base ends at the goal

Phase: all (benchmark scoring)
Component: `navigate_run` (`drive_status`), mission and navigate tasks, `tools/summarize_nav_runs.py`
Problem / hypothesis: Nav2's stateful goal checker stops checking the position once the base has passed within 0.15 m; stock MPPI then sometimes kept driving on a forward arc while turning to the goal heading, and Nav2 reported success up to 3.8 m from the goal. Missions continued from the wrong place, and success rates counted these drives.
Variants considered: (a) keep the stateful checker and score the final pose; (b) a non-stateful checker (changes the controller behaviour of every baseline).
Decision: (a): a drive is reached only if Nav2 succeeded and the base ended within the goal checker's tolerances plus 0.02 (0.17 m, 0.17 rad, for settling after the result); otherwise `off_goal`, which fails the navigate task and stops a mission. Nav2's own result stays in the report as `nav2_status`; the summarizer rescores older summaries the same way.
Reason: RPP and DWB never ended beyond 0.149 m in 312 successful drives, so the margin separates settling from wandering; the baselines stay stock and the scoring stops overstating them.
Benchmark scenario(s): all Phase 1 driving scenarios and B3 missions.
Metrics before: 25 of 121 MPPI successes (21 %) ended beyond 0.17 m (0.18-3.78 m).
Metrics after: MPPI 12/24 in the Phase 1 rerun (11 failures `off_goal`), 5/9 in B3; RPP and DWB unaffected.
Trade-offs / regressions: Earlier MPPI success counts in the experiment notes are too high (18 Phase 1 summaries and 2 B3 summaries at `e4dbc1d` rescore to `off_goal`).
Keep old variant as baseline? no (scoring fix; Nav2 behaviour unchanged)
Follow-up: none.
References: docs/experiments/nav2-navigation (2026-10-04 full rerun), docs/experiments/moveit-arm.

## 2026-10-04 - B4: dynamic convex-hull footprint

Phase: 3
Component: `mobile_manipulator_geometry`, `dynamic_footprint_node`, `ReconfigurePanel` (dynamic mode), `footprint_mode` launch switch, runner and summarizer
Problem / hypothesis: A configuration-dependent footprint (Sagar et al., CoDIT 2026) makes Nav2 collision-safe for any arm or panel pose without named profiles, without the over-conservatism of an enlarged static footprint, and without Nav2 modification.
Variants considered: hull in a standalone node / in `ReconfigurePanel` / in a costmap layer; centroid padding / exact offset; mesh / disc model; no 2D check / hull check in `ReconfigurePanel` ([spec](superpowers/specs/2026-10-04-phase3-dynamic-footprint-design.md)).
Decision: standalone node on a ROS-free geometry library, single footprint owner chosen by `footprint_mode`, exact 0.02 m outward offset, mesh model by default, hull check against the global costmap ([ADR 0010](adr/0010-dynamic-footprint-ownership.md)).
Reason: the node serves every later phase (demo, MPC comparison) without MoveIt; Nav2 stays unmodified; the exact offset keeps the panel's long edges at the full margin.
Benchmark scenario(s): B3 missions (regression); 1.05 m and 1.30 m gate scenarios with the arm in `home` or `vertical_carry` (strategy comparison); qualified-pose benchmark.
Metrics before: B3 RPP 9/9 missions (2026-10-04 at `849f19b`); static strategies as the paper's baselines.
Metrics after: B4 regression 8/9 with RPP, no contact, no hull refusal; strategies over 60 RPP drives: base-only 12/20 (5 collisions), enlarged 20/20 (two cells detour 11 m instead of 4.65 m), dynamic 17/20 (no collision; 3 throat aborts, base-only's rate in that cell); plan-only with Smac Lattice: dynamic decides 4/4 cells correctly with both models, base-only and enlarged 2/4 each; 11 µs per footprint evaluation, 43-61 µs per node tick, at most 6.2 ms (docs/experiments/dynamic-footprint).
Trade-offs / regressions: in `home` the hull republishes 7-8 times per drive from arm sway (open decision 2026-10-04); the padding makes B4 reject `home` at the 1.30 m gate although the panel passes with 0.03 m per side; the disc model brings no benefit with this panel; B3 missions gain a footprint-ownership preflight.
Keep old variant as baseline? yes (B3 with `footprint_mode:=profiles`, B1/B2 with `static`)
Follow-up: the open decision on in-drive updates; B4 on the Phase 4-5 scenarios (overhead course, demo goals); footprint prediction from future arm poses in Phase 5 (the paper's future work).
References: Sagar et al. (Section 10), docs/experiments/dynamic-footprint, ADR 0010.

## 2026-10-13 - B5: whole-body MPC as a FollowPath server

Phase: 4
Component: `mobile_manipulator_mpc` (`wholebody_mpc_node`), `navigation.launch.py controller:=wholebody`, `navigate_to_pose_wholebody.xml`
Problem / hypothesis: A local MPC that commands base and arm together can take narrow passages and overhead obstacles that the decoupled baselines (arm still, or reconfigured at standstill) cannot, while Nav2 keeps routing and recoveries.
Variants considered: Nav2 controller plugin / own `FollowPath` action server / node outside the behaviour tree; base command straight to `/cmd_vel` or into the collision monitor; footprint for the zones: B4 hull or base-only stop with a swept-hull slowdown ([spec](superpowers/specs/2026-10-11-phase4-wholebody-mpc-design.md)).
Decision: own-process `FollowPath` server named by the behaviour tree; `controller_server` and `velocity_smoother` not started; command into the collision monitor's input so it stays the only `/cmd_vel` publisher; `footprint_mode: wholebody` with a base-only stop zone and the swept hull of the plan as slowdown zone ([ADR 0011](adr/0011-wholebody-mpc-command-ownership.md), ADR 0010 note).
Reason: Nav2's goal handling, recoveries and result reporting are reused unchanged; single-publisher authority and the last safety layer survive (ADR 0006); B1-B4 stay untouched as baselines.
Benchmark scenario(s): the 8 Phase 1 driving scenarios, 3 B3 missions, 2 worker scenarios, 2 overhead courses; three runs per cell (docs/experiments/wholebody-mpc).
Metrics before: RPP 22/24, DWB 22/24, MPPI 12/24 on the driving scenarios; B4 56.4-60.2 s on the gate missions; B1-B4 0-1/3 on the overhead course.
Metrics after: B5 23/24 driving, 18/18 missions (9 unscripted, 9 scripted), 6/6 overhead, `worker_stops_in_lane_nav` 3/3, `worker_late_crossing_nav` 0/3; 143 runs with no contact; p99 cycle 10.6-14.9 ms at 50 Hz.
Trade-offs / regressions: the slowdown zone halves the command near obstacles and the MPC does not model it (B4/B5 time comparison confounded); the 2D stop zone can hold the robot where the 3D model sees clearance; known geometry makes the overhead comparison one of knowledge as well as control.
Keep old variant as baseline? yes (B1-B4 unchanged)
Follow-up: open decisions 2026-10-13 (slowdown zone, crossing worker, clearance, rate); Phase 4B timing sweep.
References: docs/experiments/wholebody-mpc, ADR 0011, Wang et al. ICRA 2025, Du et al. JFR 2026, Li et al. arXiv 2608.07005.

## 2026-10-13 - B5: unscripted arm configuration is the primary result

Phase: 4
Component: MPC cost (posture preference, panel references), runner `--references`
Problem / hypothesis: B3/B4 get the panel pose from scripted mission steps; a whole-body planner should choose the configuration from the situation.
Variants considered: scripted route-anchored references only / unscripted posture preference only / both ([spec](superpowers/specs/2026-10-11-phase4-wholebody-mpc-design.md), Sections 3 and 6).
Decision: the default (`references:=none`) has no panel reference; two soft attractors, `home` and `vertical_carry`, blend continuously by the tightness alpha computed from the clearance `home` would have along the horizon (0 above 0.30 m, 1 at the margin, 1 s low-pass), and the collision constraints shape the rest. Scripted references (`references:=scripted`) only as a control row on the three B3 missions.
Reason: a scripted reference measures the script, not the planner; a continuous preference avoids a mode switch and chatter; the horizon-only lookahead exposes the Phase 5 motivation honestly.
Benchmark scenario(s): all B5 cells; scripted control on `narrow_gate_mission`, `wide_gate_mission`, `constrained_reconfiguration_mission`.
Metrics before: n/a (new).
Metrics after: unscripted and scripted both 9/9 on the missions, no contact; unscripted 2.3-4.0 s slower and less clearance at the gates (0.109/0.151 against 0.154/0.277 m); from a `home` start B5 raised the panel for the gates and took the straight line in 37.7 s and 32.5 s against 44-45 s detours; it used configurations beyond the two named poses in 16 of 45 unscripted runs, all near obstacles.
Trade-offs / regressions: unscripted runs came to 0.038-0.045 m of the beam, tall box and blocked gate; the horizon is 2 s, so a late-needed change can be too late (one narrow-gate run was held at the gate; late crossing deadlock).
Keep old variant as baseline? yes (scripted row)
Follow-up: Phase 5 foresight; margin handling (open decision).
References: docs/experiments/wholebody-mpc (Missions, Findings 2 and 6).

## 2026-10-13 - B5: the JTC streaming contract

Phase: 4
Component: `wholebody_mpc_node` arm path, `controllers.yaml` (unchanged)
Problem / hypothesis: Streaming the predicted trajectory to the existing JTC every cycle is enough, with no custom arm controller.
Variants considered: stages 1..N only / start at the commanded reference with a braking tail / `allow_nonzero_velocity_at_trajectory_end: true` / forward command controller / custom `ros2_control` controller.
Decision: each trajectory has point 0 at about t = 0 on the commanded reference, the plan stages, and a braking tail of at least 0.5 s ending at rest; the MPC's arm x0 is the reference while within 0.15 rad of the measured joints, else the measured joints (re-anchor); stops stream a braking hold within the arm's acceleration limit; the JTC flag stays false (rulings R21, R24; [ADR 0011](adr/0011-wholebody-mpc-command-ownership.md)).
Reason: with the flag true a dead MPC leaves the arm commanding the last velocity; JTC rejects trajectories that end moving; stages 1..N alone start from the measured state each cycle and a gravity-loaded joint creeps.
Benchmark scenario(s): JTC streaming qualification at 20 and 50 Hz; the B5 bring-up and fix-round runs; the campaign.
Metrics before: `wrist_2` 0.12 rad off the plan at 20 Hz and stalled 0.19 rad above it at 50 Hz; narrow gate 3D clearance 0.014 and 0.030 m at 50 Hz.
Metrics after: JTC error at most 0.067 rad (campaign 0.050 rad), `wrist_2` at its hold sag, narrow gate 0.0997 m, 0 re-anchors in the campaign; stop decelerations 0.78-0.84 rad/s^2 against the 0.61 limit (the catch-up from the measured velocity).
Trade-offs / regressions: collision rows see the reference, not the measured arm (open decision: clearance below the margin); B3 keeps its recorded controller settings.
Keep old variant as baseline? yes (B3/B4 controller unchanged)
Follow-up: custom controller only if tracking limits clearance.
References: docs/experiments/wholebody-mpc ("JTC streaming", "Fix round 1").

## 2026-10-13 - B5: 50 Hz MPC rate, with a caveat

Phase: 4
Component: `wholebody_mpc_node` rate, `mpc_rate_hz`, `fallback_s`
Problem / hypothesis: The roadmap's main target is 50 Hz; bring-up ran at 20 Hz until the arm tracked at 50 Hz.
Variants considered: 20 Hz / 50 Hz / 100 Hz (not tried; the controller manager and Unity physics run at 50 Hz).
Decision: run the campaign at 50 Hz after fix round 1 (ruling R26: p99 < 20 ms, misses < 1 %, no run inside the margin, tracking within 0.10 rad, all four held in the fix-round 50 Hz rows); the fallback budget is time-based, K = ceil(0.3 s x rate) (R27).
Reason: bring-up showed host stalls of 0.3-0.4 s that three fixed fallback cycles (60 ms at 50 Hz) did not cover.
Benchmark scenario(s): bring-up set at 20/50 Hz; `wide_gate_mission` and `overhead_course_nav` timing runs; the campaign.
Metrics before: 50 Hz bring-up p99 16.7-18.8 ms with 0.6-0.9 % misses and a braked `FollowPath`.
Metrics after: p99 10.6-14.9 ms (cell medians), 49 of 54 runs under 20 ms, MPC process 27-44 % of a core in the campaign (43-47 % in the fix-round rate probe); outcomes the same at 20 Hz.
Trade-offs / regressions: the R26 conditions did not all hold in the campaign (two cells over p99 and misses, 17 of 60 runs inside the margin); the cycle time is not shorter at 20 Hz.
Keep old variant as baseline? yes (20 Hz is `mpc_rate_hz:=20`, default of the launch file)
Follow-up: open decision on the rate; Phase 4B sweep.
References: docs/experiments/wholebody-mpc ("Timing at 20 and 50 Hz").

## 2026-10-13 - B5: known-geometry obstacle model and known movers

Phase: 4
Component: `mobile_manipulator_mpc` world model, `known_boxes` loader, `/scenario/movers`
Problem / hypothesis: The MPC needs exact obstacle geometry for 3D constraints; the Octomap path is faulty and a perceived distance field is a separate research item.
Variants considered: known boxes (the world B3's MoveIt uses) / perceived distance field from the lidar / Nav2 costmap; movers as ground truth with a constant-velocity prediction / no movers.
Decision: known geometry (exported map boxes plus scenario boxes, optional height offset) through exact FCL distances on the URDF primitives and the payload box; movers from Unity ground truth on `/scenario/movers` with constant-velocity prediction; results labelled "known geometry, known movers"; the distance query sits behind an interface for a later field backend.
Reason: tight clearances (the 1.05 m gate leaves 0.02-0.04 m per side in the costmap) need exact geometry; it keeps B3 and B5 on one world; the perception baseline stays separate and unscheduled.
Benchmark scenario(s): the campaign, notably the overhead courses and the worker scenarios.
Metrics before: costmap-band controllers cannot pass the beam and plan under it blind (the beam is outside the lidar's 5 m range at the start).
Metrics after: B5 3/3 on both overhead courses, 3D clearance to the beam 0.038-0.043 m; worker scenarios 3/3 and 0/3 with known movers.
Trade-offs / regressions: the overhead comparison measures knowledge as much as control; free drive without a scenario knows only the map boxes, not the scenario's obstacles; the stop zone sees only lidar points up to 0.60 m.
Keep old variant as baseline? yes
Follow-up: perception baseline with a 3D safety check (unscheduled); moving obstacles in the Phase 5 triggers.
References: docs/experiments/wholebody-mpc (Findings 3 and 6), spec Sections 4 and 11.

---

- **2026-10-06 - RPP cannot start an in-place turn from rest.** Goals behind the robot, or a heading change above 0.785 rad after the base has stopped turning, abort: RPP's `rotateToHeading` clamps its command to the measured yaw rate +/- `max_angular_accel` x 0.05 s = 0.04 rad/s, below the base's 0.07 rad/s yaw breakaway, so the base never starts and the clamp never opens (docs/experiments/nav2-navigation, known limitation). `max_angular_accel` 1.6 at runtime let the same goal succeed. No scripted scenario reaches this case. Options: raise `max_angular_accel` and use `PoseProgressChecker` (changes the RPP baseline, so every RPP baseline is rerun), or leave RPP as it is.
  - *Resolved (2026-10-10):* not fixed. The Phase 4 MPC replaces RPP as command authority, and the recorded RPP baselines (B1, B3, B4) stand because no scenario reaches the case. Free drive with RPP can hit it; the runtime parameter is a demo-only workaround. The Phase 4 MPC must handle the breakaway itself (Phase 4, environmental input).
  - *Update (2026-10-13):* B5 handles it: its output stage raises a planned command below the breakaway to the breakaway while the base is at rest, and a goal behind the robot from rest succeeded in every probe (0.105-0.143 m from the goal, 15.6-19.8 s) at 20 and 50 Hz.

## 2026-10-17 - Construction site V2 and site selection

Phase: between 4 and 4B
Component: `ConstructionSiteV2` scene, `tools/site_kit` and `tools/blender/site_kit`, `ScenarioConfig` resolver and the `site` argument, `scenarios_site_v2.yaml`
Problem / hypothesis: V1 grew one test at a time and does not read as a construction site; Phase 4B and the thesis tables need an organized site with every test feature, and the stack needs the site as an explicit input.
Variants considered: a ring-road layout; one map hard-coded per branch; colliders on the visual meshes; baked lighting (design spec Section 1).
Decision: a spine-road layout built from a modular kit with box proxies as the only colliders; one scenario file per site naming it, one `site` argument; per-site 2D map band; switchable Tier 2 disturbances ([ADR 0012](adr/0012-site-selection-and-box-proxies.md)).
Reason: scenarios stay reproducible per site, V1 stays byte-identical, and the lidar, the maps, MoveIt and the MPC see the same geometry.
Benchmark scenario(s): 20 V2 scenarios (plan-only check 60/60 matches); eight B1/B5 smoke runs.
Metrics before: V1 `open_space_nav` real-time factor 1.000.
Metrics after: V2 `v2_open_yard_nav` real-time factor 1.004; B5 MPC cycle p99 46.5-52.2 ms in the V2 smoke runs at 20 Hz (50 ms period; 15 and 21 deadline misses on the tunnel and chicane runs), against 10.6-14.9 ms at 50 Hz in the V1 campaign. The rate and the site both differ and the V2 runs are single smoke runs, so this is not a like-for-like comparison; V2 has about 600 static planning boxes against 28.
Trade-offs / regressions: V2's 2D map lacks overhead members and door heads, so B1-B4 meet the H1 ledger only through the local costmap.
Keep old variant as baseline? yes (V1 and `scenarios.yaml` unchanged)
Follow-up: open decision 2026-10-17 (V2 findings); final baseline run on the final site.
References: docs/experiments/site-v2, docs/superpowers/specs/2026-10-16-construction-site-v2-design.md.

## 2026-10-22 - Phase 4B-A: B5 behaviour fixes and the first freeze

Phase: 4B-A
Component: B5 (wholebody MPC node, side picker, slack gate, safety envelope), the scenario runner
Problem / hypothesis: B5's first exit campaign had a contact, aborts at R4 and store S, and a 3D clearance shortfall; the safety envelope halved its speed.
Variants considered and decisions: recorded per problem in [phase4b-a.md](experiments/wholebody-mpc/phase4b-a.md) ("Campaign history", "Fix round evidence", "Exit criteria", "Limitations carried forward") and the comparability log rows of 2026-10-22.
Decision: freeze B5 at `b5-frozen-2026-10-22` with the shortfall reported and handed to 4B-B (user ruling).
Keep old variant as baseline? the recorded B5 stays reproducible from `baselines-2026-10-13`
Follow-up: Phase 4B-B.
References: docs/superpowers/specs (4B-A design), docs/experiments/wholebody-mpc/phase4b-a.md.

## 2026-10-23 - Phase 4B-B: an offline replay bench as the sweep instrument

Phase: 4B-B
Component: `mpc_replay`, `tools/mpc_sweep.py`
Problem / hypothesis: settling rate, horizon and solver live would cost a campaign per variant on a thermally limited host.
Variants considered: live sweeps only; closed-loop simulation in the unit-test plant; open-loop replay of recorded states.
Decision: open-loop replay of `Controller::step` on recorded B5 states (computation and plan quality; closed-loop outcomes stay live).
Reason: about 1500 replays in a day against two live campaigns; fidelity checked against the recordings.
Metrics: fidelity 93.7 % of stage-1 states within 1 mm on the old bags (an offset in what they recorded, fixed in the node); campaign 1 re-checks it strictly.
Trade-offs / regressions: open loop cannot show tracking or closed-loop clearance; one store-room run stays at its live clearance whatever the margin.
Follow-up: deferred: compute the bench diagnostics on one repeat only.
References: docs/experiments/wholebody-mpc/phase4b-b.md "Replay bench", "Problems and resolutions" 1-4.

## 2026-10-23 - Phase 4B-B: HPIPM replaces OSQP; the second QP iteration is dropped (shortlist, before campaign 1)

Phase: 4B-B
Component: `HpipmSolver` (`hpipm_vendor`), `Controller` iterations
Problem / hypothesis: OSQP's p99 reaches 25 ms at N 20 near obstacles (500 ADMM iterations); a second QP iteration was meant to fix the clearance shortfall.
Variants considered: OSQP tolerance, iteration and rho settings; HPIPM modes, partial condensing and warm start; N 10/15/20/30, dt 0.075-0.15; RTI split; deadline cap; one or two QP iterations; acados (B6, deferred to Phase 6 as optional).
Decision: HPIPM (balance mode, no condensing, cold start), N 20, one QP iteration, panel-vs-arm-link rows on; RTI split and cap off.
Reason: only HPIPM passes the timing rule (p99 worst run 4.48 ms, max 5.63 ms against OSQP 24.49 / 25.54 ms); the second iteration never raised clearance and doubled the time.
Metrics before / after: see phase4b-b.md "Finalists".
Trade-offs / regressions: a vendored C library (BLASFEO/HPIPM) with host-specific x86 kernels.
Keep old variant as baseline? OSQP stays selectable (`solver.backend: osqp`)
Follow-up: ADR 0013 after campaign 2.
References: phase4b-b.md "Offline sweep"; "Problems and resolutions" 6-13.

## 2026-10-23 - Phase 4B-B: arm and panel collision margin 0.065 m (provisional, campaign 1)

Phase: 4B-B
Component: `collision.margin_m`
Problem / hypothesis: plans dip about 1 cm between their 0.1 s collision stages, below the 0.045 m clearance criterion.
Variants considered: margin 0.05 / 0.065 / 0.07 m (bench); a finer grid; continuous-time collision rows (Phase 6).
Decision: 0.065 m for campaign 1; back to 0.05 m if it slows the low-beam or gate passes.
Reason: between-stage clearance share 0.9932 -> 0.9984 in the shortfall runs; 0.07 m adds little and holds more.
Trade-offs / regressions: 23 % more holding cycles in the bench; campaign 1's first narrow-gate run held about 100 s and aborted (cause under analysis).
Follow-up: the campaign 1 analysis decides between the margin and motion feedforward.
Outcome (campaign 1, 2026-10-23): **rejected, back to 0.05 m.** The 1.05 m doors need the panel inside 0.065 m (room R4 0/4, store S 2/4, one 100 s gate hold); the user chose motion feedforward for the tracking half of the shortfall (option A).
References: phase4b-b.md "Margin check"; "Problems and resolutions" 14, 21-23.

## 2026-10-23 - Unity arm gravity feedforward, on by default

Phase: 4B-B
Component: `ArmActuatorController` (Unity), the runners
Problem / hypothesis: the feedback-only arm drives sag under gravity (carry: elbow 0.0075 rad) and trail their reference, the shortfall's second cause.
Variants considered: Unity's `GetJointGravityForces` (zero for the floating root); `jointForce` each step (moving joints lag); drive-target shift by torque / stiffness.
Decision: drive-target shift from the statics of the carried links; on by default (user decision), `--no-arm-gravity-feedforward` is the frozen arm.
Reason: carry hold error 0.0075 -> 0.0009 rad; worst tracking error 0.036 -> 0.028 rad over the carry suite.
Trade-offs / regressions: gravity-assisted moves 0.020 -> 0.024 rad (the sag used to hide the drives' dynamic lag).
Keep old variant as baseline? yes (switch off)
Follow-up: motion feedforward (decision after campaign 1); an ADR for actuator feedforward amending ADR 0004.
References: phase4b-b.md "Gravity feedforward"; "Problems and resolutions" 16-18; comparability log 2026-10-23.

## 2026-10-24 - Phase 4B-C: MPC-side clearance switches stay off; no arm stream lead

Phase: 4B-C
Component: `Controller` (mid-stage rows, slack gate), the arm stream, `wholebody_mpc.yaml`
Problem / hypothesis: the 3D clearance shortfall (scripted constrained 0.02-0.036 m) was decomposed into plan-side dips between stages and the arm's lag; making the plan keep the margin along its path should recover most of it.
Variants considered: mid-stage collision rows; a dense arm stream from the plan's model; an arm/panel slack-gate tolerance and an entry slack weight (collision over references); a true-clearance check in the gate (spike); the 40 ms lead.
Decision: all switches implemented and tested, off by default; lead 0; no true-clearance check.
Reason: on (bench and 8 live runs) the plan keeps its margin (stage points 0.048-0.050 m) but measured clearance does not change (scripted 0.028-0.045 m against 0.031-0.036 m), door successes 1 of 4 against 4 of 6 (the crooked-door dead end more frequent), timing about doubles (bench p99 2.9 -> 5.6 ms). The remaining loss is the state below the margin before each plan and the arm's execution.
Trade-offs / regressions: none at the defaults (golden test); the far-stage linearization gap of the slack gate stays (documented).
Keep old variant as baseline? yes (the defaults)
Follow-up: Phase 6: delay-aware MPC and base tracking for the execution layer; the switches for a revisit there.
References: phase4b-c.md; ADR 0014 "Revisit"; comparability log 2026-10-24.

## 2026-10-30 - Phase 5A: the medium layer's solver, representation and seeds (Task 9)

Phase: 5A
Component: `mobile_manipulator_medium` (problem, SCP, planner, `medium.yaml`), `mobile_manipulator_mpc` (`generate_model.py`, `CollisionModel`)
Problem / hypothesis: the open-loop bench found 45 % of plans feasible and a full multi-start at 0.93 s; the plan's rule chooses the QP backend and the representation by cycle p99 at the best convergence.
Variants considered: HPIPM dense, OSQP, DAQP at 1e-6 / 1e-8; segments 4-10, horizon 6-10 s, samples 0.1-0.16 s, 4 or 6 joints, torque rows every sample or 0.4 s; contact-point collision rows; seeds from recorded motion (oracle) and paced along the route; a slower cost reference; clearance weights 0-20; periodic full multi-start or seeds in turn.
Decision: DAQP 1e-6; 0.16 s samples, 8 s horizon; all six joints with 6 segments and 15 SCP iterations (user decision after the follow-up; 4 joints with 8 segments the comparison option); cap 0.14 s; CasADi-generated static torque with its exact Jacobian; seeds paced along the route and slowed where it is tight (the cost keeps the full reference); clearance weight 8; speed bounds from the measured speed; one pose seed per cycle beside the incumbent (a new goal still solves every seed); contact-point rows available, off.
Reason: corpus cold plans ok 125 -> 226 of 278 (every ok plan of the recorded cells also progressing); 5 Hz under the cap: mean 58 ms, p99 142 ms, none over 150 ms (gate p99 150 ms).
Trade-offs / regressions: a same-goal route update no longer solves every seed at once (store warm ok 550 -> 545 of 683 at the time); 0.16 s samples are coarser than B5's 0.1 s (between-sample clearance is Task 12's to check).
Keep old variant as baseline? the representation and backend options remain in `medium.yaml` and `medium_bench`.
Follow-up: Task 12 (closed loop): motion quality for both arm masks; Phase 6: tilted openings, contact points.
References: [phase5a.md](experiments/medium-horizon/phase5a.md) "Open-loop bench, solver and seeds".

## 2026-12-11 - Phase 6 planning: the final run, the ablations and the timing on one PC, the pipeline unchanged

Phase: Phase 6 (planning; the user's rulings of 2026-12-10 and 2026-12-11)
Component: the tools of the final evaluation (`tools/phase6/`, to be built), the campaign session's timing record, variant configuration files, the door missions' steps; no planner, controller or perception code
Problem / hypothesis: the thesis needs main tables, ablations and timing evidence (RQ1 to RQ4) from one frozen pipeline on one named host; the Mac throttles and cannot carry timing claims, and two settings (F2's rate, `parallel_seeds`) were left open at the freeze.
Variants considered: the final run on the Mac (rejected: fanless, timing depends on its temperature); the Intel i5-14600KF under Windows and WSL2 as the reference host (rejected: no native Linux, performance cores cannot be pinned; its rehearsal was dropped too, user 2026-12-11); a live real-time run of the whole loop as RQ4's evidence, which needs an asynchronous planner (optional separate spec: the measured solve times under the assumed delay carry the claim); one ablation per switch on the whole corpus (rejected: layout A, each switch on the core's navigate cells and the sets it acts on); a tolerance or controller change for the door missions' stall (rejected: a scenario-side step only).
Decision:
- The reference host is the Ryzen 7 7800X3D on its native Linux boot (the baselines, the final run, the timing); its Windows boot keeps development, the viewer and the demo, and no Unity Editor is set up on Linux (user, 2026-12-11). The Mac builds the tools, tries the door missions' step, makes a dry run and runs its half of the host transfer check; then the phase pauses until the Ryzen is ready. The Intel's rehearsal is dropped (user, 2026-12-11): the two-seed rehearsal is the reference host's first step. A table holds one host, one tag, one seed count.
- 20 seeds a cell (1-20); 50 only if the cluster is available, and a 50-seed table replaces a 20-seed table only when complete.
- The pipeline is not changed. Allowed: tools, measurement code proved by equal reference logs, configuration files that differ in the ablated keys only, the door missions' alignment step.
- F2's rate and `parallel_seeds` are decided on the reference host over four candidates (2.5 or 5 Hz, 1 or 4 workers): a candidate must hold the timing limit (solve p99 at most 75 % of its cap); the rate is judged first, then the workers. The rule as the user loosened it (2026-12-11, "if we can get 5 Hz on the PC then it is better"): 5 Hz, the design rate, is taken when it is not worse than 2.5 Hz; four workers must also be better in at least one set and condition (p < 0.05, not adjusted). "Worse" is significantly fewer goals reached in a set and condition (paired exact McNemar, Holm over the sets and conditions, p < 0.05) or significantly more contact runs there (exact McNemar on the pairs' contacts, p < 0.05, not adjusted). Added after the rule's review: "worse" is also judged over all sets of a condition (the same tests on all its pairs, not adjusted), so that a small loss in every set counts; four workers must reach more goals over all pairs than they lose; 5 Hz with four workers must also be not worse than the tag. The first version asked for a shown gain for the rate too and let one more contact run in any set veto a change. The user names the profile at checkpoint 1.
- RQ4's evidence is each layer's compute time against its period from raw per-cycle samples (mean, median, p90, p95, p99, max, share over the budget), F2's solve time under the delay the campaigns assume, and the process's load; one run at a time, pinned.
- B1 to B4 run one stack per container at 1x; faster only if a probe cannot tell the results apart. A run the stack itself spoiled (bridge stall, late steps of 1 % or more, arm controller missing, a crashed process) is invalid and rerun up to twice with all attempts kept; nothing else is rerun.
- The door missions get an added `navigate` step on the door's centre line if a trial on three seeds clears the stall; else the stock result stands.
- After the whole-branch review (2026-12-11, before any run of record): a table also holds one build (the campaign binary and the tree of `ros2_ws/src`); the baselines run with no in-process run set beside them and a timing run set runs alone (a lock on the host), since the number of stacks is qualified without other load; a baseline's contact counts up to its task's end, as an in-process run's does up to its goal; a run that never started (its container was down) is no run. The user's rulings at the pause (the tilt table, the transfer check's contact criterion, the loosened rule for the rate, the baselines alone, the invalid runs) are in the results file ("Decided by the user").
- Fourteen ablations (A1 to A14; the design's 5.6), the tilt seeds among them; B5's second QP iteration is not ablated (host-dependent; Phase 4B-B's record is cited).
- The main tables report goals reached and expected outcome met; the three missions are B3's and B4's and stand beside F2's and B5 alone's navigate rows; the tilt seeds admitted are reported per cell.
- An asynchronous planner is an optional later spec, not Phase 6.
Reason: results that depend on one named, pinned host and one tag can be reproduced and defended; a frozen pipeline keeps the ablations comparable with the main tables.
Benchmark scenario(s): the final corpus, `docs/experiments/campaign-revision/corpus_final.json` (46 cells, six sets).
Metrics before: none on the reference host (all ensembles so far are Mac runs at 2.5 Hz).
Metrics after: Phase 6's results.
Trade-offs / regressions: the phase waits for the Ryzen (about three weeks from 2026-12-10); the Mac's ensembles are not reused in the tables.
Keep old variant as baseline? n/a
Follow-up: F4 (B-spline) stays optional future work; the door missions' step, tried on the Mac, is tried again on the reference host.
References: [design](superpowers/specs/2026-12-10-phase6-final-evaluation-design.md), [plan](superpowers/plans/2026-12-11-phase6-final-evaluation.md)

## 2026-12-10 - Campaign revision: tilted passages, the showcase, the final corpus, B5 alone on generated routes

Phase: roadmap step 7 (campaign revision), before the freeze and Phase 6
Component: the scenario format and the worlds built from it, the medium planner's seeds, the session, the campaign tools, the Unity plant viewer
Problem / hypothesis: the campaign had no passage that needs a tilted panel, no single corpus for the final run, and B5 alone could not drive the routes F2 drives in the final run.
Variants considered: tilted geometry in the site itself (rejected: the Unity kit, the site builder, both exporters, the Nav2 map and B1-B4's tools would all change; scenario obstacles carry the tilt instead); more additions to V2 (rejected by the user, 2026-12-09: V2 is rich enough, "richer V2" closed); the showcase as a campaign cell or under a `v2_` name (rejected: a demo world, and `v2_*` is the set B1-B4's tools walk); recorded routes for B5 alone in the final run (rejected: the 5C worker cells and the unknown pallet have none, and recorded routes differ from generated ones).
Decision:
- Scenario obstacles take roll and pitch; the tilted cells and the showcase are named outside `v2_*`; B1-B4 do not run on the tilted cells (user, 2026-12-09; their tools and Nav2's 2D layers take upright boxes).
- The wrist joints' roles are corrected: roll from wrist_1, pitch from lift, elbow and wrist_2, wrist_3 does not tilt the panel. The tilted cells are built for the roll, which only the 6-joint mask has.
- Tilt seeds are built and on by default (F2 as it was missed 26 of 40 on the tilted cells). The way back to the rolled plan inside a passage is future work (user, 2026-12-10).
- The showcase is a world for the viewer with a scripted tour, not a campaign cell.
- Each baseline plans its own route with its own footprint and map layers: that is the method (the question spec 3 left open).
- B5 alone runs on generated routes (user, 2026-12-10); it keeps no worker policy.
- E3's follow-up on irregular passages is closed: the no-go holds, the margin stays 0.05 m.
- One final corpus, `corpus_final.json`: a cell is in one set; B1 and B2 on navigate cells, B3 and B4 on missions; an expected outcome is the scenario's property, not a method's known fault. F2 and B5 alone do not run the three mission cells (user, 2026-12-11, after both whole-branch reviews): the in-process runs do not read a mission's steps; B3's and B4's door and tunnel missions stand beside F2's and B5 alone's runs of the navigate cells with the same start and goal, and the mission through the building is B3's and B4's alone. The cut-in and the walk-in carry `movers_no_yield` and are F2's and B5 alone's only (user, 2026-12-11: the bridge of B1 and B2 has yielding movers only); B1 and B2 are expected to reach the free-standing right-swing gate's goal around it.
- Checkpoint 1 (user, 2026-12-10): an admitted tilt seed counts toward the passage clearance's target; the tilted cells stay as built (the beam is not lowered); F2 gets no panel-against-arm rows.
- The perception and 5C statistics refuse a directory with runs of one cell under two conditions (kind, routes, perception, the medium and the B5 configuration; whole-branch reviews); the margin sweep's table and the CP1 gather refuse two kinds; the campaign binary refuses `--worker-policy` with `--b5-only`.
- Closed and frozen (user, 2026-12-11): Task 11 closes on the generated half (the recorded-route runs were not made); the perception review's M2 (the self-filter's corner shape) and M10 (code without a reader) stay as they are; `parallel_seeds`' default and F2's rate are Phase 6's; tag `pipeline-frozen-2026-12-11`, merged into main (comparability log).
- The tilt-seed rule stays (user, 2026-12-11): the second review constructed an upright passage (a beam with a shelf beside the route) where a tilt seed would be admitted although upright poses pass; no V2 cell has it. A guard on the best room is future work; the final run reports the tilt seeds admitted per cell.
Reason: the thesis needs the planner shown at irregular openings (the wrist joints' use), F2 and B5 alone on one route source (RQ2), and one file the final run's matrix is derived from.
Benchmark scenario(s): `tilt_beam_nav`, `tilt_gap_nav` (20 seeds, perceived and given); `showcase_nav`'s tour (5 seeds); `v2_door_105_nav`, `v2_gate_right_swing_nav`, `v2_store_room_nav` (B5 alone, 20 seeds); `e3_beam_straight_1`, `e3_gap_straight_1` (the control).
Metrics before: F2 on the tilted cells 10 and 4 of 20; B5 alone on generated routes refused.
Metrics after: F2 20 and 19 of 20 with the tilt seeds, no contact; the tour 5 of 5; the margin sweep 318 of 320 with no contact; B5 alone on generated routes 20, 20 and 14 of 20, no contact.
Trade-offs / regressions: an admitted tilt seed also raises the passage clearance's target; leaving a tilted bay without a turn on the spot can hold under the beam (2 of 9 in the tour before the turn goals); the four-joint mask and B5 alone do not pass the tilted cells (0 of 20 each), which is the cells' purpose for the first and a result for the second.
Keep old variant as baseline? yes: `passage.tilt_seeds: []` and `medium_4joint.yaml` (the ablations of Phase 6); recorded routes stay available for reproduction.
Follow-up: the freeze tag and the regenerated reference logs on the user's word (checkpoint 3); the recorded half of B5 alone's comparison when the bags are back; Phase 6 derives its run matrix from `corpus_final.json`.
References: [results](experiments/campaign-revision/results.md), [design](superpowers/specs/2026-12-09-campaign-revision-design.md), [plan](superpowers/plans/2026-12-09-campaign-revision.md)

## 2026-12-09 - Spec 3: the ROS stack on the MuJoCo plant through a ROS 2 bridge

Phase: spec 3 (the user's rulings of 2026-12-09)
Component: `mobile_manipulator_plant_ros` (new: `plant_bridge`, `MujocoArmSystem`, `RosPlant`, `framework_node`),
`mobile_manipulator_plant` (`ArmReference::target`), `mobile_manipulator_campaign` (`SessionPlant`, `plant_factory`,
`campaign_args`, `perturbed_start`), `mobile_manipulator_control` (`arm_control.launch.py plant_hardware`),
`tools/run_nav_scenario.py --sim plant`, `tools/plant_stack.py`, `tools/plant/ros_crosscheck.sh`; records:
[ADR 0024](adr/0024-live-ros-stack-on-the-plant.md), [results](experiments/spec3/results.md)
Problem / hypothesis: the final tables need B1-B4 (the real Nav2, MoveIt and collision monitor) on the same plant as F2
and B5 (decision 2026-11-07); Unity's recorded B1-B4 runs cannot be reused (another simulator, site V1, other
compute).
Variants considered: the bridge only, with the runner and B1-B4 in the campaign revision (rejected: one spec in slices
with checkpoints); ensembles in spec 3 (rejected: functional checks only, one run per cell; the final baseline run on
better hardware gives the data); a separate ros2_control_node talking to the bridge (rejected: its own timer apart from
physics); an off-the-shelf MuJoCo-ROS package (rejected: bypasses the plant); today's wholebody_mpc_node and
medium_horizon_node for the B5 cross-check (rejected: they lack 5B's fixes, perception, the worker policy and the
back-off); sweep scans with a per-point time field for Nav2 (rejected: a sensing handicap F2/B5 do not have).
Decision: one bridge process owns the plant (realistic mode, the profile, instant scans) and embeds the arm's
controller manager in its physics loop on sim time; the runner's plant backend starts a fresh plant stack per run and
counts contacts instead of canceling the drive (the plant campaign's rule); the session's plant goes behind an
interface so the same framework code runs as a ROS node (`framework_node`) as a functional proof; the RViz
click-to-goal demo is dropped (the Unity viewer is the demo); B1-B4 keep their frozen settings.
Reason: checkpoints 1-3 (results.md): B1/B2 on four cells, B3/B4 on `v2_door_105_mission`, F2 + B5 through ROS beside
in-process runs; the stack kept up at 1x (and B1 at 2x and 3x) with no stall; no contact anywhere.
Benchmark scenario(s): `v2_open_yard_nav`, `v2_chicane_nav`, `v2_worker_crossing_nav`, `v2_door_130_nav` (B1, B2);
`v2_door_105_mission` (B3, B4); `v2_open_yard_nav`, `v2_door_105_nav`, `v2_worker_crossing_nav` (F2 + B5 through ROS).
Metrics before / after: see results.md (one run per cell, seed 1).
Trade-offs / regressions: B3/B4 stall at door B on the plant (Unity's B3 completed it): the first drive ends 5 cm off
the door's centre line within RPP's tolerance and the 0.05 m stop zone meets 0.02 m lidar noise; recorded, not fixed.
B1's DWB abort near the chicane's goal and B2's MPPI overshoot are the faults Unity's baselines showed.
Keep old variant as baseline? Unity's ROS path stays (`--sim unity`, the default), unchanged and unmaintained.
Follow-up: the final run's planning (from the whole-branch review): running stacks side by side (one ROS domain each,
stop patterns and /tmp files scoped to the stack, discovery kept local or one container per stack on an isolated
network); the runner's container access (it calls `docker exec`: another runtime, such as Apptainer on a cluster, needs
an option) and a resume for long batches; rosbag retention; 1x on several stacks against 2-3x on one (above 1x
Nav2's and MoveIt's wall-clock budgets shrink in sim time; MPPI's one 3x run differed from its 1x run, which one run
of a random sampler cannot attribute); whether contacts and clearances keep to the task's window (the truth records
when they happened) and how substep contacts count in the tables; how B3/B4's door-B stall is reported.
References: [spec 3 design](superpowers/specs/2026-12-09-mujoco-ros2-bridge-design.md), ADR 0024, results.md.

## 2026-12-09 - Phase 5C amendment: the back-off from a worker inside the clearance, and the swing before it

Phase: 5C, amendment (the user's rulings of 2026-12-09 on the whole-branch review's C3)
Component: `mobile_manipulator_medium` (`ClosedLoopStepper::step_backing_off`, `workers.hpp`: `backoff_*` keys,
`over_footprint`), `mobile_manipulator_campaign` (the session's back-off, `turn_room`, `ArmCommandPath`'s marked
hold), `mobile_manipulator_mpc` (`CycleOutput::stream_arm_plan`); records: ADR 0023 "Amendment",
[design note](superpowers/specs/2026-12-09-phase5c-back-off-amendment.md)
Problem / hypothesis: with perception, 6 of 20 runs of the yielding cut-in ended standing 0.10 m from a worker. The
worker stops inside the 0.4 m clearance before the lidar has them; the route search cannot start inside their block;
the robot did not back up.
Variants considered: stand and report (Phase 5C as merged); a turn on the spot (rejected: a corner swings past the
worker nearer than the robot stands); a straight back-off alone (built first: 2 of 6, the panel held askew is in the
way in the other 4); the back-off with a swing of the arm's first joint before it (chosen); a reversing route planner
(rejected).
Decision: after the 10 s wait a robot without the room to turn beside a worker's block backs straight off at
0.15 m/s until it has that room, at most 0.6 m (`workers.backoff_m`); the arm's first joint turns the panel away
first when it is in the way, at most 0.3 rad (`workers.backoff_swing_rad`); base and arm never move together. Checks
on every command: no walking worker's path, never nearer to a worker than the robot stood, no nearer to anything then
closer than 0.10 m, the stop check. One review before the runs; its two behavior findings (the walking worker's path;
rest and the swing's total judged on the plant's arm) and the smaller ones were fixed test-first.
Reason: the runs (`bo_perc`, `bo_given`, `bo_ctl_perc`, 180 runs against the closing runs): the perceived yielding
cut-in 14/20 -> 20/20 (one-sided Fisher p = 0.010), six back-offs of 0.51 to 0.56 m with swings of 0 to 0.095 rad, no
contact, the smallest true distance to the worker equal to the standing runs' in each; the other 174 runs equal to
the closing runs frame for frame.
Benchmark scenario(s): 20 seeds of the cut-in, the stress cut-in and the walk-in in both conditions; 3 seeds of the
crossings, the stopped worker, the hallway cells (both conditions) and the perceived controls.
Metrics before / after: see Reason; results.md "Amendment".
Trade-offs / regressions: the robot moves beside a person within 0.4 m of it (slowly, straight back, checked against
the worker as it knows them). A run with a back-off takes about 20 s longer than one without a standstill. The cap is
0.6 m against the 0.3 m first ruled (the search needs the room to turn): confirmed by the user 2026-12-09.
Keep old variant as baseline? yes: `workers.backoff_m: 0` (Phase 5C as merged), `workers.backoff_swing_rad: 0` (the
straight back-off alone).
Follow-up: merged on the user's word (2026-12-09); the swing does not check the arm's other links against the
base; the plant's framework only.
References: [Phase 5C results](experiments/phase5c/results.md) "Amendment"; ADR 0023.

## 2026-12-09 - Phase 5C: workers in the robot's way (people first, a clearance, a way round, "blocked")

Phase: 5C (design 2026-12-07, plan Tasks 1-8; Task 6 cut)
Component: `mobile_manipulator_medium` (`workers.hpp`: reservations; the stepper's holds in `closed_loop.cpp`),
`mobile_manipulator_campaign` (`WorkerPolicy`, `BlockedReport`, the session's worker layer and re-plans,
`GoalEventKind::Blocked`), `mobile_manipulator_perception` (standing workers from the tracker),
`mobile_manipulator_navigation` (five cells, the dwell), `tools/plant/phase5c_stats.py`; records:
[ADR 0023](adr/0023-workers-in-the-medium-and-route-layers.md), roadmap step 5
Problem / hypothesis: after the perception phase three behaviours around workers failed in both conditions: a worker
stopped in the lane (the robot waited to the deadline in 5 and 6 of 20 runs), a worker who cut in and gave way (both
waited: 20 of 20 deadlocks, given), a worker walking into the robot's path (a contact in every run). The planners
treated a worker as a moving box; the route planner did not know workers; B5 drives on at the end of a medium plan.
Variants considered: the behaviour in B5's rows (rejected: B5 is frozen and its horizon is 2 s) or in F2 and the route
layer (chosen); the robot first when it would be across first, or people first (chosen, the user); push past, back up,
or wait then another forward route then "blocked" (chosen); standing people with perception as obstacles or as workers
(chosen); a panel-distance preference (designed, cut by the user at checkpoint 2).
Decision: one switch, `workers.policy`, on by default since the closing runs. People first with reserved strips in
F2's planning world; 0.4 m clearance in F2 and the route planner only; stops for workers as holds in the stepper; a
standing worker in the way as a route-map block with the ladder short way / long way after 10 s / "blocked"; no
backing up. The whole-branch review (4 Critical, 7 Important as labelled; re-graded by effect) was fixed before the
closing runs; a third indoor cell was added because the worker of the "stays" cell also closes R4's door.
Reason: the closing runs (20 seeds, both conditions): the stopped worker 15/20 -> 20/20 given and 14/20 -> 20/20
perceived, passed at 0.70 m or more; the yielding cut-in 0/20 -> 20/20 given; the walk-in 20 -> 0 contact runs in both
conditions; no contact in the given condition in 180 runs; the stress cut-in's perceived contact runs 20 -> 6 of 20; a
worker who stays: "blocked" in 40 of 40 runs where no way exists, the long way in 40 of 40 where one does (19 of 20
arrive in each condition; without the policy 0 and 7 of 20).
Benchmark scenario(s): `final_given`, `final_perc` (sets workers, cutin, stress, walkin, indoor), `final_off_*` (the
long-way cell, policy off), `final_ctl_*` (controls); baselines `b_given`, `b_perc` and the perception phase's
`g_workers_stop3`, `g_stress3`, `p_workers7`, `p_stress4`.
Metrics before / after: see Reason; results.md "Task 8" and "Phase summary".
Trade-offs / regressions: a crossing takes 2.9 to 4.4 s longer. With perception the yielding cut-in falls from 20 to
14 of 20 (Fisher p = 0.010): the worker stops inside the robot's clearance before the lidar has them, the robot does
not back up and reports "blocked" (before it crept past at 0.03 m). A worker-sized part of an unknown obstacle is
treated as a person (4 of 18 perceived control runs differ, all reach). The re-plan when a worker leaves during a long
way is acted on with ground truth only (a perceived standing worker's track wanders while half hidden) and no run
exercises it. One long-way run in 20 stalls in R4's door mouth in each condition (the door turn, 5B's limit).
Keep old variant as baseline? yes: `--no-worker-policy` (frame-equal to the perception phase in 24 of 24 control
runs); the given condition's reference logs EQUAL with the policy on.
Follow-up: the user's ruling on whether the robot should turn away from a worker inside its clearance; the ROS 2
medium node and Unity do not have the policy; the panel-distance preference and conditional triggers are future work;
contribution 3 of the thesis introduction is reworded to what is built (the author). The merge on the user's word.
References: [Phase 5C results](experiments/phase5c/results.md) "Task 8", "Phase summary"; ADR 0023.

## 2026-12-07 - Perception Task 10 (checkpoint 4): map error, the panel's shadow, timing; the phase's summary

Phase: perception (plan Task 10)
Component: `mobile_manipulator_campaign` (`in_panel_shadow`, `PerceptionAudit::on_occlusion`, the session's scan
hook), `tools/plant/perception_stats.py`; records: [ADR 0022](adr/0022-perceived-space-as-merged-voxel-boxes.md),
roadmap step 6
Problem / hypothesis: how far perception protects against a map that is wrong (the 0.06 m subtraction tolerance keeps
known gaps at their exact room but hides smaller errors); whether the carried panel hides workers and unknown obstacles
often enough to matter; whether perception holds its time budget; and the phase's answer to RQ3 on one code version.
Variants considered: the map error measured with and without the stop check and against the given condition (planners
on the map position, no perception); the shadow counted as any corner or every corner and the centre (Amendment 1:
both); the final perceived sets at 20 seeds against the 20-seed given baselines; the map error at 10 seeds (the user,
2026-12-06).
Decision: report, no gate (map error is a measurement, plan anti-goal 2); occlusion-aware planning stays deferred
(2026-11-03); ADR 0022 records the phase's design.
Reason: the map-error curve (8 gap cells, 10 seeds): up to 3 cm the three conditions match (0 contacts); at 5 cm the
moved brace is perceived partly and late (45 of 80 runs) and both conditions touch (given 10, perceived 8 of 80, at
most 2 mm); from 8 cm the perceived condition sees it in every run and touches in 1 of 160 where the given one touches
in 54 and 77 of 80 (up to 5.6 cm deep), arriving less often where the gap is too narrow (the planners stall in front of
it, with or without the check). The shadow: workers and unknown obstacles had a corner in it in 0.7-6.5% of the scans in range, never whole;
the moved gap brace beside the edge-on panel in 20% and whole in 6 of 400 runs, none touching. Perception p99 at most
13.7 ms in 1,360 runs. The final sets (perceived against given, both with the check): statics 99/100 against 100/100,
beams 160/160, gaps 155/160, door 54/60, workers 54/60 against 55/60, 0 contact runs and 0 phantom boxes in every gated
set; the stress cut-in 20/20 with contact in every perceived run (reported, checkpoint 3).
Benchmark scenario(s): `g_maperr`, `p_maperr`, `p_maperr_nocheck` (maperror set, 10 seeds); `p_final` (statics, beams,
gaps, door, workers, stress, 20 seeds) against `g_stop2`, `g_workers_stop2`, `g_stress2`.
Metrics before / after: see Reason; results.md "Task 10" and "Phase summary".
Trade-offs / regressions: the map tolerance's band (a known box off by less than 0.06 m is corrected only partly and
late); the blind window (about 1 s for a new worker, 2 s for a new static shape). The task's review (0 Critical, 4
Important: the records' 5 cm and 8 cm claims, the stop check's touches, the tables' reproducibility) is fixed in the
records and `perception_stats.py`.
Keep old variant as baseline? n/a (measurements; the given condition's reference logs EQUAL).
Follow-up: 5C (the stopped worker's timeouts, the yielding worker's deadlock in the cut-in, a worker walking into the
robot); future work: the blind window, occlusion-aware planning, an ESDF from the same layer, the stop check's worst
calls against the 20 ms period. Thesis claim I-18 is built and validated on the plant; its status stays PLANNED for the
author to move. The whole-branch review (2 Critical, 8 Important, 10 Minor) is fixed (2655631c..9ff1b968; results.md
"The whole-branch review"): the reruns change no outcome and the controls repeat frame for frame. The merge on the
user's word.
References: [perception results](experiments/perception/results.md) "Task 10", "Phase summary"; ADR 0022.

## 2026-12-06 - Perception Task 9 (checkpoint 3): workers through the lidar

Phase: perception (plan Task 9)
Component: `mobile_manipulator_perception` (`Tracker`: the track's end, the near field, the walk-off release;
`VoxelLayer::release`), `mobile_manipulator_campaign` (`PerceptionAudit`, `SessionConfig::movers_yield`),
`mobile_manipulator_plant` (`Plant::set_movers_yield`), `tools/plant/perception_stats.py`, the scenario
`v2_worker_cuts_in_nav`
Problem / hypothesis: the perceived condition's movers are the tracker's tracks alone (since Task 4); whether they keep
workers off the robot had not been measured. The first perceived runs touched the worker who stops in the lane in 9 of
20 runs: close to the sensor the lidar's view shows about 0.6 m of a worker (a detection needed 0.8 m), the track ended
on its 1.5 s timer, and the leg box came 2 s later, below the panel.
Variants considered: per ruling 1 a track ending on a timer (before) or when its space is seen free; a fixed least
height or one following the view. Per ruling 2 ghost boxes gated or reported with their lifetime. Per ruling 3 the
crossing cell with movers that do not yield, or a cut-in cell. Per ruling 4 (the leftover spot) keeping and reporting
it, clearing it when the worker's track is born, or a forget timer for spots a worker made.
Decision: (the user, 2026-12-06) a track ends when its space is seen free (after the task's review: no return inside
its box and 5 rays through its core, ending beyond it), or after 10 s without a detection; near the sensor a worker's
cluster needs 0.8 of what the view shows at its range; the gate is ghost holds = 0, ghost boxes reported with their
lifetime; the track born of a worker that stood still releases the spot's voxels (after the review: only a spot seen
stepped off, once no track hides it, the worker's height, voxels since it arrived; `VoxelLayer::release`); the stress
cell `v2_worker_cuts_in_nav`, after the review an avoidable cut-in tight enough that a yielding worker is held, gated
with ground-truth workers only, its perceived contacts reported as perception's measured latency limit.
Reason: after the rulings the stopped worker had 0 contact runs (9), no untracked time near the robot (18 s) and track
error p95 0.138 m (0.431); reached 14/20 against the given 15/20 (p = 0.5), the timeouts the given condition's own
(5C). A waiting worker's spot had stayed a box from its setting off to the run's end (up to 115 s), because the layer
forgets only what it sees through; with the release a ghost box lasts at most 1.0 s (setting off to the track's birth)
and no outcome changed. The crossing with movers that do not yield ran as with yielding ones, and so did the first
cut-in (both stayed outside the stand-off). In the tightened cut-in the given condition passes the worker at 0.06 m
(20/20, 0 contacts); through the lidar every run touches it (at most 2 mm): the first contact comes 0.5 s after the
worker sets off, its track about 1.0 s after, and until then a worker is no obstacle to the planners or the stop check.
Benchmark scenario(s): the workers set and the stress cell, given (`g_workers_stop2`, `g_stress`, `g_stress2`) and
perceived (`p_workers2` -> `p_workers3` -> `p_workers4` -> `p_workers6`, `p_stress` -> `p_stress2`, `p_stress3`), 20
seeds, with the stop check; the cut-in probes (`probe_stress`); the perceived cells without workers as controls
(`p_tracker6` against `p_tracker5`).
Metrics before / after: see Reason. Detection 1.00-1.42 s (median per cell), track error mean 0.026-0.062 m, velocity
error p95 0.06-0.18 m/s, ghost tracks 0, ghost holds 0, phantoms 0; 0 contact runs in the 60 perceived worker runs and
the 20 given stress runs, 20 of 20 perceived stress runs touching the worker (reported); the controls 0 tracks, every
log's frames equal; perception p99 at most 12.5 ms a scan.
Trade-offs / regressions: a track without detections keeps its box (at rest) for up to 10 s; a spot is released only
after the worker's track is born and no track hides it (1.2-2.6 s after it sets off). The blind window: a new worker is
no obstacle until its track is born (about 1 s), a new static shape until the layer confirms it (2 s); a late cut-in at
1 m/s from about 1 m touches the robot through the lidar (a thesis limitation, future work: candidates to the stop
check, faster mover detection).
Keep old variant as baseline? no: the given condition runs no perception; the perceived runs before the rulings stay
in `p_workers2` and `p_stress` (raw logs deleted 2026-12-07; the numbers are in results.md).
Follow-up: to 5C, in both conditions: the stopped worker's timeouts (wait or go around a worker standing in the lane),
the deadlock with a yielding worker in the cut-in, and a worker walking into the robot (B5 moves with it and can be
pinned). The task's review (1 Critical: a worker still there could be seen free; 2 Important: the stress cell, the
release forgetting a real obstacle) is fixed (e455111e, 908a62ca, ada9321d). Task 10 (checkpoint 4): map error,
occlusion count, timing, the records and ADR 0022.
References: [perception results](experiments/perception/results.md) "Task 9".

## 2026-12-06 - Perception Task 8: workers in time, the check against workers, the tracker

Phase: perception (plan Task 8)
Component: `mobile_manipulator_medium` (`MediumProblem::schedule_speed`, the passage logic), `mobile_manipulator_mpc`
(`CollisionModel::rows_at`/`static_rows`, `World::movers_at`, `StopCheck`), `mobile_manipulator_perception`
(`Tracker`, `VoxelLayer::credit`, `Perception`), `mobile_manipulator_campaign` (the summary's track count)
Problem / hypothesis: the mover times in F2 and B5's world had never been tested (no movers in the given sets), and
perceived workers had no tracker: a worker's returns went into the static voxel layer.
Variants considered: per D1-D3 (the user's rulings of 2026-12-06) arrival-time movers, the passage logic static-only,
a 2 s prediction cap (against: static-only speed schedule, movers at arrival time in the passage, a velocity fade, a
growing box); per D4 a command no worse than holding against a mover (by smallest distance, then by entry times);
for the tracker's birth 3 or 5 detections, with and without the fit's RMS and the silhouette edges.
Decision: D1-D3 and D4 as ruled (D4 by entry times); the tracker as plan Task 8 and Amendment 1 describe, with birth
at 5 detections, fit RMS at most 0.03 m and both silhouette edges moving at least half the speed, and the credit for
candidates that turn out static or are lost up close.
Reason: the given worker cells after D1-D3: 0 contacts, the worker stopping in the lane 12/20 -> 15/20, the others
unchanged; D4 changed none of them (B5 keeps workers outside the check's margin). Comparing smallest distances let a
command driving at an oncoming worker pass (overlapping sweeps). In the perceived runs the first tracker made phantom
tracks of static shapes the passing robot revealed; five detections, the fit and the edges removed them (0 tracks in
146 runs of cells without workers, outcomes unchanged).
Benchmark scenario(s): the given worker cells (`g_workers_d`, `g_workers_stop` against `base_given/workers`); the
perceived static, beam, gap and door cells with the check (`p_tracker3`, `p_tracker4` against `p_stop2`).
Metrics before / after: see Reason; results.md "Task 8".
Trade-offs / regressions: a track is born at its fifth detection (0.4 s after the first); a static worker-sized shape is
held out of the layer as a candidate for up to 2 s, credited when it turns static (its first box at the same scan).
Keep old variant as baseline? no: the given runs without movers are byte-identical (reference logs).
Follow-up: Task 9 (checkpoint 3): the ground-truth movers out of the perceived condition, track errors, detection
delay, ghost counts (tracks matching no worker), the near field, the non-yielding worker. The task's review (1
Critical: D4 let any command pass against a worker already inside the margin) is fixed (93336c70, fa926381); the
affected cells rerun with the same outcomes (results.md "The review and its fixes").
References: [perception results](experiments/perception/results.md) "Task 8".

## 2026-12-06 - Perception checkpoint 2 closed: the hold's room after the transport delay, B5's adapted turn map

Phase: perception (plan Task 7, checkpoint 2)
Component: `mobile_manipulator_mpc` (`StopCheck`: `StopCheckConfig::hold_delay_s`, `set_tracking`),
`mobile_manipulator_campaign` (`Session::stop_check_guard`)
Problem / hypothesis: the Task 7 review's I3 and I4. Why the check found no stopping room near the frames (the arm's
slowest stop, the room's extra control period or the retreat rule), and whether it must follow B5's online-adapted turn
map; measured before ruling.
Variants considered: per I3, the room swept with the transport delay alone; the arm's 2, 4 or 8 times faster stops;
the retreat rule off for the room. Per I4, the reset map (shown covered) or the adapted map. The self-filter's
tolerance 0.10, 0.08, 0.05 or 0.03 m.
Decision (the user, 2026-12-06): the room is swept with the transport delay alone; the check keeps the arm's first,
qualified stop, so an incident means no room for it; the retreat rule is unchanged; the check follows B5's map of each
cycle; the self-filter keeps 0.10 m as a recorded limit; the check stays on in the perceived condition (Tasks 9-10).
Reason: the replay of the 9 given episodes (169 refused cycles, 121 without room): the transport delay gives room on
36 cycles and clears the incidents of 5 episodes; the arm's stop explains the rest and 167 of the refusals; the retreat
rule none. The robot's hold near the frames used its faster, unqualified stops (162 of 169 cycles), and a faster stop
is not always clearer, so the check keeps the qualified one. The adapted map changed 1 verdict of 155,055 (none on the
unsafe side) and costs nothing to follow. A smaller self-filter tolerance records few more of the struck late boxes
(0.08 m: 2 of 5; only 0.03 m, where the robot's own returns leak, all 5); the plant's contact count records them all.
Benchmark scenario(s): the six given runs with the episodes and seeds 1 and 3 of every cell (probe build); the rerun
`g_stop2`, `p_stop2` (statics, beams, gaps, door) against `base_given`, `g_stop` and `p_stop`.
Metrics before / after: given episodes / with an incident 9 / 9 -> 8 / 4, perceived 16 / 15 -> 15 / 9; 0 contact runs
in 960; reached unchanged in every cell; 475 of 480 given logs byte-identical without the check. The qualification
against the shorter hold path: at most 3.1 mm of the 5 mm tolerance. The check's cost over the 480 perceived runs (now
with the cull): a run's p99 median 2.6 ms (11.3), worst 20.2 ms (61.8); 2 runs over the 20 ms period (118).
Trade-offs / regressions: the holds near the frames stay (they cost nothing measured); a box first seen within 0.10 m
of the robot is struck without an incident record (the contact count has it).
Keep old variant as baseline? no: without `--stop-check` nothing changed (the given condition runs no check).
Follow-up: Task 8 only on the user's word. Ensemble reruns from here target the cells a change can affect (user
2026-12-06); the final baseline run reruns everything.
References: [perception results](experiments/perception/results.md) "Checkpoint 2".

## 2026-12-05 - Perception checkpoint 2: the stop check on every command

Phase: perception (plan Task 7)
Component: `mobile_manipulator_campaign` (`Session::stop_check_guard`, `plant_campaign --stop-check`),
`mobile_manipulator_mpc` (`StopCheck`, `CollisionModel::nearest_each`), `tools/plant/perception_stats.py`
Problem / hypothesis: the single whole-body stop check (design option B) must hold every unsafe command without
blocking normal driving, in the given and the perceived condition, within B5's 20 ms period.
Variants considered: the check off (B5's rows alone); on, re-planning after a refusal of 1 s held by a static box in
the route band (Amendment 1); the check's arm stop as the hold's slowest or following its faster stops (measured, not
built).
Decision: the check runs on every command with `--stop-check`; its cost cut by a result-preserving cull. Whether it stays
on in the perceived condition is the user's at the checkpoint (recommended on).
Reason: 960 runs with the check, 0 contact runs; given reached equal with and without it in every cell; perceived as at
checkpoint 1. It holds the robot near frames while the arm moves (9 given episodes, an arm joint at 0.3-0.6 rad/s), at
no measured cost; which of its models finds no room there (the arm's slowest stop, the room's delay, the retreat rule)
is measured at the checkpoint. Among the perceived boxes it took up to 193 ms a call (p99 up to 62 ms); the
cull measures an obstacle only where its distance can change the result, with the same results (400 random cases;
five reruns with equal log fingerprints) and 4-6 times faster (reruns: p99 at most 9.2 ms).
Benchmark scenario(s): `ensembles.sh` statics, beams, gaps, door: `g_stop`, `p_stop` against `base_given`.
Metrics before / after: see Reason; results.md "Task 7".
Trade-offs / regressions: false holds near frames while the arm moves (1-105 refused cycles; the long ones in runs that
fail the same way without the check); the overhead box in the panel's lidar shadow is struck (the accepted
payload-occlusion limit; Task 10 counts it).
Keep old variant as baseline? yes: without `--stop-check` the runs are unchanged (reference logs).
Follow-up: the checkpoint's rulings (made 2026-12-06: the entry above; the room model, the adapted turn map, the self-filter's 0.10 m shell, which hides
the part of a box the robot is already within 0.10 m of when it is confirmed); Tasks 8-9 (workers) only on the user's
word. The Task 7 review's recording fixes (intrusions on allowed cycles, the goal manager's holds checked) count more
incidents than these ensembles recorded.
References: [perception results](experiments/perception/results.md) "Task 7".

## 2026-12-05 - Phase 6 is a statistics phase on the finished pipeline

Phase: planning (raised during perception Task 7)
Component: roadmap step 8 (Phase 6), step 7 (campaign revision), 5C
Problem / hypothesis: since 2026-10 the Phase 6 section had grown into a backlog of implementation items (solvers,
threads, feedforwards, the tilted openings) while its purpose is the computational evaluation chapter.
Variants considered: Phase 6 as written (optimizations and new implementations, then the final baseline run); a
statistics phase on a pipeline finished before it.
Decision: (user, 2026-12-05) Phase 6 adds no implementation and changes no part of the pipeline, which is fully
functional by then. Stays: the ablations over switches that exist (F2 2.5 against 5 Hz, `parallel_seeds`, F1/F3 against
F2, six against four arm joints, mid-stage and contact-point rows, B5's solver settings and grid, timing and CPU, the
stop check on and off). Moves before the freeze: the tilted openings, richer V2 and wrist seeds into the campaign
revision; the approach/hold policy into 5C. Future work: acados SQP-RTI, the Bézier local MPC, the asynchronous medium
planner, perception threads, real-time scheduling, friction feedforward. The viewer's two deferred overlays are raised at
5C.
Reason: the thesis needs the ablations over what the pipeline has; an implementation after the pipeline is finished
would redo the baselines it is measured against.
Trade-offs / regressions: acados SQP-RTI, the Bézier local MPC and the asynchronous medium planner are not measured in
the thesis (recorded as future work).
Keep old variant as baseline? n/a
Follow-up: the campaign revision and 5C take the moved items; the remaining execution items (motion feedforward, a
simulation-time watchdog, a delay-aware MPC) are checked against E1 and E2 when Phase 6 is planned.
References: Phase 6 "Scope (user decision 2026-12-05)".

## 2026-12-04 - F2's seeds side by side (review plan item 2): the same plans, the slowest cycles about twice as fast

Phase: review plan item 2 (branch `review-fixes`)
Component: `mobile_manipulator_medium` (`SeedLanes`, `SeedPool`, `MediumPlanner::plan` rounds, medium.yaml
`parallel_seeds`), `mobile_manipulator_campaign` (Plans `lanes`, summary `medium_round_wall_s`, `--iteration-budget 0`)
Problem / hypothesis: F2 gains on the gaps with more SCP iterations per cycle (budget 120: gap 160 of 160 against 155, B5's
infeasible fallbacks 1,526 to 0, the smallest clearance doubled, door and beam unchanged), but serially those iterations
take its p99 to 284 ms, past the 0.28 s cap: they sit in the 3-5 % of cycles that solve all six seeds.
Variants considered: (A) the seeds a cycle already solves, side by side (chosen by the user); (B) every seed every cycle
side by side (not built); five seeds in today's 30 iterations (lost the door, 44 of 60).
Decision: (user, 2026-12-04) design A approved; built behind `parallel_seeds` (default 1, today's F2). The default is the
user's to change.
Reason: with 4 workers F2 makes exactly today's plans without a budget (tests; 12 recorded budget-120 runs bit for bit),
so the budget-120 outcomes hold (gap 160/160, door 57/60 as today, beam 20/20), and its cycle p99 falls from 188 to 82 ms
one run at a time and from 244 to 131 ms four at once, with no cycle cut by the cap. One run at a time 1 worker also
stays under the 210 ms gate (188 ms): the four-at-once set is what separates them (final review).
Benchmark scenario(s): E3's eight gap cells, `corpus_door.json`, `v2_low_beam_123_nav`; the real-clock timing set.
Metrics before / after: see Reason; ThreadSanitizer clean.
Trade-offs / regressions: four cores busy briefly in the six-seed cycles; live under ROS beside B5 and Unity not measured.
Keep old variant as baseline? Yes: `parallel_seeds` 1 is today's F2 (reference logs EQUAL).
Follow-up: the user's decision on the default (and on a live check); the consistency items (F2's yaw-acceleration row,
DAQP's `primal_init`) as their own slice.
References: [review-fixes/results.md](experiments/review-fixes/results.md) ("Review plan item 2"),
[design](superpowers/specs/2026-12-04-parallel-seed-bank-design.md), [plan](superpowers/plans/2026-12-04-parallel-seed-bank.md).

## 2026-12-04 - Why B5 leaves F2's plan in the door's mouth: a knife-edge at the post; closed without a fix

Phase: review plan, after item 1 (branch `review-fixes`)
Component: `mobile_manipulator_mpc` (`--row-trace-all`: the row trace at every stage), `mobile_manipulator_medium`,
`mobile_manipulator_campaign` (fork keys `medium_plan_extra`, `b5_medium_feasibility`, `b5_heading_weight`; diagnostics only)
Problem / hypothesis: the door's remaining failures (6 of 238 crossings in the four sets, 1 in the contour probe) are a base
that turns away from F2's plan in R4's mouth and wedges; why B5 turns was not in the logs.
Variants considered: from the logs first, then (the user's word each) 14 runs with B5's row trace, 10 with it at every stage,
14 forks 3 s before the drift ((a) F2 planning every row 3 cm beyond B5's margins with B5 judging at its own; (b) B5's heading
weight 10), 7 control forks (heading 2.02); offered next: (a) as a default on a 60-run set.
Decision: (user, 2026-12-04, "Option 2") the investigation closes with the cause recorded; (a) is not tested as a default.
Reason: the departure starts at the far end of B5's 2 s plan, where a row against the door frame's post binds (the panel's in 4
of 7, a front wheel's in 3) because F2 plans those parts exactly on B5's margins; B5 cannot slide, so its step turns and slows,
and the turn grows. The forks rescue 7 of 7 with either setting and 6 of 7 with the control: the failures are knife-edge,
not attributable to a setting. (a) is Phase 5B slice 2's s2a widened (F2 at B5's margin + 0.02 m for the arm: gap 129 to
102/160, door unchanged, ruled off on 2026-11-27); the door's whole stake is about 3 failures in 60 at `speed_fraction` 0.8
(none at the door at 0.6), too few for a 60-run set to show.
Benchmark scenario(s): `corpus_door.json` (R4 through the 1.05 m door).
Metrics before / after: no default changed; reference logs EQUAL after each change.
Trade-offs / regressions: none; the trace and the fork keys are off unless asked for.
Keep old variant as baseline? n/a.
Follow-up: the parallel seed bank (review plan item 2), its control runs agreed before any design. If the door rate matters
later, the measured lever is the speed (0.6: 59 of 60, 8 s slower to R4).
References: [review-fixes/results.md](experiments/review-fixes/results.md) ("Where B5 leaves F2's plan in the mouth", "Forks at
the mouth"), [ADR 0021](adr/0021-medium-b5-hand-over.md).

## 2026-12-03 - External pipeline review: the tested findings and the adopted plan

Phase: beside perception (halted 2026-12-02 at Task 6); branches `review-checks` (the tests, local) and `review-fixes`
(the fixes, off `perception` at `c1090a8`)
Component: `mobile_manipulator_routing` (the approach to a door), `mobile_manipulator_medium` (the pose seeds per
cycle), `mobile_manipulator_mpc` (`CollisionModel::rows`)
Problem / hypothesis: an external review of the router, F2 and B5 (2026-12-02) read the code and proposed, among
others, F2 rewritten on HPIPM ("5 to 10 times faster per iteration"), per-sample slacks and one-sided hinge variables
in F2's QP, margin-relative pair ranking, a reference-time clamp in B5 and the dropped-pair loop skipped. Its claims
were code facts without measurements. Each was tested behind an environment switch (defaults bit-identical) on the
given sets, realistic plant, seeds 1-20: R4 door 60 runs, gaps 160, beam 20.
Variants considered and measured (control: door 54 of 60, gaps 155 of 160, beam 20 of 20, no contact run):
- per-sample slack with a one-sided hinge in F2's QP: door 53, the tight gaps 34 of 40 against 35, SCP steps rejected
  44-50 % as before, 13.4 against 4.1 ms per iteration;
- margin-relative pair ranking: door 52; reference-time clamp: gaps 154 (the lead stays within 0.13 m of a 0.30 m cap);
- F2's problem on HPIPM: the serial cost per iteration is equal (F2 1.67-1.72 ms; B5 at 32 stages of 0.25 s
  1.73-1.76 ms; the collision pass dominates both). B5 alone with an 8 s horizon: gaps 109 of 160, door 8 of 35;
- every pose seed in every cycle (`seeds_per_cycle: 5`, a fixed budget of 120 iterations): gaps 160 of 160, beam 20 of
  20, door 53; B5 cycles holding on a valid F2 plan 18,763 -> 79; smallest clearance on the gaps 20 -> 41 mm;
- a start aligned with the door's axis in place of the lattice route's approach: door 59 of 60, the east approach 20
  of 20 against 14 of 20.
Decision: (user, 2026-12-03) the failures are two populations with two causes, and the plan follows them:
1. the router brings the base to a door aligned with its axis (design first);
2. F2 solves every pose seed in every cycle, in parallel, merged in seed order (design first);
3. `CollisionModel::rows` counts the pairs beyond the budget only on request (done on `review-fixes`);
4. the mover times in F2 and the mover extrapolation, with the perception plan's worker cells (Tasks 8-9);
5. a limited reverse as a recovery, only if door stops remain after 1.
Not adopted: F2 on HPIPM, the per-sample slack and one-sided hinge, the reference-time clamp. The pair budget and the
clamp are measured again in perceived mode inside perception Tasks 7-10.
Reviewed, not tested and not planned (no measured failure points at them; listed so that they are not lost): the
turning centre's offset in F2's base model (4 mm median, 15 mm p99 sideways in turns), panel-against-arm rows in F2
(the deepest pair in 0 % of door holds, 3 % of gap holds), torque rows in B5 (ratio above 1 in 2 of 240 runs), the
arm's lag against B5's collision rows (at most 10 mm of a 50 mm margin), panel corner rows, a damped second RTI
iteration, swept masks inside the lattice expansion, 3D blockage feedback to the router, a per-block trust region in
F2 (the reviewer's reserve if the seed bank misses its clock gate), a smaller base margin.
Not covered by this entry: the same reviewer's two companion reviews of 2026-12-02 (perception and the stop check;
the MuJoCo plant). Two of the plant review's code facts hold on this branch and bear on every "no contact run"
count: the campaign counts contacts at the 50 Hz samples only (`Plant::substep_contacts` is read by one test), and
the plant's model pairs the panel with the base only (no arm-against-arm or arm-against-base contact).
Reason: the door failures are the route's: over 330 lattice routes the heading error to the door's axis is 0.49, 0.28
and 0.13 rad (median) at 0.6, 0.45 and 0.3 m before the plane, where B5's base margin needs about 0.09 rad at 0.5 m; of
254 failed stops 230 stand more than 0.3 rad off the axis and within 0.09 m of it sideways. The gap failures are F2's
search breadth: one pose seed per cycle tries a homotopy once every 2 s. No formulation change moved either set.
Benchmark scenario(s): `corpus_door.json` (lattice routes, R4 from C1, west, east), the E3 gap cells (`straight_1..4`,
`turn_1..4`), the beam cell; seeds 1-20, realistic plant, given obstacles.
Metrics before / after: see the variants; item 3: reference logs EQUAL, F2's solve time 6.6 % lower (12 % on the R4 run).
Trade-offs / regressions: item 2 costs 63-67 SCP iterations per cycle against 20 and was measured at a fixed budget,
not under the real clock: its gate is the cycle's p99 within 75 % of the period. Item 1 must not rely on the
smoother (it passed validation on 330 of 330 routes and still cut the corner inside Smac's footprint).
Keep old variant as baseline? Yes: `seeds_per_cycle: 1` stays a setting; the router's approach is to get a switch.
Follow-up: gates: door at least 58 of 60 with the east approach at least 19 of 20, and F2's 0.25 m clearance hinge not
pushing the base off the axis; gaps at least 158 of 160 with `straight_4` at least 19 of 20. The F2 yaw-acceleration
row and DAQP's `primal_init` path are changed with item 2 (one gate, one re-freeze of the reference logs).
References: branch `review-checks` (the counters, variants and scripts, `docs/experiments/review-checks/`).

## 2026-12-03 - Passage approach, slice 1: the rules as built

Phase: review plan item 1 (branch `review-fixes`)
Component: `mobile_manipulator_routing` (`ApproachPlan`, `Search`), `mobile_manipulator_campaign` (`--route-approach`)
Problem / hypothesis: the lattice route reaches R4's door crooked (0.48 rad at 0.6 m) and B5 stops; a route planned through
a pose on the door's axis arrives straight. The approved design left the failure rules to measurements.
Variants considered: (a) an exit pose that is dropped when it fails; (b) an exit pose tried nearer first (0.25 m, 0 m); (c)
no turn in place anywhere but at the route's ends; (d) none within 1 m of route of a pose; (e) the detour limit 1.0 m or
none; (f) a leg's set-up free, or charged to the tick's budget.
Decision: (b) with 0.25 m only, (d) with no more turns inside the route than the first pass, 1.0 m, charged (the user's
second agent reviewed each task; the user approved the design on 2026-12-03 and was told of these changes).
Reason: out of R4 (a) and (c) applied the approach on 0 of 15 requests: 0.5 m past the door the 2.0 m hallway leaves no arc,
and today's routes turn 5 m away as well. From the far side itself the base's rear would turn inside the passage. Without a
detour limit 20 of 25 requests out of R4 would be applied, 15 of them 1.2-3.6 m longer: the base cannot reverse and loops to
line up. A leg's set-up costs wall time that no iteration counts.
Benchmark scenario(s): 159 recorded door requests, 636 into R4 off the axis, 25 out of it (routes only).
Metrics before / after: door requests: heading error at 0.6 m 0.478 -> 0.000 rad, 159 of 159 applied; off the axis 634 of
634 found; out of R4 5 of 25; 4 ticks of planning hold against 1 (median).
Trade-offs / regressions: 0.46 m longer (median), 60 ms more hold. Off: routes and logs byte-identical.
Keep old variant as baseline? Yes: off by default.
Closed loop (door set, 60 runs, 2026-12-03): R4 reached in 58 against 57 (east 20 against 17, west 18 against 20; no
difference on the count), no contact; the gate, 58 of 60 by script success, failed at 55 and could not have passed (goal 1's
hallway timeouts, the same three runs in both sets, count in it). The base arrives at the approach pose aligned but 0.10-0.12
m outside of its turn: F2 plans it so.
Then (the user's word each): a probe of F2 (18 runs: the clearance hinge is not the cause; a lower speed or a higher contour
weight is followed) and the door set at `speed_fraction` 0.6: R4 in 58 of 60 (20/19/19), no contact, sideways at the mouth 0.011
against 0.094 m; its control (approach off at 0.6) is not run.
The control (user's word, approach off at `speed_fraction` 0.6): R4 in 59 of 60, no failure at the door. The approach adds nothing to
the count; every door failure of the four sets (6 of 238 crossings) is a base that leaves F2's plan in the mouth by 0.21 rad or
more, every success by 0.145 or less.
Rulings (user, 2026-12-03): the door is judged on the R4 goal, 58 of 60 with no cell under 19.
Decision (user, 2026-12-04): the passage approach stops at slice 1, off by default and kept; no slice 2. Next: why B5 leaves F2's
plan in the door's mouth (from the logs first), then the parallel seed bank (plan item 2), its control runs agreed before any
design.
References: [review-fixes/results.md](experiments/review-fixes/results.md).

## 2026-12-01 - F1 (dense) and F3 (MINCO) do not replace F2

Phase: 5B, step 4 (the representations; user 2026-11-25: their own spec after the hand-over fixes)
Component: `mobile_manipulator_medium` (the trajectory basis, configuration only)
Problem / hypothesis: the trajectory representation might limit F2; F1 (dense) and F3 (MINCO) were contenders to
replace it (user, 2026-12-01).
Variants considered: F1 as F2's basis at 50 cubic segments (one per sample); F3 at fixed segment durations as F2's basis
at quintic C4 on its six segments (exactly the set of minimum-jerk MINCO trajectories with those durations; a waypoint
parameterization gives F2's solver nearly the same steps); MINCO's time allocation (Stage B) only on the failure
evidence (user, 2026-12-01).
Decision: (user, 2026-12-01) F2 stays the medium layer; no time allocation built.
Reason: F3 reached the R4 goal in 54/60 door runs and 152/160 gap runs against F2's 57 and 155 (one-sided p 0.245 and
0.286), beam 20/20 both, no contacts: not worse, better nowhere. F1 plans 25-50 times slower than F2 (median 2-2.8 s
against the 0.14 s cap). Only 4 of 22 failures (F2 and F3, door and gap) are the arm short of time, below the gate's
third.
Benchmark scenario(s): the 5B sets (door 60, gap 160, beam 20).
Metrics before / after: R4 57 -> 54/60, gap 155 -> 152/160, half-turn 0.64 -> 0.69 m (F2 -> F3); plan time p99 about
equal; F1 out on compute.
Trade-offs / regressions: none (configuration files only).
Keep old variant as baseline? F2 is the medium layer.
Follow-up: the thesis's RQ4 (the representation does not limit F2 on these sets); planners that need no initial guess
recorded as future work (Phase 6, "Future work"; user 2026-12-01). Branch `f1-f3`: `docs/experiments/f1-f3/results.md`.
References: [F1/F3 design](superpowers/specs/2026-12-01-f1-f3-design.md) (on branch `f1-f3`).

## 2026-12-01 - The whole-route posture profile is stopped; Phase 5B stays as shipped

Phase: after 5B (the posture profile, 2026-11-29 to 2026-12-01, branch `posture-profile`, local, not merged)
Component: `mobile_manipulator_medium` (the posture profile, the base line, F2 following them), `mobile_manipulator_campaign`
(the PROFILE frame, fork weight keys), `tools/plant` (`medium_diag routes`, `medium_bench baseline`)
Problem / hypothesis: 5B's turn at R4's door came late (half-turn 0.64 m before the plane, bar 0.7 m) because no layer
plans the arm beyond F2's 8 s. A whole-route arm posture profile, then (Amendment 1, user 2026-12-01, a two-day box
with stop gates) a base line planned beside the lattice route with B5's margins, would turn early and pass upright.
Variants considered: the profile alone (seedless 0-1/15 on door seeds 1-5; with the pose seeds 11/15); F2's clearance
per body (13/15); a lead distance (9/15); the base line (14/15); F2's pull to the line (13/15); F2's clearance hinge
targeting the profile's planned clearance (13/15; the 60-run set below).
Decision: (user, 2026-12-01) stop the posture profile and keep 5B's shipped profile (`tilt_w200`). The branch keeps
the code (switches off, profile-off logs byte-identical) and the record.
Reason: on the 60-run door set the profile with the base line reached the R4 goal in 48 of 60 runs against 59 (`c7d`),
57 (`tilt_w200`) and 60 (`rule_w600`); Fisher two-sided p 0.002, 0.025 and 0.0003. The mechanisms it targeted were
fixed (a legal base line, F2 on it, the half-turn 0.81 m, no contacts) but the successes did not follow; the failures
spread across mechanisms, mostly B5 holding at the door mouth.
Benchmark scenario(s): `corpus_door.json` (R4's door from the hallway; seeds 1-5 smokes, seeds 1-20 the set).
Metrics before / after: R4 goal 57/60 (`tilt_w200`) -> 48/60; half-turn 0.64 -> 0.81 m; contact runs 0 -> 0; the base's
largest sideways error from its line over the last 2 m before the door 0.25 -> 0.12 m.
Trade-offs / regressions: none on main (nothing merged).
Keep old variant as baseline? Yes: Phase 5B as shipped.
Follow-up: findings for the thesis and later work (branch `posture-profile`, `docs/experiments/posture-profile/results.md`,
commit 6b93edf): (1) followed smoothly, the recorded lattice routes keep the base inside B5's 0.12 m base margin at the
1.05 m door in 10 of 15 runs (the router pads by 0.01 m); a line planned with the margin keeps at least 0.133 m;
(2) F2's clearance hinge (target 0.25 m, out of reach in the door) pushes whichever body is closest and moves the base
about 0.2 m off a legal line in the turn; (3) F2 needs its pose seeds (every seedless variant 0/15); (4) gates of 15
runs cannot judge a behaviour near 90 % (the control's 15/15 on seeds 1-5 was likely luck): judge on 60-run sets. Ideas
kept: the router with B5's margin near doors; a hinge target from a planned clearance for 5B alone. The 0.1 s latency
test of `medium_horizon_node` failed three times at the branch's close on a hot host: rerun on a cool host before any
of the branch is merged.
References: [posture profile spec](superpowers/specs/2026-11-29-posture-profile-design.md) (on main as approved; the
branch carries Amendment 1 and the results).

## 2026-11-29 - Phase 5B fixes, close: the passage clearance and the inside side rule as defaults

Phase: 5B, stage 1 (the F2/B5 hand-over), Tasks 12-14 and the close
Component: `mobile_manipulator_medium` (the passage clearance term with its per-passage target, the inside side rule;
the seed retry and the pan limit off), `mobile_manipulator_campaign` (the Plans log's `passage_target` and `outside`),
`tools/plant` (`medium_diag door_turn`, `panel_clearance.py`)
Problem / hypothesis: in the user's viewer sessions the robot passed doors by tilting the panel back and skimming the
frame, and it turned the arm late. The cheapest passing posture skims at about 5 cm; upright keeps 28 cm. Every plan
schedules its own turn late, and the weak carry pull rewards the delay.
Variants considered: the clearance term with a fixed 0.15 m target (broke the gaps: 91/160); the per-passage target
(kept); the inside side rule (kept); `rule_w600` (the weak pull off, weight 600: the only setting on the 0.7 m turn
bar; gap 152/160 with one contact run); the lead term, the seed retry, the pan limit and no seeds (rejected);
`tilt_w200` and `tilt_w600` (both carry pulls on).
Decision: (user, 2026-11-29) `tilt_w200` in the shipped profiles: `weights.passage_clearance: 200`,
`passage.clearance_m: 0.15`, `passage.inside_side_rule: true`. `rule_w600` stays off. Task 10 (arrival) stays off and
unmeasured. The rejected switches stay in the code, off. The early turn goes to the whole-route posture profile.
Reason: the skimming pass is gone at the door and under the beam, and the gap set does not change; every setting
that moved the turn earlier cost gap runs or the door.
Benchmark scenario(s): E3's eight gap cells, `corpus_door.json`, `v2_low_beam_123_nav`.
Metrics before / after: the panel at R4's frame 0.053 -> 0.100 m (passes under 0.06 m: 55 of 59 -> 7 of 57); under the
beam 0.060 -> 0.122 m; gap 155 -> 155/160; beam 20/20 both; contact runs 0; R4 door goal 59 -> 57/60; hallway first
goal 56 -> 57/60; door half-turn 0.59 -> 0.64 m (bar 0.7 m missed); F2 p99 at the door 119 -> 149 ms (limit 210 ms).
Trade-offs / regressions: R4 57/60 is below the bar of 58 (not significant on 60 runs; the failures are the
crooked-door stop). The side rule ships without its bounded fallback (review I2).
Keep old variant as baseline? Yes: checkpoint 3 (`c7d`, `docs/experiments/phase5b/medium_c7d.yaml`); `rule_w600` as
the best 5B setting for the turn.
Follow-up: the whole-route posture profile ([spec](superpowers/specs/2026-11-29-posture-profile-design.md)); later
Task 10's measurement, the side rule's fallback, reverse motion, the 0.90 m core doors.
References: [results.md](experiments/phase5b/results.md), [ADR 0021](adr/0021-medium-b5-hand-over.md).

## 2026-11-28 - Perception design: perceived space as merged voxel boxes, one stop check, both worker sources

Phase: perception (design, approved 2026-12-01)
Component: the perception design ([spec](superpowers/specs/2026-11-28-perception-design.md)); recorded as
[ADR 0022](adr/0022-perceived-space-as-merged-voxel-boxes.md)
Problem / hypothesis: RQ3 needs the planners' losses under perception, not under a new collision model; safety needs a
check outside B5's optimizer; workers and the carried panel's shadow need a stance.
Variants considered: perceived space as merged voxel boxes into `World` (A), an ESDF with sphere rows (B), one box per
object; no separate check, one whole-body stop check, a base-only guard; given or lidar worker tracks or both; payload
occlusion handled, deferred, or kept at its minimum; perceiving everything or only obstacles flagged unknown.
Decision: (the user, 2026-11-27 and 2026-11-28) A; one whole-body stop check (replacing spec 2 Task 12's guard and the
3D safety check); both worker sources through one interface; payload occlusion at its minimum (filtered returns, the
shadow unobserved, a count); the known map plus obstacles flagged `known: false`; a map-error condition, measured not
gated; losing tight cells in the perceived condition accepted as perception's cost.
Reason: every given/perceived difference is perception's; B5, F2 and the stop check need no new collision code; the
panel's thin geometry would lose the tightest gaps' room as spheres.
Benchmark scenario(s): the perception corpus (statics, beams, gaps, door, workers, maperror; stress added at checkpoint
3).
Metrics before / after: n/a at the design; results in results.md and the Task 10 entry.
Trade-offs / regressions: boxes conservative to the voxel; a second collision model avoided at the cost of the ESDF's
gradients.
Keep old variant as baseline? n/a.
Follow-up: plan [2026-12-01-perception](superpowers/plans/2026-12-01-perception.md), Tasks 0-10.
References: the design's "Approaches considered"; ADR 0022.

## 2026-11-28 - Phase 5B fixes, slice 3: passage commitment (checkpoint 3)

Phase: 5B, stage 1 (the F2/B5 hand-over), Tasks 6-9 (slice 3 re-scoped after an independent F2 analysis)
Component: `mobile_manipulator_medium` (the passage, the posture class, the commitment rule, the wedge check, the lead
term off), `mobile_manipulator_campaign` (the Plans header's passage fields, `--iteration-budget`), `tools/plant`
(`medium_diag` passage posture, `plant_campaign.py --iteration-budget`)
Problem / hypothesis: the 31 gap stalls after slice 1 were a posture-commitment failure (F2 drove in face-on: a plan
ending at the brace face was feasible and cheapest, no cost-to-go); the door's late turn the same cost structure.
Variants considered: the iteration budget at 60 and 90 (not significant); passage commitment (chosen); the first slice
3 (onset multistart, sticky pose, comfort release, clearance target: superseded); the lead term at three settings and
as designed (rejected); the comfort pulls off (rejected).
Decision: (user, 2026-11-28, option A) `passage.commitment: true` in the shipped profiles; the lead term off.
Reason: gap 129 to 155/160 (p < 0.0001), R4 door goal 59/60, beam all swing-free; every earlier-turn variant cost the door.
Benchmark scenario(s): E3's eight gap cells, `corpus_door.json`, `v2_low_beam_123_nav`.
Metrics before / after: gap 129 -> 155/160; R4 door goal 58 -> 59/60 (full scripts 58 -> 55: hallway arrivals); door
half-turn 1.78 -> 2.40 s (bar ~3 s missed); beam swing-free 14 -> 20/20; contact runs 0; F2 p99 within the cap; 5 Hz runs.
Trade-offs / regressions: the hallway first goal 60 -> 56/60 (the turn-around near R5's door counts as a passage).
Keep old variant as baseline? Yes: slice 1 (`s1_traj`), the switch off.
Follow-up: the arrival line-up step (next, measured with the switch on); later the all-blocked case, reverse motion, a
base-heading term before narrow doors.
References: [results.md](experiments/phase5b/results.md), [ADR 0021](adr/0021-medium-b5-hand-over.md).

## 2026-11-27 - Phase 5B fixes, slice 2: one margin for F2 and B5 (checkpoint 2)

Phase: 5B, stage 1 (the F2/B5 hand-over), Tasks 3-5
Component: `mobile_manipulator_medium` (`margins.plan_extra_arm`, `feasible_b5`, `medium_bench geometry`),
`mobile_manipulator_mpc` (`medium_feasibility`), `mobile_manipulator_campaign`, `tools/plant/medium_diag.py`
Problem / hypothesis: the 31 gap stalls left after slice 1 come from the hand-over margins: F2 plans at B5's own
0.05 m, so B5's tracking error trips its constraints; or B5 abandons F2's infeasible plans too soon (2 s).
Variants considered: s2a (F2 plans at 0.05 + 0.02 m, B5 judges a plan by `feasible_b5`); s2c (B5's infeasible
limit off); an extra of 0.01 m (not run: s2a's stalls were B5 holds, and 0.02 hurt cells with ample room).
Decision: (user, 2026-11-27, option A) neither: slice 1's defaults stay; the new settings remain in the code, off.
Reason: s2a worse in the cells with room (99/120 against 115/120, p = 0.0007); s2c the same (115/120).
Benchmark scenario(s): E3's eight gap cells, `corpus_door.json`, `v2_low_beam_123_nav`.
Metrics before / after: gap 129/160 (slice 1), s2a 102/160, s2c 129/160; door 58/60 and beam 20/20 in all three; 0
contact runs. Geometry: the edge-on panel keeps 0.146/0.116/0.086/0.056 m in the 0.60/0.54/0.48/0.42 m gaps; no other
qualified pose fits.
Trade-offs / regressions: none (no default changed).
Keep old variant as baseline? Yes: slice 1 (`s1_traj`).
Follow-up: slice 3 (the door turn), re-measured on slice 1's plans first; later, F2's infeasibility in the 0.48 m and
0.42 m gaps (posture switch timing, heading, the solver).
References: [results.md](experiments/phase5b/results.md), [ADR 0021](adr/0021-medium-b5-hand-over.md).

## 2026-11-26 - Phase 5B fixes, slice 1: drivable F2 plans that B5 follows by time (gate)

Phase: 5B, stage 1 (the F2/B5 hand-over), Tasks 2a and 2c
Component: `mobile_manipulator_mpc` (B5's medium reference: `medium_speed_index: trajectory`), `mobile_manipulator_medium`
(F2's skid weight, `sample_dt`), `mobile_manipulator_campaign` (the pairing check)
Problem / hypothesis: with F2's sideways cost raised (skid 5000) F2 turns on the spot instead of sliding; B5 read the
turn by arc length and compressed 4 s of turn and arm swing into ~1 s (2 gap contact runs); the same arc reading was
the standstill.
Variants considered: B5 follows F2's plan by time (chosen, user 2026-11-26); time only where the plan turns on the spot;
slowing B5 near obstacles.
Decision: (user) B5 reads heading, posture, speed and the lag reference at plan time (the lag at most 0.3 m ahead),
on the plan's samples; F2 samples also every 0.2 s of plan time; the two go together (the session refuses a mismatch).
Reason: 27 of 27 standstill and door seeds reached without contact; the ensembles below.
Benchmark scenario(s): E3's eight gap cells, `corpus_door.json`, `v2_low_beam_123_nav`.
Metrics before / after: gap 86/160 to 129/160, contact runs 1 to 0, standstills 22 to 0 (all sets); door 59/60 to
58/60 (two `infeasible_gate_hold` at the door mouth); beam 20/20 (swing-free passes 5 to 14); F2's cycle p99 lower;
time to goal 1.23-1.25x (the last metre 5.4 s to 8.1 s).
Trade-offs / regressions: slower final approaches; the door one run short of 59/60.
Keep old variant as baseline? Yes: Task 0 (main 8a12cd2); defaults unchanged until checkpoint 1.
Follow-up: checkpoint 1 (the defaults); slice 2 (the margin hand-over: all 31 remaining gap stalls and both door
failures are infeasible plans); slice 3 re-measured on these plans.
References: [results.md](experiments/phase5b/results.md), [root_cause.md](experiments/phase5b/root_cause.md).

## 2026-11-26 - Phase 5B fixes: the passage stalls are F2's sideways plans; slice 1 revised

Phase: 5B, stage 1 (the F2/B5 hand-over), Task 2
Component: `mobile_manipulator_medium` (F2's cost: skid, contour), `mobile_manipulator_mpc` (B5's medium reference),
`mobile_manipulator_campaign` (fork keys)
Problem / hypothesis: slice 1 (B5 reads F2's speed by plan time, so a fresh plan from rest lifts B5 past the dead band)
got 10 of 19 standstill forks to the goal but not the door run; a breakaway floor did no better.
Variants considered: the time index with a capped lift, with a breakaway floor; F2's skid weight 500 and 5000; the
time index alone, skid 5000 alone and both on the three ensembles (docs/experiments/phase5b/results.md, Task 2).
Decision: (user, 2026-11-26) the root cause, then the fix: F2 plans the base as nearly holonomic (contour 0.5, skid
50) and resolves each passage in its last 0.5 m with a sideways slide the skid-steer cannot make (the gap standstill,
the late door turn). Slice 1 becomes "drivable F2 plans": no sideways motion, after fixing its two consequences (2
gap contact runs, 5 hallway goal misses); the time index stays in the code, off.
Reason: the stops' geometry, F2's lateral plan speed by distance to the passage, the winning plans' cost terms
(root_cause.md); skid 5000 alone 112 of 160 gap runs against 86, the time index alone 96.
Benchmark scenario(s): E3's eight gap cells, `corpus_door.json`, `v2_low_beam_123_nav`.
Metrics before / after: gap 86/160 (Task 0), 112/160 with skid 5000 (with 2 contact runs and the door 53/60: not
adopted yet).
Trade-offs / regressions: none on the defaults (every switch off; reference logs unchanged).
Keep old variant as baseline? Yes: Task 0's (main 8a12cd2).
Follow-up: Tasks 2a (the contacts), 2b (the final approach), 2c (gate, checkpoint 1); slices 2 and 3 as planned, slice
3 re-measured on drivable plans first.
References: [root_cause.md](experiments/phase5b/root_cause.md), [results.md](experiments/phase5b/results.md),
[the design](superpowers/specs/2026-11-25-phase5b-fixes-design.md).

## 2026-11-25 - Route refusals: Smac's turns graze the padded footprint between its checked poses

Phase: spec 2 follow-up (the check after the medium-diagnosis merge)
Component: `mobile_manipulator_routing` (the search wrapper, the swept validation), Smac Lattice port
Problem / hypothesis: 9 of 60 door runs had a route refused by the swept validation, seed-dependent (diagnosis.md).
Variants considered: n/a (a check: reproduce, locate, decide fix or follow-up).
Decision: (user, 2026-11-25) timeboxed check; result: not a small fix, a spec 2 follow-up for the user to slot.
Cause: in turns in place beside the hallway's walls the footprint's far vertices sweep centimetres between Smac's
checked lattice poses; the swept validation tests the continuous motion and refuses (the padded footprint overlaps a
wall cell by 0.9 mm in one case, the robot's hull 19-33 mm clear throughout), and a refused route fails the goal with
no second attempt. Which poses Smac picks depends on the start's sub-millimetre perturbation.
Reason: the reproduction `DISABLED_HallwaySeedsDiagnostic` (test_v2_routes.cpp) and its gaps over the swept motion.
Benchmark scenario(s): `v2_room_r4_nav` to the hallway points of corpus_door.json.
Metrics before / after: n/a.
Trade-offs / regressions: none (diagnostic only).
Keep old variant as baseline? n/a.
Follow-up: fixed the same day (user: "fix now before 5B"): a refused route is re-planned around the blocking cells, up
to 3 times, on a marked copy of Smac's costmap (route-refusal-retry design); the 60 door runs: 0 refusals (was 9),
both goals reached in 59 of 60; routes without a refusal unchanged.
References: [route-refusals-2026-11-25.md](experiments/plant-routing/route-refusals-2026-11-25.md).

## 2026-11-25 - The medium-planner diagnosis: the hand-over at the margin and a speed standstill

Phase: the start of 5B (the medium-planner diagnosis)
Component: `mobile_manipulator_medium` (the planner), `mobile_manipulator_mpc` (B5's medium reference, medium switch,
output stage), `mobile_manipulator_campaign` (the fork, the seed detail)
Problem / hypothesis: E3's gap cells fail with F2 infeasible near the obstacle; the user saw a door stall with a plan
that was not executed and a side pivot at the 1.23 m beam (step 4, 5B notes).
Variants considered: logs only; replays of the same state with one setting changed (chosen; the margin, the
iteration budget and per-seed cap, the waiting share, the seeds, B5's infeasible-follow limit); offline snapshots.
Decision: (user, 2026-11-22 and 2026-11-24) causes only, fixes chosen in 5B's design. Findings: F2 ends a few
millimetres outside the 0.05 m margin (about half the replays end just outside a smaller margin too, the others
deeper); B5 drops its plan after 2 s and stalls alone; no
single setting gets the robot through (0-2 of each). The door stall and 21 gap runs (18 replayed) are a speed standstill: F2's plan
starts at the measured zero speed, B5 reads it at its own position and its command falls under its 5 mm/s dead band.
`fold_back` is tried every fifth cycle; its most common failure is the beam (51 of 138 tries).
Reason: the replays and B5's logged commands (diagnosis.md, Summary).
Benchmark scenario(s): E3's eight gap cells, `v2_room_r4_nav` (three hallway approaches), `v2_low_beam_123_nav`.
Metrics before / after: n/a (no fix); baseline equal to E3's m050 sweep run for run.
Trade-offs / regressions: none (diagnostics off by default; default logs checked unchanged against main).
Keep old variant as baseline? n/a.
Follow-up: 5B's design starts from the five starting points in diagnosis.md (the hand-over at the margin, the
standstill, seed coverage, the iteration supply only within the period, the tightest cells' geometry). The route
search's swept-validation refusals (9 of 60 door runs, seed-dependent: 3-5 of 20 runs to the same hallway goals) are
next after this branch merges, before 5B's design (user, 2026-11-25): a timeboxed check (reproduce one refusal, find
the failing pose and why; fix it with a test if small, else a spec 2 follow-up for the user to slot). The user
recreates the door stall in the viewer.
References: [diagnosis.md](experiments/medium-diagnosis/diagnosis.md),
[the design](superpowers/specs/2026-11-22-medium-diagnosis-design.md).

## 2026-11-22 - E5 moves to the end; the medium-planner diagnosis and 5B before perception

Phase: execution fixes (E5) and the order after spec 4
Component: the roadmap order
Problem / hypothesis: E5 had been reduced to the Unity check and the B5 re-freeze (2026-11-18), and the medium-planner
diagnosis waited for spec 2, spec 4 and E5 (2026-11-19). Spec 2 and spec 4 are done.
- A re-freeze now would likely be redone: perception, 5B and 5C can still change B5's inputs or settings.
- The plant carries the final tables and the live end-to-end check (2026-11-07), and the plant need not match Unity
  one to one (2026-11-06). The Unity check matters only if Unity results enter the thesis.
Variants considered: E5 now; E5's re-freeze at the campaign revision and its Unity check decided later; E5 dropped.
Decision: (user, 2026-11-22)
- E5's B5 re-freeze moves to the campaign revision, before the final baseline run.
- E5's Unity check (the ROS node's unicycle model against the plant's tracking model, the follow switch, the door cells,
  the latch) is decided when the thesis's results chapter is planned: a short smoke run on the door cells if Unity
  results are reported, otherwise a recorded limitation.
- Next: the medium-planner diagnosis (E3's gap cells; the user's door stall and low-beam pivot, with the viewer's
  overlay 7 and seeds table), then 5B. Perception is deferred until after 5B.
Reason: the diagnosis no longer waits on anything, and its findings feed 5B. The re-freeze belongs right before the
final runs.
Benchmark scenario(s): none (an ordering decision).
Metrics before / after: n/a.
Trade-offs / regressions: the ROS node keeps the unicycle prediction model until the Unity check is decided, so Unity
runs use a B5 that the plant's E1/E2 measurements do not cover.
Keep old variant as baseline? n/a.
Follow-up: the medium-planner diagnosis (see the 2026-11-19 entry and docs/experiments/execution-fixes/e3.md,
"Diagnosis"), then 5B; perception after 5B.
References: [e1.md](experiments/execution-fixes/e1.md), [e2.md](experiments/execution-fixes/e2.md),
[e3.md](experiments/execution-fixes/e3.md).

## 2026-11-20 - A native macOS backend is a deferred subphase

Phase: the plant's specs (after spec 4A)
Component: the plant backend's build (`plant_demo_server`, campaign tools)
Problem / hypothesis: in Docker on the Mac, a fullscreen viewer slowed the backend to about 0.65x, and container
builds are limited (2 jobs, bind-mounted sources). A native build would remove the VM.
Variants considered: native soon (as the development platform); native at product packaging; no native build.
Decision: (user, 2026-11-20) a deferred subphase, started only when the user decides.
Reason: windowed recording already gives 1x on the Mac, and nothing ahead depends on it.
Benchmark scenario(s): none (not started).
Metrics before / after: n/a.
Trade-offs / regressions: none while deferred.
Keep old variant as baseline? The container stays the reference for thesis numbers in any case.
Follow-up: when started, the scope as discussed:
- **Separate the core.** Take the demo server's session (`session.cpp`, `closed_loop_case.cpp`) off `arm_stream` and
  `replay_bag` (rclcpp, rosbag2), as a pure refactor checked by identical campaign outputs in the container.
- **Replace the ROS plumbing:** the `urdf` wrapper by urdfdom, and `ament_index_cpp` by a configured data path.
- **One set of build files** that builds with ament in the container and with plain CMake on macOS, with the
  dependencies from Homebrew or source (HPIPM/BLASFEO and DAQP are the risks).
- **Recorded routes** (rosbag2) stay container-only unless they are converted once.
- **The planners** (B5, F2, the Smac port, the MuJoCo plant) are already ROS-free in source.

References: [plant viewer README](experiments/plant-viewer/README.md) (slowdown experiments).

## 2026-11-20 - The plant viewer's display clock is smoothed (lag 0.1 s)

Phase: the plant's specs (spec 4A, the Unity viewer)
Component: `ViewerState.TrySample`, the display clock
Problem / hypothesis: the user saw the robot stutter.
- States arrive every 20 ms on average, but measured gaps range from 8 to 45 ms.
- The display clock was re-anchored on each arrival at a 0.04 s lag, so that jitter became jumps and freezes.
- Replaying 20 s of recorded arrivals at 60 FPS: 0-29 ms of simulation time per frame, 1.3% of frames frozen.

Variants considered: the re-anchored clock; a smoothed clock.
Decision: (user, 2026-11-20) the smoothed clock.
- While running, it advances every frame at the arrival rate and is pulled toward newest minus 0.1 s at 2/s; it
  jumps there when it is more than 0.5 s off.
- Paused, it shows the newest State.
- After a run or a speed change, it uses the requested speed until 0.25 s of new States have arrived (final review
  M2).

Reason: smooth motion in recordings; the lag delays only the picture, never the backend.
Benchmark scenario(s): v2_open_yard_nav to (4, 0, 0), 1x.
Metrics before / after:
- replayed arrivals: 0-29 ms per frame, 1.3% frozen / 15.8-17.1 ms, 0% frozen;
- in the player, windowed: 15.2-18.0 ms per frame, 0% frozen.

Trade-offs / regressions: the picture runs 0.1 s behind the backend.
Keep old variant as baseline? No.
Follow-up: none.
References: [plant viewer README](experiments/plant-viewer/README.md), design 6.2.

## 2026-11-20 - The plant viewer's player defaults to the Balanced quality level

Phase: the plant's specs (spec 4A, the Unity viewer)
Component: the macOS player's quality level
Problem / hypothesis: the design asks for a stable 30 FPS: p99 frame time at most 33.3 ms, at 1920 x 1080, in the
macOS player, with a screen recorder running. The project's default quality level, High Fidelity, measured p99
34.0 ms on the MacBook Air M4.
Variants considered: a new `Viewer` quality level (as designed); the existing Balanced level.
Decision: (call, plan 4A Task 7) the player selects a quality level at launch (`-quality`) and defaults to Balanced.
No new level: it would add an HDRP asset beside the settings that the ROS simulator mode shares.
Reason: Balanced measured p99 30.0 ms and a mean of 58.4 FPS on the same route.
Benchmark scenario(s): v2_open_yard_nav, destination (18, 0, 0) at 1x, realistic mode with lidar.
Metrics before / after: p99 34.0 ms / 30.0 ms; mean 44.8 / 58.4 FPS; 60 FPS frames 35.1% / 72.8%.
Trade-offs / regressions: lower rendering quality in videos; `-quality "High Fidelity"` restores it on a faster host.
Keep old variant as baseline? Yes, as a launch option.
Follow-up: 4C qualifies all workloads and the Windows player. The demo route's backend speed (about 0.62x
achieved) is open.
References: [plant viewer README](experiments/plant-viewer/README.md), [ADR 0020](adr/0020-plant-viewer-renderer-mode.md).

## 2026-11-20 - Spec 4 is designed first, then executed as three compact plans

Phase: the plant's specs (spec 4, the Unity viewer)
Component: the spec 4 plan
Problem / hypothesis: a review against the brainstorming and writing-plans standards found that the spec 4 brief
is a requirements brief, not a design, and that the plan is a staged roadmap. Its items are requirements without
tests, interfaces or commit steps, and its Task 1 puts all display data into the protocol before any viewer exists.
Variants considered: one large plan following Tasks 1-8; three staged plans.
Decision: (user, 2026-11-20) Task 0 produces the viewer design with the user. Execution then follows three plans
written to the writing-plans standard: 4A, the first demo (schema 4 essentials, client, display rig, cameras,
minimap goals, session controls); 4B, telemetry, console and overlays, each adding its own schema fields; 4C,
replay, performance measurement and native players. Keep the plans compact, without lowering quality.
Reason: each stage can be tested and reviewed on its own, and destination selection, the primary use, comes first.
Benchmark scenario(s): none (a planning decision).
Metrics before / after: n/a.
Trade-offs / regressions: 4B and 4C are planned later, on 4A's measurements.
Keep old variant as baseline? n/a.
Follow-up: spec 4 Task 0, the viewer design.
References: [spec 4 plan](superpowers/plans/2026-11-18-plant-unity-viewer.md),
[brief](superpowers/specs/2026-11-18-plant-routing-unity-viewer-brief.md).

## 2026-11-19 - The plant's lidar costmap and base guard move to perception

Phase: the plant's spec 2
Component: spec 2's scope (plan Tasks 11 and 12, milestone C)
Problem / hypothesis: spec 2 included a base-band lidar self-filter, a persistent observed layer and an observed-base
command guard, rebuilding the persistent obstacle layer of Nav2's global costmap. Spec 4's first demos do not need
them. The perception phase builds on the same observation path and is likely to replace a base-band, persistence-only
costmap.
Variants considered: finish milestone C in spec 2; move it to perception.
Decision: (user, 2026-11-19) Tasks 11 and 12 move to the perception phase. Spec 2 keeps Task 10: acquisition-time
observations, one session-owned scan path and labels kept out of production. Spec 2 completes with milestones A and
B, Task 10 and Tasks 13-14.
Reason: spec 4 sooner; one design for the observation-to-costmap path, inside perception.
Benchmark scenario(s): none (a scope decision).
Metrics before / after: n/a.
Trade-offs / regressions: until perception, generated-route runs plan on the static map plus declared known
obstacles. Obstacles appearing mid-run reach B5's own world model but not the route planner. Recorded Nav2 routes are
unchanged.
Keep old variant as baseline? n/a.
Follow-up: the perception phase starts from plan Tasks 11 and 12 (kept as its starting design) and Task 10's
observation contract.
References: [spec 2, Amendment 2](superpowers/specs/2026-11-18-plant-route-planner-design.md),
[plan](superpowers/plans/2026-11-18-plant-route-planner.md).

## 2026-11-19 - The medium-planner diagnosis after spec 2, spec 4 and E5

Phase: execution fixes (after E3) and the plant's specs
Component: the roadmap order
Problem / hypothesis: E3's failed passage runs stall near the obstacle with the medium planner infeasible in most
cycles (an association; e3.md, "Closing"). The 2026-11-18 entry put a diagnosis first, before the specs.
Variants considered: diagnose now; after spec 2, spec 4 and E5.
Decision: (user, 2026-11-19) the medium planner's stalls and holds are diagnosed more closely after spec 2, spec 4
and E5 are done; this replaces "first, before any of these" in the 2026-11-18 entry. Started work is kept:
- the runs on E3's gap cells (`experiment_runs/e3/diag`: B5-only and F2 at a 0.03 m margin);
- the uncommitted `--iteration-budget` spike in the `diag-medium-budget` worktree.
Reason: finish the branch in progress first.
Benchmark scenario(s): none (an ordering decision).
Metrics before / after: n/a.
Trade-offs / regressions: the passage stalls stay as they are until then.
Keep old variant as baseline? n/a.
Follow-up: the diagnosis. A same-state replay of the first persistently infeasible planning state over margins and
the iteration budget is the candidate test (e3.md, "Closing").
References: [e3.md](experiments/execution-fixes/e3.md).

## 2026-11-19 - The plant's route search is a port of Smac Lattice; 4,096 iterations per tick

Phase: the plant's spec 2
Component: the route search (`mobile_manipulator_routing`) and its per-tick budget
Problem / hypothesis: our own lattice search planned slowly through V2's corridors and doors. At 256 expansions per
tick, `spine` held 54 s, and `yard_store` needed more than 1,000,000 expansions.
Variants considered: a conservative admissible wall-aware bound; Smac Lattice's search itself.
Decision: (user, 2026-11-19) a direct C++ port of `nav2_smac_planner` 1.3.13 SmacPlannerLattice with the baselines'
settings, no creative changes ([ADR 0019](adr/0019-route-search-ports-smac-lattice.md)). The per-tick budget is
4,096 Smac iterations (user, the same day).
Reason: it is the planner the baselines used; the thesis can name it.
Benchmark scenario(s): 342 equivalence cases against the installed planner; the 38 V2 scenario destinations.
Metrics before / after:
- equivalence: the same outcome in all 342 cases, and the same raw and smoothed plans for every route found;
- V2: 38 of 38 destinations found;
- longest planning hold: more than 60 s, or the search exhausted, before; 0.96 s after (`services_deadend`).
Trade-offs / regressions: routes may end within Smac's 0.20 m tolerance of the goal (the controller still drives to
the requested pose). Unknown map cells are free, as in Nav2's costmap.
Keep old variant as baseline? no (removed).
Follow-up: none.
References: [implementation.md](experiments/plant-routing/implementation.md), "Smac Lattice port".

## 2026-11-18 - Order after E3: the plant's viewer, route planner and perception before 5B and 5C; E4 dropped

Phase: execution fixes (after E3) and the plant's specs
Component: the roadmap order (step 12 order and "The plant's remaining specs")
Problem / hypothesis: E3 found the passage failures are not margin-limited; E4 (rows between the collision stages) would have the same problem (little to win: the ideal plant keeps >= 38.5 mm at the 0.05 m margin when it reaches, and no contact in the sweep came from a dip between stages). The author needs to see runs to judge them.
Variants considered: the order of 2026-11-07 (execution fixes, 5B, spec 2, 5C, perception, spec 3, ...); spec 4, spec 2 and perception first.
Decision: (user, 2026-11-18) E4 is dropped (Phase 4B-C's mid-stage rows stay available behind their switch); E5 is reduced to the Unity check and the B5 re-freeze; then spec 4 (the Unity viewer of the plant), spec 2 (route planner, costmap, lidar self-filter), perception, 5B, 5C, spec 3, the campaign revision, Phase 6. First, before any of these, a diagnosis of whether the medium planner causes the passage failures on E3's gap cells.
Reason: spec 4 shows the runs; perception is the thesis's research gap and builds on spec 2's costmap; 5B and 5C block none of them and are then compared on the final perception inputs.
Benchmark scenario(s): none (an ordering decision).
Metrics before / after: n/a.
Trade-offs / regressions: the medium planner's passage stalls stay unfixed until 5B unless the diagnosis pulls a fix forward.
Keep old variant as baseline? n/a.
Follow-up: the medium-planner diagnosis (docs/experiments/execution-fixes/e3.md, "Diagnosis"); the thesis introduction's learned-margin claims (contribution 2, RQ1, Section 1.3.6) to rewrite.
References: [e3.md](experiments/execution-fixes/e3.md) "Closing".

## 2026-11-18 - Destination-first plant routing and Unity viewer on one branch

Phase: the plant's specs 2 and 4.
Component: the ROS-free route source, headless goal interface and Unity demo client.
Problem / hypothesis: the intended viewer is an interactive live demo with destinations selected on a minimap.
The current plant creates straight routes for new destinations and otherwise depends on recorded/scenario routes.
Variants considered: a viewer of predefined routes first; bringing forward the ROS bridge to run Nav2; our own
ROS-free state-lattice planner followed by the viewer.
Decision: (user, 2026-11-18, subsequent design discussion) create `plant-routing-unity-viewer` from
`e3-learned-margin` at `4d9a16f`, covering spec 2 first and then spec 4. Implement our own C++ lattice
planner, using the established Nav2 workflow as the reference. The first viewer runs the full hierarchy;
a newly accepted destination replaces the current one and triggers replanning. Headless campaigns and
other backend clients can submit destinations during execution without Unity or ROS 2. Destination-first
staging starts with the known map; the self-filter and persistent lidar costmap complete spec 2.
Reason: interactive destination selection needs a route source independent of recordings and of the renderer.
Benchmark scenario(s): design only; acceptance cases and numeric budgets remain to be specified in the plan.
Metrics before / after: none; no implementation or runtime validation is claimed.
Trade-offs / regressions: our route source needs its own correctness and Nav2 comparison evidence. Generated-route
runs are a separate experimental condition from recorded-route runs. The earlier same-day spec 4/spec 2 ordering
is superseded by spec 2/spec 4; the medium diagnosis, E5 and B5 re-freeze obligations remain recorded separately.
Keep old variant as baseline? recorded routes remain available for matched comparisons and reproduction; actual
Nav2/MoveIt baselines still require spec 3, which is outside this branch's scope.
Approval: the user approved the spec 2 design and spec 4 requirements on 2026-11-18. The
[spec 2 implementation plan](superpowers/plans/2026-11-18-plant-route-planner.md) and
[spec 4 roadmap](superpowers/plans/2026-11-18-plant-unity-viewer.md) organize the next work; spec 4 still
needs its detailed technical design and performance workload before viewer implementation.
Follow-up: implement and validate spec 2 task by task, then complete spec 4's technical design and implementation,
including the renderer-mode ownership ADR and AGENTS amendment.
References: [phase brief](superpowers/specs/2026-11-18-plant-routing-unity-viewer-brief.md),
[approved spec 2 design](superpowers/specs/2026-11-18-plant-route-planner-design.md).

## 2026-11-18 - Execution fixes E3, CP1: no learned tracking margin (narrow no-go)

Phase: execution fixes (E3, checkpoint CP1)
Component: B5's collision rows (`collision.margin_m`, arm and panel), the medium planner's `margins.arm`; the plant tools (`margin_analysis.py`, `margin_sweep.py`, `margin_cp1.py`); the row trace (`--row-trace`)
Problem / hypothesis: a collision margin that follows the commanded motion, learned from the tracking error, lets the robot pass tighter gaps than any fixed margin at the same safety.
Variants considered: a fixed-margin sweep (0.05, 0.04, 0.03, 0.02 m) on sixteen tightness cells, realistic and ideal plants (2,560 runs); a slow-passage control (piloted, dropped: a slower reference stops the gap's passage); a learned margin built through a constant then a slope on the commands (Stage 2, not built).
Decision: (user, 2026-11-18) narrow no-go: the learned margin is not built. The arm and panel margin stays 0.05 m. Scoped to this feature set, estimator and cell population; not a finding that tracking error cannot be predicted.
Reason: CP1's Predictability is not met: the first fit saves -13 to +6 % against a constant bound, the best linear weights found at most 10 % (bar 30 %). Near the obstacle the motion is all arm-moving or turning, with errors a few mm apart. A smaller fixed margin does not raise passage in general (failed runs stall near the obstacle with the medium planner infeasible); tracking costs 2 to 3 mm of median clearance. Size met (4 to 13 mm, per run); Dependence unavailable; Trade met as written, not causal (the ideal mode also changes B5's model).
Benchmark scenario(s): `e3_{beam,gap}_{straight,turn}_{1..4}` (scenarios_site_v2.yaml), F2, seeds 1-20, MuJoCo plant.
Metrics before / after: n/a (no change). Realistic gap passage 86, 106, 106, 97 of 160 from 0.05 to 0.02 m; beam 154, 151, 145, 145.
Trade-offs / regressions: none (defaults unchanged; the row trace is off by default and leaves frames identical). No fixed margin is safe on every cell with every run counted, so none is adopted.
Keep old variant as baseline? yes: nothing changed.
Follow-up: rerun the measurement on the campaign revision's irregular passages (done 2026-12-10: the no-go holds on the tilted cells, campaign revision results, Task 10); candidates for the next sub-project: an arm-dynamics or lag term in B5's model (the true-state start lowers the 0.1 s error statistic by 61 % arm, 79 % panel), a same-state replay of the medium planner's infeasibility in the passage, the stalls on slack plans.
References: [e3.md](experiments/execution-fixes/e3.md) "CP1" and "Closing"; [e3_sweep.md](experiments/execution-fixes/e3_sweep.md); spec docs/superpowers/specs/2026-11-15-e3-learned-margin-design.md (Amendment 1).

## 2026-11-14 - Execution fixes E2, CP4: B5 predicts with the plant's tracking model; the output stage follows the plan

Phase: execution fixes (E2, checkpoint CP4)
Component: B5's prediction (`tracking_model_mujoco.yaml`, the plant runs' default), its online correction (the turn gain alone), the output stage (`breakaway_follows_plan`)
Problem / hypothesis: the unicycle prediction missed the base's turn response (grip-dependent) and its turning centre (it follows the centre of mass); the breakaway lift ratcheted the depth; store_room for B5 alone, the gate's left swing and the deep holds were the hand-off cells.
Variants considered: the follow switch alone; the static map with an online correction of g_inf and k (failed T3 at mu 0.8); the offset model with the correction of g_inf and k, with none, and with the turn gain alone (chosen); a lateral-velocity state and an online residual (not needed).
Decision: (user, 2026-11-14) adopt: `breakaway_follows_plan: true` in the shared `wholebody_mpc.yaml`; plant runs predict with the MuJoCo model and correct the turn gain alone unless the B5 config names a model (`--tracking-model none` the unicycle); the ROS node keeps the unicycle until E5. Acceptance exceptions as documented: T2's clearance medians (13 cells, none a margin regression where measured), T11 at mu 0.6, T5 for B5 alone at the low beams (to the approach/hold policy, deferred to Phase 6).
Reason: reached up in every set with no significant loss (store_room B5 0 -> 20, mu 0.8 10 -> 19; F2 3 -> 20; gate 16 -> 20; deep holds near 0); confirmed on fresh seeds 21-40; the one-stage lateral error falls 40-60 %; the B5 cycle is faster; twins diverge 4 of 280 (13 with the follow switch alone, 21 with Task 10's candidate).
Benchmark scenario(s): E1's ensembles (twins A, chicane twins, campaign B, grip at mu 0.4 and 0.8; 1340 runs); fresh seeds on store_room, the gate and the chicane; the 18-run closed-loop check at three grips.
Metrics before / after: in e2.md "The turning-centre offset" and "CP4 checks".
Trade-offs / regressions: clearance medians fall 1.4-32 mm in 13 cells (the nearest part changes; no contacts); the correction costs 17 % of 2 s yaw at mu 0.6; Unity runs the follow switch unmeasured until E5.
Keep old variant as baseline? the unicycle (`--tracking-model none`; E1's configs) and the frozen output stage (`breakaway_follows_plan: false`).
Follow-up: the approach/hold policy, deferred to Phase 6 (user, 2026-11-14; revisit at E5 or for the live demo); log the margin depth while moving by default; E5: Unity's model.
References: [ADR 0018](adr/0018-tracking-model-in-b5-prediction.md); [e2.md](experiments/execution-fixes/e2.md); spec Amendments 1-3.

## 2026-11-13 - Execution fixes E2, CP3: no speed-in-turns term; the ensembles run the online correction

Phase: execution fixes (E2, checkpoint CP3)
Component: the B5 prediction model (`tracking_model_mujoco.yaml`, `e2_identify.sh`), the ensembles (Task 10)
Problem / hypothesis: Task 9 checked the E2 candidate (follow switch, model, online correction) on 54 closed-loop runs at mu 0.6, 0.4 and 0.8.
Variants considered: the speed term dropped, refitted, or kept; the ensembles with the correction, with the fixed prior, or both.
Decision: (user, 2026-11-13) drop the speed term (`speed_turn: 0`, model refitted without it: sideslip 0.1955 -> 0.1885); the ensembles run the candidate with the correction on.
Reason: T1: B5's per-cycle model cuts the one-stage yaw error 39-62 % and lateral 24-43 % at every grip, but the speed term made forward 5-20 % worse (without it forward equals the unicycle's). T11: the correction beats the unicycle pooled at every grip over 1-2 s, but at mu 0.6 it is 5 % worse than the fixed prior on 2 s yaw, and at mu 0.4 the unicycle is better per cell in 3 of 4 cells. T7: no slower (solve p50 -22 %).
Benchmark scenario(s): the 18 measurement runs (ratchet, store_room B5, gate) per grip; T7 against the same 18 with the follow switch alone.
Metrics before / after: in e2.md "Closed-loop check".
Trade-offs / regressions: the per-cell T11 residuals stay open; T3/T4 decide.
Keep old variant as baseline? the fixed prior (`--tracking-adaptation off`) for cells where the correction regresses.
Follow-up: Task 10 ensembles (T2-T5).
References: [e2.md](experiments/execution-fixes/e2.md); spec Amendment 1 (note) and Amendment 2.

## 2026-11-13 - Execution fixes E2, Task 8 review: no arm delay compensation (reverses that part of CP1)

Phase: execution fixes (E2, Task 8 review C1)
Component: `mobile_manipulator_mpc` (`tracking_model_mujoco.yaml`, the state at actuation), the arm command path (campaign `ArmCommandPath`, the node's stream), `e2_identify.sh`
Problem / hypothesis: CP1 built "arm delay compensation" on a 0.04 s delay, identified from B5's command to the physical joints. Task 8 advanced B5's arm state through the commands of the last 0.04 s.
Variants considered: drop the arm advance (arm_delay_s 0); keep the 0.04 s and redesign the stream so a compensated plan begins at now + delay; defer the question.
Decision: (user, 2026-11-13) drop the arm advance: `arm_delay_s: 0` in the MuJoCo model, and the term left out of the identification. The advance stays in the code for a base delay (0 for MuJoCo).
Reason: B5's arm state is the streamed reference (campaign and node), which already holds every command when it is sent, and the stream's first point is the plan's stage 0. Advancing that state double-counts, and each replan streams the advanced start as the new reference: the reviewer measured 7.8 mrad of creep after 4 cycles. The joints' lag behind the reference is the servo's tracking, which B5 does not plan.
Benchmark scenario(s): none (a stream/state contract counterexample, Task 8 review C1).
Metrics before / after: n/a.
Trade-offs / regressions: the physical arm trails B5's reference by about 0.04 s. B5's clearance is computed on the reference, so a lagging arm is a possible clearance gap, not addressed here.
Keep old variant as baseline? `arm_delay_s` remains a model key; setting it reintroduces the advance (not valid with the reference-state arm path).
Follow-up: if arm-lag clearance matters (Task 9/10 contacts on arm links), model the joint lag in the clearance, not in the planning state.
References: [e2.md](experiments/execution-fixes/e2.md) "Delay compensation"; the Task 8 review; spec Amendment 1 (note).

## 2026-11-12 - Execution fixes E2, CP1: the depth ratchet is B5's breakaway output stage; the model terms

Phase: execution fixes (E2, checkpoint CP1)
Component: `mobile_manipulator_mpc` (Controller's output stage, `breakaway_output`), the B5 prediction model (E2), the plant tools (`model_rollout.py`, `e2_measure.sh`)
Problem / hypothesis: E1 left the depth ratchet's cause open: (a) B5's base model against the wheel-contact base, or (b) sub-breakaway commands the plant does not execute as B5 assumes.
Variants considered: the CP1 short list (delay compensation, speed ratio, turn gain, sideslip, deadband, arm command delay, a lateral-velocity state), measured by replaying B5's model against 18 diagnostic reruns and an open-loop excitation.
Decision: (user, 2026-11-12) fix the output stage in E2 (the breakaway boost follows the plan, switch `breakaway_follows_plan`, Task 4b); build the turn gain (function of abs omega), sideslip, speed falling in turns and arm delay compensation; leave out the lateral state (provisional), a constant speed ratio, base delay compensation, a hard deadband; probe store_room B5's cause before deciding to fix or defer.
Reason: in every cycle of the three ratchet episodes the sent yaw command opposes the plan's: the rate band keeps the old command's sign and the boost to 0.07 rad/s from rest re-kicks it (plan -0.9 mm per 0.1 s, sent +1.5 to +2.1 mm, measured +0.7 to +1.7 mm). The term shares at 0.1 s: turn gain 38 / 53 % of the yaw error, arm delay 15 / 51 %, sideslip 23 / 34 % on turning windows, speed loss in turns 8 / 15 %.
Benchmark scenario(s): E1's five ratchet runs, store_room B5 seeds 1-5, gate_right_swing F2 seeds 1-5, 7, 11, 19 (all reproduce E1's frames exactly); the open-loop excitation (29 segments).
Metrics before: n/a (measurement).
Metrics after: to come (Task 4b's judgment runs, T9 / T10).
Trade-offs / regressions: the fix changes B5's command path on Unity too (the boost is Unity's breakaway); judged by ensembles before adoption.
Keep old variant as baseline? `breakaway_follows_plan: false` is the frozen behaviour.
Follow-up: Task 4b (fix, probe); E5 (whether Unity shows the latch).
References: [e2.md](experiments/execution-fixes/e2.md); spec Amendment 1 (docs/superpowers/specs/2026-11-11-e2-tracking-prediction-design.md).

## 2026-11-09 - Execution fixes E1: the slack gate bounds a pair's depth; B5 leaves infeasible medium plans

Phase: execution fixes (E1)
Component: `mobile_manipulator_mpc` (Controller's slack gate, MediumSwitch, `wholebody_mpc.yaml`), the plant tools (`divergence.py`, `compare_variants.py`, `e1_ensembles.sh`)
Problem / hypothesis: on the MuJoCo plant the gate locked at a margin (a pair just inside it could plan only 0.1 mm deeper; 19 permanent holds) and four runs touched while every plan passed the gate (B5 on infeasible medium references for 7-27 s, the base drifting deeper each cycle than every plan predicted).
Variants considered: the absolute inside-margin rule alone; a measured-depth guard (2 mm); an infeasibility fallback (2 s); absolute + guard + fallback; absolute + fallback; commitment fixes for rounding-level flips (dropped: 2 of 15 flips discrete).
Decision: `slack_gate_inside: absolute` and `medium_max_infeasible_s: 2.0` the defaults; the guard a switch, off (user decisions 2026-11-08 / 2026-11-09).
Reason: with both, F2's contacts 4 -> 0 and the step locks 19 -> 0, reached 639 -> 634 of 700 with no cell significant; the guard removed every contact too but held 18 runs for good.
Trade-offs / regressions: the gate still trusts the plan inside a margin (the ratchet's cause is E2's); B5 is no longer the frozen B5 (comparability log, provisional).
Keep old variant as baseline? `slack_gate_inside: increment`, `medium_max_infeasible_s: -1` reproduce the frozen B5 (A5: frame by frame on three cells); the golden keeps the frozen configuration.
Follow-up: E2 (tracking-aware prediction: the ratchet's cause, the left swing); 5B (the medium planner's sensitivity); E5 (Unity door cells, re-freeze).
References: [e1.md](experiments/execution-fixes/e1.md); spec docs/superpowers/specs/2026-11-08-e1-gate-robustness-design.md; ADR 0017.

## 2026-11-01 - Priorities after Phase 5A: a MuJoCo campaign plant, then execution fixes, before 5B/5C and perception

Phase: after 5A
Component: roadmap order; simulation test bed
Problem / hypothesis: campaign A kept the 3D clearance shortfall with F2 (execution: Phase 4B-C's decomposition); live Unity campaigns on the fanless host are slow, drift with heat and are not reproducible; the product goal is a ROS-independent MPC + medium-horizon framework with lidar perception.
Variants considered: the previous order (5B, 5C, then Phase 6 with the execution fixes; perception unscheduled behind MoveIt's Octomap fault); Isaac Sim / Lab as the test bed (needs an RTX GPU); Gazebo, Drake, PyBullet, Newton; MuJoCo.
Decision: finish 5A (campaign B on Unity), then a MuJoCo campaign plant (in-process, headless, generated from site V2, ideal and realistic modes, lidar model, verification suite), execution fixes, 5B, 5C, perception (lidar distance field in the known world plus perceived obstacles), then Phase 6 (user decisions 2026-11-01).
Reason: every later phase needs fast reproducible campaigns; the execution fixes need a plant that reproduces delay and tracking errors on demand; perception enlarges the uncertainty the margins must absorb, so execution comes first.
Trade-offs / regressions: B5 is re-frozen after the execution fixes; MuJoCo results are a separate profile; Unity stays the live end-to-end check (and the renderer later).
Keep old variant as baseline? the frozen B5 and F2 tags.
Follow-up: the MuJoCo plant gets its own spec (brainstorming first); the Isaac test bed stays a later plan on the user's PC.
References: "Priorities after Phase 5A and the simulation test bed" above; [phase5a.md](experiments/medium-horizon/phase5a.md) "Campaign A".

## 2026-11-01 - Phase 5A: the medium layer at 2.5 Hz on the MacBook Air (rate profiles), after campaign A's first attempt

Phase: 5A
Component: `mobile_manipulator_medium` (planner, `medium.yaml`, `medium_5hz.yaml`, bench), `navigation.launch.py` (B5's `medium_stale_s`), `tools/medium_bench.py`, `tools/run_nav_scenario.py`, `tools/demo.py`; spec Section 12
Problem / hypothesis: campaign A's first attempt (stopped by the user after 22 runs) failed at the 1.05 m doors and the gate: F2 waited in front of them behind a feasible comfort plan while one pose seed a cycle, cut by the cap, was dropped. Live the medium cycles got about half the bench's compute once the fanless host was hot (free-space median 16 -> 33 ms).
Variants considered: selection fixes alone (seeds resume, widen and hold first while waiting, a moving plan wins): 5/7 cells reach at the cool host's compute (an iteration budget of 26 per cycle), 1/7 at the hot host's (15); cheaper iterations at 5 Hz (4 joints / 8 segments, 4 segments, 0.25 s collision samples, both): best 7/7 at both budgets but with executed slack plans and three side switches when hot, and a coarser plan; 2.5 Hz with a 0.28 s cap (the same 70 % of a core).
Decision: medium.yaml at 2.5 Hz with a 0.28 s cap for this host; medium_5hz.yaml keeps 5 Hz with 0.14 s for a faster host (the user's PC); B5's medium_stale_s = period + cap + 0.16 s (0.5 s at 5 Hz, 0.84 s at 2.5 Hz) from the profile; the medium p99 criteria at 75 % of the period; runs record the profile (user decision 2026-11-01).
Reason: 2.5 Hz with the full problem is the only option clean at both the cool and the hot host's compute on the closed-loop bench (7/7, gate passes at the hot budget); a faster host keeps the design rate without coarsening the plan.
Trade-offs / regressions: plans react every 0.4 s instead of 0.2 s (draggables, route changes); spec criteria amended (Section 12), recorded per profile; results of different profiles or hosts are not pooled.
Keep old variant as baseline? medium_5hz.yaml is the 5 Hz profile; the cheaper-iteration variants are measured in phase5a.md.
Follow-up: gate_right_swing's side switch closed with side_hysteresis 0.5 (the gate passes at both budgets and on the wall clock); a short live check (door_105, gate_right_swing, room_r4, store_room) before campaign A again.
References: [phase5a.md](experiments/medium-horizon/phase5a.md) "Campaign A, first attempt"; spec Section 12.

## 2026-10-31 - Phase 5A: the closed-loop gate and the conflict-aware comfort pull (Task 12)

Phase: 5A
Component: `mobile_manipulator_medium` (closed_loop, problem, `medium.yaml`), `tools/medium_bench.py gate`
Problem / hypothesis: the kinematic gate (all 7 cells reach the goal, no executed plan with collision slack, medium p99 <= 150 ms, no swing-side switch after the first choice) failed on gate_right_swing: the six-joint comfort plan's pan drifted past the side label on the approach, then swung right at the gate.
Variants considered: no tuning (the earlier, wrongly counted pass); stronger plain comfort (resists the swing at the gate too); a conflict-aware pull at 0.5 / 2 / 5.
Decision: weights.comfort_free 5.0, released from 1.5 m before a conflict of the comfort pose on the route (user decision to tune; the criteria unchanged).
Reason: the gate passes; door_then_beam's clearance rises to 0.046 m (>= the campaigns' 0.045 m); B5 alone on the same plant reaches 4 of 7.
Trade-offs / regressions: room_r4 and store_room change sides between their doors (not gated); gate_right_swing takes the left swing it was not designed for.
Keep old variant as baseline? comfort_free 0 is the earlier behaviour.
Follow-up: campaign A (Task 13) checks the sides and clearance live.
References: [phase5a.md](experiments/medium-horizon/phase5a.md) "Closed-loop kinematic bench and gate".

## 2026-10-30 - Phase 5A: medium torque limits at 60 % of the rated efforts; the panel may tilt

Phase: 5A
Component: `medium.yaml` `torque_limits_nm`
Problem / hypothesis: the Task 2 limits (1.10 x the driving poses' largest static torque) kept the medium layer to the qualified poses' neighbourhood and made `level_extension` and the low-beam states infeasible starts; the Unity arm drives hold the URDF efforts.
Variants considered: the Task 2 limits; a fraction of the URDF efforts; a panel tilt bound.
Decision: 60 % of the URDF efforts (96, 54, 24, 18, 12 N m), 40 % left for dynamic loads; no tilt bound (user decisions 2026-10-30).
Reason: every qualified pose, the hold-only extension included, is within them; the planner may use the arm's real strength.
Trade-offs / regressions: plans may hold heavier static loads than any qualified driving pose (closed-loop and live checks in Tasks 12-14).
Keep old variant as baseline? the old limits are recorded in phase5a.md.
Follow-up: Task 12 measures the torques the closed loop reaches.
References: [phase5a.md](experiments/medium-horizon/phase5a.md) "Fold pose and torque limits".

## 2026-10-29 - Phase 5A: formulation 1b, a continuous whole-body medium plan above B5

Phase: 5A
Component: `mobile_manipulator_medium` (new), B5's `reference_source: medium`, `/wholebody_mpc/route`, `MediumPlan`
Problem / hypothesis: B5's 2 s horizon cannot align with a door, choose a swing side, fold under a beam or sequence close sections; a medium layer with an 8 s horizon can, if B5 keeps command ownership and safety.
Variants considered: blending a finite list of qualified poses (1a); continuous base SE(2) and arm joints with poses only as seeds and a weak comfort term (1b); Frenet against Cartesian coordinates; references as a lateral offset on the Nav2 route against B5 following the medium path by arc length.
Decision: 1b in Cartesian x, y, yaw; B5 announces its route with a `route_id`, follows the medium plan by arc length (heading, speed, posture) and falls back to the frozen B5 per cycle; the medium layer only publishes a reference (user decision 2026-10-29).
Reason: 1a would make the arm a scheduled mode switch (accepted decision 1); Frenet is singular at the 90° corners before the crooked doors, and projections there are ambiguous.
Trade-offs / regressions: the only discrete element left is the multi-start over homotopy classes (swing side, lowered), which needs hysteresis.
Keep old variant as baseline? yes: `reference_source: nav2` is the frozen B5 (golden test).
Follow-up: 5B (F1, F3, F4 optional on the same variables), 5C (movers).
References: [ADR 0015](adr/0015-medium-horizon-layer.md); [Phase 5A spec](superpowers/specs/2026-10-29-phase5a-medium-horizon-design.md).

## 2026-10-29 - Phase 5A: F4 (B-spline) optional; base friction feedforward first

Phase: 5A
Component: baseline matrix (F4); Unity base drives (`-bff`)
Problem / hypothesis: F4's scope was open since 2026-09-28; the base's start-from-rest deadband (0.0375 m/s, 0.07 rad/s) changes every slow approach the medium layer would plan, and fixing it later would change every baseline after F2 is tuned.
Variants considered: F4 core or optional; the friction feedforward in Phase 6 (as listed) or as the first 5A task.
Decision: F4 optional, decided at 5B (5A's basis keeps knots and degree general); the breakaway friction feedforward is Task 1 of 5A, on by default, so F2 is developed and tuned on the final base actuation (user decisions 2026-10-29).
Reason: the campaign data give F4 little at the local layer (the arm stream is already smooth, see the F4 brief); a base that starts every small command gives the medium layer's slow plans a plant that executes them.
Trade-offs / regressions: every baseline behaves differently with the feedforward on (comparability log 2026-10-29); campaign B compares F2 with it against campaign 2 without it.
Keep old variant as baseline? `--no-base-friction-feedforward` gives the earlier base.
Follow-up: the final baseline run with one base setting for every baseline.
References: [phase5a.md](experiments/medium-horizon/phase5a.md) "Base friction feedforward".

## 2026-11-02 - Phase 5A: campaign B passes and F2 is frozen

Phase: 5A
Component: F2 (`medium.yaml`, the 2.5 Hz profile), B5 in `reference_source: medium`
Problem / hypothesis: spec 7.2, no regression on campaign 2's exit set: at least 30/34 successes, no new failure mode, no more contacts than campaign 2's one.
Variants considered: none (the frozen configuration of campaign A's fixes).
Decision: campaign B passes (33/34, no contact); the store_room wedge in door S's throat is covered by campaign A's store_room ruling, the clearance at the tight passages is accepted, the side count stays a whole-run note; F2 frozen at the local tag `f2-frozen-2026-11-02` (user rulings 2026-11-02).
Reason: the only failure has campaign A's mechanism (the panel inside the margin, no plan from that state, a forward-only base); the clearance shortfall is the known execution layer, now exposed at every passage F2 threads at the margin.
Trade-offs / regressions: 7 of 34 runs below 0.045 m (campaign 2's shared runs: 1); the stopping worker at 0.025 m against 0.06 m (5C).
Keep old variant as baseline? B5 stays frozen at `b5-frozen-2026-10-24`.
Follow-up: the MuJoCo campaign plant, then the execution work (roadmap "Priorities after Phase 5A"); 5B, 5C.
References: [phase5a.md](experiments/medium-horizon/phase5a.md) "Campaign B"; [ADR 0015](adr/0015-medium-horizon-layer.md).

## 2026-11-05 - MuJoCo plant: the F2 + B5 closed loop is chaotic at rounding level

Phase: MuJoCo campaign plant (spec 1, plan Task 4, CP1)
Component: `mobile_manipulator_campaign` (equivalence tests), `mobile_manipulator_medium` (closed loop), B5, F2
Problem / hypothesis: the MuJoCo plant in ideal mode was to reproduce the kinematic bench's closed loop "trajectory for
trajectory" (spec Section 8, E1). Five of the seven campaign A cells diverged by up to 1 m from a first difference of
about 1e-9, although both plants integrate the same commands to within 1e-12 m. Hypothesis: the closed loop itself
amplifies rounding-sized differences.
Variants considered: the kinematic bench against itself with the start yaw moved by 1e-15 rad; an ensemble of eight
such runs (+-1..4 x 1e-15 rad) per cell.
Decision: (user, 2026-11-05) E1 = an open-loop replay gate (each cell's recorded B5 commands through both plants: base
within 1e-6 m, joints 1e-9 rad, executed commands and at-rest flags identical) plus the closed-loop run ending in a
status the rounding ensemble reaches; time and deviation reported against the ensemble. Every campaign seed also
perturbs the start pose (about +-1 mm, +-1 mrad placement noise) so replicas are real samples. Results of F2 and B5 are
reported as distributions over perturbed runs, and tuning or fixes are judged on those distributions, never on a single
run.
Reason: the loop is deterministic but threshold-driven (F2 seed choice, 15 % homotopy and 0.5 side hysteresis, the
give-way rule, budget cuts, QP active sets, B5 holds and fallbacks): between decisions differences shrink, near a
threshold a rounding-sized difference flips the decision and the runs follow different plans from then on. No plant can
match trajectories; a real robot or Unity (sensor noise, timing jitter) takes such branches in every run.
Benchmark scenario(s): campaign A's seven cells, recorded routes, 2.5 Hz profile, iteration budget 30, kinematic plant.
Metrics before: single deterministic bench runs (Phase 5A gate: 7/7 reach; door_then_beam 33.7 s).
Metrics after: with the start yaw moved by 1e-15 rad: door_then_beam up to 2.09 m apart and 33.7 s vs 54.8 s;
low_beam_123 up to 3.4 m, store_room up to 1.5 m, room_r4 0.29 m; in store_room and low_beam_123 some perturbed runs
time out (120 s) where the unperturbed run succeeds; gate_right_swing stays within 1 mm. Open loop the MuJoCo and
kinematic plants agree within 1.4e-12 m on every cell; closed loop each MuJoCo run lies inside its cell's ensemble.
Trade-offs / regressions: single-run results so far (bench gates, three Unity runs per cell) are one sample each and
overstate certainty; campaign A's store_room 2/3 and the side switches are probably this branching made visible by
Unity's noise. Ensembles cost more runs (affordable on the MuJoCo plant).
Keep old variant as baseline? n/a (a finding about the evaluation)
Follow-up: failure rates per cell over 20+ perturbed runs in the plant's campaign replicas (plan Task 11); the
cross-simulator gate R compares distributions, not single outcomes (CP4); a robustness item in the execution fixes
(Priorities, step 3).
References: docs/superpowers/specs/2026-11-05-mujoco-plant-design.md Section 8; test_equivalence.cpp (Equivalence,
OpenLoop, DISABLED_KinematicBenchAgainstItselfPerturbed).

## 2026-11-07 - MuJoCo plant gate R passes with a planner finding; gate L's Jaccard threshold 0.8

Context: the plant's campaign replicas (plan Task 11, R as amended 2026-11-06: the ranking F2 >= B5 per cell on
perturbed ensembles, every difference from Unity investigated). The ranking held in every cell but gate_right_swing
(F2 17/20 < B5 20/20: left starts fail 3 of 4, not significant against Unity). The first investigation was wrong in
substance (two reviews; CP4 re-opened the same day): store_room's B5 failures (0/20, Unity 4/5) are the wheel-contact
base's inward sideslip into the door, on every route tested (0/35, including Unity's successful routes), which B5 does
not model; room_r4's Unity failures are B5 stalls set off by Unity's base response; worker_stops_in_lane is the route
source; the rest metrics, routes or open (replicas_notes.md). Gate L's self-hit Jaccard threshold (provisional 0.7) passed a 3 cm
lidar-mount error; Unity's own noise floor is 0.79.
Variants considered: R blocked until F2's gate deadlock is fixed; L kept at 0.7.
Decision: R passes with the plant as is: the sideslip is the test bed's skid-steer behaviour, documented as a
simulator difference; B5's sideslip blindness, the gate's lock at the margin, the gate cell's left starts and the
door slack go to the execution fixes (Priorities, step 3). L's threshold is 0.8. V signed off (user decisions, CP4
2026-11-07, re-ruled after the corrected investigation).
Reason: the plant is the test bed (CP3); a gripping skid-steer sideslips in turns, and a planner that fails on it has
an execution problem the plant exists to expose. How much sideslip is realistic stays the accepted effective-track
deviation's open question. 0.8 sits above the noise floor and below the recorded 0.87-0.89.
Trade-offs / regressions: none for the plant; the execution fixes gain three ensemble-measured targets.
Keep old variant as baseline? n/a
Follow-up: Task 12 (timings P, visual check V, ADR 0016, acceptance tag, CP5).
References: docs/experiments/mujoco-plant/replicas.md, replicas_notes.md, lidar.md; .superpowers ledger (CP4).

## 2026-11-07 - MuJoCo campaign plant accepted

Context: the plant of the 2026-11-01 priorities (step 2), spec 2026-11-05 with the 2026-11-06 amendment.
Decision: accepted at CP5 (user): G, E, C (amended, with accepted deviations), L, R (with findings) and P pass, V
signed off (acceptance.md); tag `mujoco-plant-accepted-2026-11-07` (local); ADR 0016.
Reason: campaigns of a thousand runs in hours on the fanless host, reproducible and replayable, with delay and
tracking errors on demand for the execution fixes.
Trade-offs / regressions: routes are recorded until the route planner (spec 2); no collision monitor or costmap in the
loop; the realistic base's turning (effective track 4.7x) and sideslip are model choices without a hardware reference.
Keep old variant as baseline? Unity stays the live end-to-end check and the source of the recorded baselines.
Follow-up: the execution fixes (Priorities step 3) on the plant: tracking-aware B5 (sideslip, lag, delay), the slack
gate's lock at a margin, F2's left starts at gate_right_swing, early stall detection for campaigns; then specs 2-4.
References: docs/experiments/mujoco-plant/acceptance.md; docs/adr/0016-mujoco-campaign-plant.md.

## 2026-11-07 - The MuJoCo plant carries the final thesis tables and the live end-to-end check; Unity renders the demos

Context: the plant is accepted (ADR 0016); it runs thousands of reproducible, perturbed runs (1045 in 2.3 h), where
Unity gives one run at real time. Gate R showed that Unity's 3-4 runs a cell cannot resolve rates such as a 15 %
failure or separate a route effect from a base effect.
Variants considered: Unity for the final tables with the plant for development (the previous plan); the plant for
both.
Decision: the plant is the source of the final thesis tables and, through the ROS bridge (spec 3, now required), the
live end-to-end check (the real Nav2, MoveIt and collision monitor driving the plant; RViz click-to-goal); Unity
becomes the renderer and live-demo client (spec 4). The final baseline run runs every baseline on the plant: B1-B4
(Nav2 and MoveIt) through the bridge, B5 and F2 in process (the ROS-free framework, as the plant runs them now);
Unity's frozen recordings become the cross-check (user decisions 2026-11-07).
Reason: ensembles give rates with uncertainty and bit-identical reproduction; the chaotic F2+B5 loop makes single runs
weak evidence.
Trade-offs / regressions: the tables depend on the plant's model choices (the effective track 4.7x, sideslip, grip,
the 10 Hz arm): stated as threats to validity, backed by gates L and R, and the final run repeats its key comparisons
under the bracketing variants (planar base, contact_mu 0.4 / 0.8) so the planner ranking is shown not to hinge on one
model. B1-B4 must be the real Nav2 and MoveIt (through the bridge), not re-implementations. Two execution paths in one
table need equivalence: every baseline gets equivalent routes (spec 2's planner validated against Nav2's on the same
cells, or B5/F2 fed the same Nav2 routes), and the timing and safety layers that differ (fixed solve latency and no
collision monitor in process; ROS timing through the bridge) are stated; a few B5 cells run once through the bridge as
well, to measure that the path itself does not change the result. When specs 3 and 4 move
the live stack's physics and sensors from Unity to the plant, an ADR records the ownership change and AGENTS.md
follows.
Keep old variant as baseline? Unity's recorded baselines (tag baselines-2026-10-13) stay as the cross-simulator check.
Follow-up: spec 3 required before the final baseline run (for B1-B4 and the live check); the comparability log gets an entry when the final run
switches simulator.
References: docs/adr/0016-mujoco-campaign-plant.md; docs/experiments/mujoco-plant/replicas.md.

# 12. Immediate next development order

1. Complete and qualify Phase 1 Nav2 navigation with the fixed arm and current footprint.
2. Preserve detailed compute/logging hooks while doing so.
3. Add MoveIt arm baseline and 3D collision checking.
4. Implement dynamic footprint paper baseline including the panel projection (done 2026-10-04, B4).
5. Build the simplest correct local whole-body linearized QP MPC (done 2026-10-13, B5).
6. Qualify MPC computation before adding medium horizon (next: Phase 4B; it also settles the open rate and margin decisions).
7. Add reduced-task-space medium horizon with compact parameterization, beginning with piecewise Bézier and comparing MINCO (piecewise Bézier done 2026-11-02, F2, Phase 5A; MINCO and dense at 5B, after the order in "Priorities after Phase 5A").
   Execution fixes before 5B: E1 done (2026-11-11), E2 done (2026-11-14), E3 closed on a no-go at CP1 (2026-11-18: no learned tracking margin; the rerun on irregular passages done at the campaign revision, 2026-12-10: the no-go holds).
8. Add conditional computation and staged collision refinement after full hierarchy works deterministically.
9. Run Phase 6 solver/concurrency/real-time optimization and ablation.
10. Use the resulting benchmark history as direct material for the thesis computational-evaluation chapter.
