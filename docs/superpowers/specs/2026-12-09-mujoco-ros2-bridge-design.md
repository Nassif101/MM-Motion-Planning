# Spec 3: the MuJoCo ROS 2 bridge (design)

Date: 2026-12-09. Status: draft for the user's approval. Branch: `spec3-ros-bridge` (off main 8ca7932d).
Context: [roadmap](../../roadmap.md) (the plant's specs; the decision of 2026-11-07 "The MuJoCo plant carries the
final thesis tables"); [ADR 0016](../../adr/0016-mujoco-campaign-plant.md) (the plant);
[ADR 0020](../../adr/0020-plant-viewer-renderer-mode.md) (Unity as the plant's renderer);
[the plant design](2026-11-05-mujoco-plant-design.md).

## 1. Intent

Spec 3 has two jobs.

1. **Set up the old baselines B1-B4 on the plant.** The real Nav2, MoveIt and collision monitor drive the MuJoCo
   plant through a ROS 2 bridge, so the final baseline run can produce B1-B4's numbers on the same plant as B5 and F2.
   Unity's recorded B1-B4 runs cannot be reused: they ran on another simulator, on site V1, on other compute.
2. **Show that the main pipeline (F2 + B5) runs as a ROS stack** against the plant. This is a functional proof only.

Why now: the roadmap requires spec 3 before the campaign revision and the final baseline run (user decision
2026-11-07). B1-B4 matter for the thesis tables and statistics only; nobody needs to watch them. The user said to
keep spec 3 simple, because it does not change the thesis much (2026-12-09).

## 2. Goals, non-goals, anti-goals

**Goals**
- A bridge node that runs the plant on sim time and gives the ROS stack the same topics, frames and QoS that Unity
  gave it.
- The arm through ros2_control: the real JTC and controller manager drive the plant's arm.
- A runner that starts B1-B4 on a plant cell, records the run, and writes a summary with the same measures as the
  in-process runs. It must be ready for the final baseline run, but in spec 3 it runs once per cell.
- B1, B2, B3 and B4 each work on the plant: one run on each of a few cells.
- A ROS node that runs the same framework code as the in-process session (F2, B5, router, perception, worker policy,
  stop check), and a few cells where it runs beside an in-process run of the same cell and seed.
- The records: an ADR for the ownership change, AGENTS.md, the roadmap, the runbook.

**Non-goals (user rulings 2026-12-09)**
- No ensembles, seed counts or statistics. The final baseline run, on better hardware, produces the data.
- No running several stacks side by side. The runner takes a ROS domain as a setting so this stays possible later.
- No ROS demo. The Unity viewer stays the demo of the main pipeline. The RViz click-to-goal demo is dropped.
- F2 and B5 numbers never come from the ROS path. They come from the in-process C++ stack.
- No changes to B1-B4's frozen settings and no fixes to their known faults (RPP's rotate deadlock, MoveIt's Octomap).
- No Unity viewer connection to the bridge.
- B1-B4 on the plant do not have to behave as they did in Unity. Unity has no B1-B4 runs on site V2 to compare with.

**Anti-goals (a failure even if it works)**
- Any change to the in-process results. The reference logs stay EQUAL, and the campaign suites stay green.
- A re-implementation of Nav2 or MoveIt behaviour anywhere.
- A second robot model: the bridge runs the plant with the same robot profile and mode as the in-process runs.
- Machinery beyond what a functional check and the final run need.

## 3. Constraints

- AGENTS.md: ROS 2 Jazzy, Nav2 and MoveIt run in the Linux container. The verified topic, frame, clock, QoS and
  joint-order contracts are preserved. No host paths in tracked files.
- Runtime nodes and ROS package code in C++; tools and launch files in Python.
- Supported hosts: the Mac (arm64, development) and the user's Windows PC (amd64, the final run). Nothing
  architecture-specific in the bridge.
- The plant's model choices are fixed (ADR 0016). The bridge uses `robots/mobile_manipulator/profile.yaml`, realistic
  mode, the site model and `scenarios_site_v2.yaml`: the same files the in-process session reads. The one exception
  is the lidar's scan mode (5.1).
- The fanless Mac: runs at a real-time factor of 1 or below, never alongside Unity Play or other timed work.
- Process: TDD on the feature branch, one commit per fix, one review per task, merge and push on the user's word.

## 4. Approaches considered

**The bridge's core (user chose A, 2026-12-09).**
- **A. One bridge process owns the plant and runs the controller manager inside its physics loop.** The arm loop
  stays exactly in step with physics at any real-time factor, with no transport between the JTC and the arm. This is
  the pattern Gazebo's ros2_control integration uses.
- B. Separate processes, as with Unity: `ros2_control_node` loads a plugin that talks to the bridge over a channel,
  as `UnityArmSystem` talks to Unity over TCP. Rejected: the controller manager then runs on its own timer apart from
  physics, the arm sees transport delay and jitter, and the JTC's rate drifts against physics when the real-time
  factor changes.
- An off-the-shelf MuJoCo-ROS package on our model. Rejected: it bypasses the plant's base model, arm servo, lidar
  model, movers and ground-truth scoring. B1-B4 must run on the same plant as B5 and F2.

**Scope (user chose one spec in slices, 2026-12-09).** One design, built in slices with a checkpoint after each.
Rejected: the bridge alone now, with the runner and B1-B4 in the campaign revision, which already carries E5's B5
re-freeze.

**Which B5 runs through ROS (user chose the framework itself, 2026-12-09).** The same session code behind a ROS
plant interface, so any difference comes from the ROS path alone. Rejected: today's `wholebody_mpc_node` and
`medium_horizon_node`, which lack 5B's fixes, perception, the worker policy and the back-off, so a difference would
mix the path with the code gap.

**Runs (user ruling, 2026-12-09).** Functional checks only, one run per cell. Rejected: running B1-B4 ensembles in
spec 3.

## 5. Design

### 5.1 The bridge node

One C++ node (new package; the name is the builder's) owns one `mobile_manipulator_plant::Plant`.

- **One run per process.** The bridge loads the scenario at start-up: the cell from `scenarios_site_v2.yaml`, its
  start pose, the arm's start joints, the seed, the lidar pattern. Sim time starts at 0. There is no reset service:
  the runner starts a fresh stack for every run.
- **Loop.** Physics steps 2 ms at a time. The loop is paced to a real-time factor (a parameter, default 1.0), and the
  bridge records how far sim time falls behind wall time and each step's wall time.
- **Publishes**, with Unity's names, frames, rates and QoS (reliable, depth 10, as the C++ ROS-TCP endpoint
  publishes; the ROS-side subscribers use sensor-data QoS, which accepts it):
  - `/clock` (`rosgraph_msgs/Clock`). Unity published at 50 Hz. *My call:* 100 Hz, a parameter, so Nav2's 20 Hz
    timers fire every 50 ms instead of on an uneven 20 ms grid.
  - `/odom` (`nav_msgs/Odometry`) and the `odom -> base_footprint` transform, 50 Hz (Unity's
    `GroundTruthBaseTfPublisher`).
  - `/joint_states`: the ten joints (four wheels, six arm joints) in Unity's order, 50 Hz (Unity's
    `MobileManipulatorJointStatePublisher`). The controller manager's broadcaster keeps its local topic, as with
    Unity.
  - `/livox/lidar` (`sensor_msgs/PointCloud2`) in `livox_frame`, 10 Hz, from the plant's lidar model (its points are
    already in the lidar frame). Unity's field layout and its 20,000 points per scan, with rays that hit nothing
    written as zeros, as Unity writes them, stamped at the scan's cast time.
  - **The scan mode (user ruling 2026-12-09):** the bridge casts each scan at once (the plant's `instant` mode, as
    Unity's sensor did), not the profile's `sweep`. An instant scan equals a perfectly corrected sweep, so Nav2's
    input is as clean as the corrected scans F2/B5's perception uses in process, and the tables compare planning, not
    sensing. This is the bridge's one deliberate difference from the in-process profile; the tables state it.
    Rejected: the raw sweep with a per-point time field, which a stock Nav2 would not correct, so B1-B4 would carry a
    sensing handicap that F2/B5 do not (up to about 3 cm while driving at 0.3 m/s and 8 cm at 2 m range while turning
    at 0.4 rad/s).
  - `/scenario/movers` (`geometry_msgs/PoseArray`, `map` frame, box centres sorted by name, 20 Hz): the movers' true
    positions, Unity's existing contract (`ScenarioMoverPublisher`). The navigate task scores mover clearance from it,
    and the framework node's given condition reads it (5.4).
- **Subscribes** to `/cmd_vel` (`geometry_msgs/Twist`), which becomes the plant's base command, stamped with the sim
  time of arrival. The plant's base model applies Unity's limiter, the command watchdog, lag, slip and breakaway, as
  in process.
- **Ground truth.** The bridge keeps the plant's contacts, substep contacts, smallest clearance and smallest
  self-clearance over the run, and writes them to a file in the run directory when it stops. The runner merges that
  file into the summary.
- **Unchanged:** `simulation.launch.py` keeps `robot_state_publisher` and the static `map -> odom` transform.

### 5.2 The arm through ros2_control

- The bridge embeds a `controller_manager::ControllerManager` that loads the same `controllers.yaml` (the
  `arm_controller` JTC and `arm_joint_state_broadcaster`). Every 20 ms of sim time (the JTC's 50 Hz) the bridge calls
  read, update and write in its own loop, on sim time. The controller manager's node is called `controller_manager`,
  so the existing spawners work.
- A hardware plugin, `MujocoArmSystem` (a `SystemInterface`), exports the six joints' position and velocity states
  and their position, velocity and acceleration commands (the interfaces `controllers.yaml` uses).
  - **read** copies the plant's measured arm state.
  - **write** hands the plant an `ArmTarget {q, v, a}`. That target goes through the profile's 30 ms arm command delay
    into the plant's arm servo (the PD plus gravity torques), exactly where the plant's own JTC model feeds the servo
    in process. In the bridge the plant's JTC model (`JtcSampler`) is not used.
- The plant gets one small new input for this target. The in-process paths do not change.
- The robot description gets a `plant` hardware choice next to Unity and mock, so the controller manager loads
  `MujocoArmSystem`.
- Before the controller manager runs (slice a), the plant's servo holds the arm at its start joints, as it already
  does until the first command.

### 5.3 The runner

- *My call:* a plant backend in `tools/run_nav_scenario.py` (`--sim plant`), not a new runner. The B1-B4 scenario
  logic stays as it is, so their settings stay exactly the frozen ones: Nav2 per scenario and controller, the
  footprint modes, the mission steps, `footprint_wait`, the ownership checks and the C++ scenario tasks. The backend
  replaces only the Unity steps (Play epochs, site setup, teleport, obstacle and mover placement, the contact poll,
  the arm diagnostics) with "start a fresh bridge stack for this cell" and the bridge's ground truth. The builder may
  factor the shared parts out if that is simpler.
- **Contacts.** *My call:* the plant's rule, as in `plant_campaign`: a contact does not cancel the drive; contacts
  are counted. Unity's runner cancelled at the first contact; that rule stays for `--sim unity`. Reason: the tables
  put B1-B4 next to in-process B5 and F2, so the outcome must be scored the same way.
- **Summary.** The measures shared with the in-process runs use `plant_campaign`'s keys (`reached`, `time_s`,
  `plant_contacts`, `plant_substep_contacts`, `plant_min_clearance_m`, `plant_min_self_clearance_m`, `seed`, `cell`,
  `host`, `site_checksum`, the robot profile), plus the bridge's achieved real-time factor and largest lag, and the
  controller server's missed loops (the Unity runner already reads those from the launch log).
- **Settings for later:** the seed and the ROS domain are runner arguments. Spec 3 uses one seed and one domain.
- **Routes.** *My call:* no route comparison in spec 3. The planner's equivalence is already shown: spec 2's
  container test (`mobile_manipulator_routing_nav2_check`, `test_planner_equivalence`) matches the port against the
  installed `nav2_smac_planner` 1.3.13 within 1e-4 m on the scenario requests. Which routes each baseline gets in the
  tables (footprints, map layers) is the campaign revision's question. The runner keeps Nav2's global plan for each
  run so that question can be answered from the final run.

### 5.4 The framework's ROS node

- The session's direct calls to the MuJoCo plant (`plant_->`, 41 places, most through `plant()`: scans, movers,
  ground truth, state) go behind one plant interface with two implementations:
  - in-process MuJoCo: today's behaviour, byte for byte;
  - ROS: the state from `/odom` and `/joint_states` (and the JTC's controller state for the arm reference, as
    `medium_horizon_node` reads it), scans from `/livox/lidar` (each an instant scan, taken as one batch at its
    stamp; in process the session gets sweep scans, so the perceived cross-check cell differs there by design), the
    movers from `/scenario/movers` (given condition).
    It has no ground truth; the bridge records that.
- A C++ node hosts the session with the ROS implementation. It takes the cell at start-up, as `plant_campaign` does,
  and runs the cell's goals. It sends `/cmd_vel` directly, with no collision monitor, because the in-process stack has
  none and runs its own stop check. It sends the arm stream on `/arm_controller/joint_trajectory` in the format
  `wholebody_mpc_node` uses.
- **Timing.** *My call:* the session keeps its modelled solve latencies, as in process. The medium plan is solved
  inline in the stepper, and while it solves, B5 does not cycle. So the bridge runs these checks at a low real-time
  factor (default 0.05 for this node; a 0.28 s solve, the Mac's cap, then costs 14 ms of sim time, under one 20 ms B5
  cycle). The node records each solve's cost in sim time and any B5 cycle it missed. A 44 s cell takes about 15 min.
  This keeps the session's code unchanged. Moving the solve to a thread, or locking the bridge's clock to the node,
  would change the stepper or add a sync mode, for a functional check that does not need real-time speed.
- **Cross-check:** 2-3 cells (*my call:* `v2_open_yard_nav`, `v2_door_105_nav`, `v2_worker_crossing_nav`), the given
  condition on all and the perceived condition on one, one run each, beside an in-process run with the same cell and
  seed. Pass: the same outcome, no contact. Time and smallest clearance are reported side by side. Runs are not
  expected to be identical; differences are explained.

### 5.5 Records

- **ADR 0024:** the live ROS stack's physics and sensors move from Unity to the plant through the bridge. Unity
  keeps the plant viewer (ADR 0020) as the demo. *My call:* Unity's own ROS path (the endpoint, `UnityArmSystem`, the
  Unity runner backend) stays in the repository unchanged and unmaintained, with no new features.
- **AGENTS.md** follows the ADR.
- **Roadmap:** the spec 3 outcome, the decision log (the 2026-12-09 rulings: functional checks only, the demo via the
  Unity viewer, the RViz click-to-goal demo dropped), and a comparability-log row (B1-B4 move to the plant).
- **Runbook:** a section in `docs/running-the-stack.md` for the stack on the plant.
- Problems and decisions are recorded in a results file for spec 3, as for every phase.

### 5.6 Notes for the final run (not built here)

- The slow real-time factor of 5.4 applies only to the framework node's functional checks. The final run takes F2
  and B5 from the in-process stack, where the plant waits for each solve and the solve latency is modelled, so the
  machine's speed does not enter their results.
- B1-B4 run through the bridge at a real-time factor of 1, where Nav2 and MoveIt compute in real time. A faster
  machine helps: fewer missed controller loops. Each run records the bridge's lag and the missed loops, so a run where
  the stack fell behind is visible; if a machine shows misses, the final run lowers the real-time factor.
- Several stacks side by side (a PC or a cluster node) need one ROS domain each (a runner argument), DDS kept on the
  local host, and no more stacks than the cores can carry without missed loops. A cluster without Docker needs the
  container image converted (for example to Apptainer). These belong to the final run's planning.

## 6. Slices and checkpoints

Each slice ends at a checkpoint where the user sees the results before the next one starts.

- **(a) Bridge + B1.** The bridge (5.1) without the controller manager; the arm held. B1 (DWB) on
  `v2_open_yard_nav` (expected: reached), then `v2_door_130_nav` (expected: no plan, the carry pose does not fit the
  door). Pass: the TF chain is complete; both lifecycle managers report active; `check_cmd_vel_ownership` finds the
  collision monitor; each run ends as expected; the stack keeps up at a real-time factor of 1 (lag and missed loops
  recorded).
- **(b) Runner + B1/B2.** The runner backend (5.3). B1 and B2 (MPPI) on `v2_open_yard_nav`, `v2_chicane_nav`,
  `v2_worker_crossing_nav` (expected: reached) and `v2_door_130_nav` (expected: no plan), one run each.
- **(c) Arm + B3/B4.** The controller manager and `MujocoArmSystem` (5.2). B3 (MoveIt reconfiguration, footprint
  profiles) and B4 (`--footprint-mode dynamic`) both on `v2_door_105_mission`, as the scenario file assigns the
  `_mission` versions to B3 and B4. Both reconfigure the arm through MoveIt and the JTC on the plant. MoveIt gets the
  known scene boxes, as in its frozen settings.
- **(c2) The framework's ROS node** (5.4) and its cross-check cells.
- **(d) Records** (5.5).

Pass rule for B1-B4: the outcome the scenario expects (`docs/experiments/site-v2/plan-expectations.yaml` and the
scenario file's expected outcomes): reached with no contact where it expects a reach, no plan where it expects none.
Every cell starts in the carry pose, as in the scenario file. A failure that comes from a known baseline fault (for
example RPP's rotate deadlock) is explained, not fixed.

## 7. Testing

- Unit tests: the conversions (scan to PointCloud2 in Unity's layout, odometry, the ten joints' order); the hardware
  plugin's read and write against a stand-in plant; the plant's new arm-target input.
- Container smoke tests: the topics, rates and frames are present; the TF chain is complete; the controllers become
  active.
- The in-process stack: the reference logs EQUAL (`tools/plant/check_reference_logs.py`) after every change to the
  plant or the session; the campaign and plant suites green.
- Known traps: stop orphaned `control_description` processes before mock tests; `touch` host-edited files in the
  container before builds; build packages one at a time on the Mac.

## 8. Left to the builder

Package and node names; how the hardware plugin reaches the bridge's plant in the same process; how the runner's
backend is factored; the ground-truth file's format; how the framework node is told its cell; test structure; the
exact message details copied from Unity's publishers (field layout, covariances, stamps).
