# ADR 0024: The ROS stack runs on the MuJoCo plant through a ROS 2 bridge

Date: 2026-12-09. Status: accepted (design approved by the user, 2026-12-09). Design:
[spec 3 design](../superpowers/specs/2026-12-09-mujoco-ros2-bridge-design.md); plan:
[spec 3 plan](../superpowers/plans/2026-12-09-mujoco-ros2-bridge.md); record:
[spec 3 results](../experiments/spec3/results.md). Builds on [ADR 0016](0016-mujoco-campaign-plant.md) (the plant) and
[ADR 0020](0020-plant-viewer-renderer-mode.md) (Unity as its renderer).

## Context

The project's first split ([AGENTS.md](../../AGENTS.md)) had ROS 2 own navigation, planning and control, and Unity own
physics, simulated sensors and rendering. Since 2026-11-07 the MuJoCo plant carries the final thesis tables (roadmap
decision log): the final baseline run runs every baseline on the plant. B1-B4 must be the real Nav2, MoveIt and
collision monitor, not re-implementations, so they need the plant behind ROS. Unity's recorded B1-B4 runs cannot be
reused: another simulator, site V1, other compute.

## Options considered

- **A: one bridge process owns the plant and runs the arm's controller manager inside its physics loop.** The JTC
  stays in step with physics at any real-time factor, with no transport between it and the arm. Chosen (user,
  2026-12-09).
- **B: separate processes, as with Unity** (`ros2_control_node` with a plugin talking to the bridge). Rejected: the
  controller manager runs on its own timer apart from physics, the arm sees transport delay and jitter, and the JTC's
  rate drifts against physics when the real-time factor changes.
- **An off-the-shelf MuJoCo-ROS package on the model.** Rejected: it bypasses the plant's base model, arm servo, lidar
  model, movers and ground truth; B1-B4 must run on the same plant as B5 and F2.
- **Unity stays the ROS stack's simulator.** Rejected by the decision of 2026-11-07.

## Decision

A plant bridge mode for the ROS stack (`mobile_manipulator_plant_ros`):

- **MuJoCo** owns physics, the simulated lidar (each scan cast at once, user ruling 2026-12-09), the movers and the
  ground truth (contacts, clearances), on sim time. The bridge (`plant_bridge`) steps it and publishes Unity's
  contracts: `/clock`, `/odom` and `odom -> base_footprint`, `/joint_states`, `/livox/lidar`, `/scenario/movers`;
  `/cmd_vel` drives the base.
- **The arm's ros2_control** runs inside the bridge: its controller manager is stepped by the physics loop on sim time,
  `MujocoArmSystem` hands the real JTC's commands to the plant's arm servo.
- **ROS 2** owns navigation, planning and control as before: B1-B4 (Nav2, MoveIt, the collision monitor) unchanged.
  The ROS-free framework (F2, B5) also runs as a ROS node on the bridge (`framework_node`), as a functional proof
  only: its numbers come from the in-process stack.
- **Unity** renders: the plant viewer (ADR 0020) is the demo. Unity's own ROS simulator path (ROS-TCP-Endpoint,
  `UnityArmSystem`, the runner's `--sim unity`) stays in the repository, unchanged and unmaintained.

## Consequences

- The final baseline run runs B1-B4 through the bridge (`tools/run_nav_scenario.py --sim plant`) and F2/B5 in
  process, on one plant, the same cells and seeds, ground truth from MuJoCo for both.
- On the plant a contact does not stop a run; it is counted, as in the in-process runs (Unity's runner cancelled the
  drive at the first contact).
- One run per plant stack. Several stacks side by side need more than a ROS domain each: the runner's stop patterns
  and its /tmp files are container-wide, and containers on one network discover each other unless each stack's
  discovery is kept local (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` with its own domain, or an isolated network). The
  stack kept up at 3x real time for B1 on the Mac; above 1x the wall-clock budgets inside Nav2 and MoveIt (planning
  times, transform tolerances, bond timeouts) shrink in sim time, so whether 2-3x changes outcomes is checked before the
  final run uses it.
- The bridge's ground truth covers the stack's whole life (Nav2's start and the teardown included); it records when the
  first contact and the smallest clearance happened, so the final run can keep to the task's window.
- Differences from Unity are recorded, not fixed (the plant need not match Unity): B3/B4 stall at the 1.05 m door B,
  where the first drive ends 5 cm off the door's centre line and the 0.05 m stop zone meets 0.02 m lidar noise.
- The verified topic, frame, clock, QoS and joint-order contracts now hold across the plant/ROS boundary; the bridge's
  tests and smoke checks pin them.

## Revisit when

- the final run's hardware is known (stacks side by side, the real-time factor);
- a real robot or Isaac Sim replaces the plant behind the same contracts;
- Unity's ROS path is needed again (E5's Unity check is decided when the results chapter is planned).
