# Spec 3: the MuJoCo ROS 2 bridge — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Run B1-B4 (the real Nav2, MoveIt and collision monitor) on the MuJoCo plant through a ROS 2 bridge, checked
to work with one run per cell, and show that F2 + B5 run as a ROS stack against the plant.

**Architecture:** One C++ bridge process owns the plant, steps it on sim time, publishes Unity's topics and embeds the
controller manager in its physics loop (a `MujocoArmSystem` plugin hands the JTC's commands to the plant's arm servo).
The existing scenario runner gets a plant backend. The session's plant goes behind an interface so a ROS
implementation can drive the same framework code from a node.

**Tech Stack:** ROS 2 Jazzy (rclcpp, ros2_control, Nav2, MoveIt 2), MuJoCo (`mujoco_vendor`), C++17, Python 3 tools.

**Spec:** [docs/superpowers/specs/2026-12-09-mujoco-ros2-bridge-design.md](../specs/2026-12-09-mujoco-ros2-bridge-design.md)
(approved 2026-12-09). Read it with this plan.

## Global Constraints

- Branch `spec3-ros-bridge`; TDD; one commit per fix; merge and push only on the user's word.
- Runtime nodes and ROS package code in C++17; tools and launch files in Python. No host-absolute paths; LF endings.
- Container commands: `C "<cmd>"` means
  `docker exec mm-motion-planning-ma-robot-sim-1 bash -lc "source /opt/ros/jazzy/setup.bash && cd /workspaces/mm-motion-planning/ros2_ws && <cmd>"`.
  Build one package at a time: `MAKEFLAGS=-j3 colcon build --executor sequential --packages-select PKG --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo`,
  check its exit status; `touch` host-edited files inside the container first; `pkill -f control_description` before
  mock or ros2_control tests.
- The in-process results do not change: after every task that touches `mobile_manipulator_plant` or
  `mobile_manipulator_campaign`, `python3 tools/plant/check_reference_logs.py --reference docs/experiments/phase5b/reference_logs.json --repeat 3 --out experiment_runs/spec3/refcheck_<task>`
  prints EQUAL for every log, and the touched package's suite is green.
- The bridge uses `robots/mobile_manipulator/profile.yaml`, realistic mode, `models/site_v2.xml` and
  `scenarios_site_v2.yaml`, with one exception: `profile.lidar.scan_mode = "instant"`.
- Unity's contracts, copied exactly (spec 5.1): `/clock` (`rosgraph_msgs/Clock`, 100 Hz, a parameter); `/odom`
  (`nav_msgs/Odometry`, `odom` -> `base_footprint`, diagonal covariance 1e-6) and that transform, 50 Hz; `/joint_states`
  (positions only, 50 Hz) in the order `front_left_wheel_joint, front_right_wheel_joint, rear_left_wheel_joint,
  rear_right_wheel_joint, shoulder_pan_joint, shoulder_lift_joint, elbow_joint, wrist_1_joint, wrist_2_joint,
  wrist_3_joint`; `/livox/lidar` (`PointCloud2`, `livox_frame`, 10 Hz, height 1, width = the scan's rays (20,000),
  fields `y`@0 `z`@4 `x`@8 `intensity`@12 FLOAT32 count 1, point_step 16, is_dense true, little-endian, rays without a
  hit all zeros, intensity 0); `/scenario/movers` (`geometry_msgs/PoseArray`, `map` frame, box centres sorted by name,
  z = height / 2, 20 Hz). Publishers: reliable, depth 10. Subscription: `/cmd_vel` (`geometry_msgs/Twist`).
- Functional checks only: one run per cell, seed 1. No ensembles.
- Run outputs under `experiment_runs/spec3/` (local); records in `docs/experiments/spec3/results.md`; reviews and
  prompts in `docs/reviews/spec3/` (git-ignored, never cited); the ledger in `.superpowers/sdd/2026-12-09-spec3/progress.md`.
- One Opus review per task, before any run set; fix its findings, then move on. Stop for the user at each checkpoint.
- The fanless Mac: `caffeinate -i` for run sets; no Unity Play during runs.

## Review Focus

1. **The stack falls behind real time** (scan casting plus Nav2 on a hot Mac): `/clock` must stay monotonic and the
   lag must be measured, not hidden. Test: Task 2, `Pacer.RecordsTheLagWhenWallTimeRunsAhead` and
   `Pacer.NeverReturnsBeforeItsWallTime`.
2. **`/cmd_vel` stops arriving** (Nav2 ends or dies): the plant's watchdog must stop the base, so the command keeps
   its receipt stamp and is never restamped per step. Test: Task 2, `BaseCommandLatch.KeepsTheReceiptStamp`.
3. **The runner kills the stack early** (a timeout, Ctrl-C): the ground-truth file must still be written. Test:
   Task 2, `TruthRecorder.WritesItsFileWhenDestroyedUnfinished`.
4. **The JTC is inactive or its commands are NaN** (before activation, after a spawner failure): the arm holds, it is
   never driven to NaN or zero. Test: Task 4, `MujocoArmSystem.NaNCommandsHoldTheLastTarget`.
5. **The bridge dies while the framework node waits for sim time:** the node must fail, not hang. Test: Task 6,
   `RosPlant.StepThrowsWhenTheClockStops`.

## Checkpoints

The design's slices (a) and (b) are one checkpoint here: the runner backend is built first because running B1 by hand
would repeat its steps.

| Checkpoint | Tasks | The user sees |
|---|---|---|
| 1. Bridge, B1/B2 | 1-3 | B1 and B2 on four cells through the runner |
| 2. Arm | 4 | B3 and B4 on `v2_door_105_mission` |
| 3. Framework node | 5-6 | F2 + B5 through ROS beside in-process runs |
| Records | 7 | ADR 0024, AGENTS.md, roadmap, runbook, results |

---

### Task 1: The package and its message conversions

**Files:**
- Create: `ros2_ws/src/mobile_manipulator_plant_ros/{package.xml,CMakeLists.txt}`
- Create: `ros2_ws/src/mobile_manipulator_plant_ros/include/mobile_manipulator_plant_ros/conversions.hpp`, `src/conversions.cpp`
- Test: `ros2_ws/src/mobile_manipulator_plant_ros/test/test_conversions.cpp`

**Interfaces:**
- Consumes: `mobile_manipulator_plant::{PlantState, PlantScan, Vec6, wheel_speeds}`.
- Produces (namespace `mobile_manipulator_plant_ros`, library target `plant_ros_conversions`, STATIC, PIC):
  - `extern const std::array<std::string, 10> kJointNames;`
  - `rosgraph_msgs::msg::Clock to_clock(double t);`
  - `nav_msgs::msg::Odometry to_odometry(const mobile_manipulator_plant::PlantState & s);`
  - `geometry_msgs::msg::TransformStamped to_base_transform(const mobile_manipulator_plant::PlantState & s);`
  - `class WheelOdometer { public: WheelOdometer(double effective_track_m, double wheel_radius_m); void advance(double v, double omega, double dt); std::array<double, 4> angles() const; };`
    (order FL, FR, RL, RR; the left wheels take `wheel_speeds`' first component)
  - `sensor_msgs::msg::JointState to_joint_state(double t, const std::array<double, 4> & wheels, const mobile_manipulator_plant::Vec6 & q);`
  - `sensor_msgs::msg::PointCloud2 to_point_cloud(const mobile_manipulator_plant::PlantScan & scan);` (stamp `scan.t_end`)
  - `struct MoverPose { std::string name; double x, y, z; };`
    `geometry_msgs::msg::PoseArray to_movers(double t, std::vector<MoverPose> movers);` (sorts by name)

- [ ] **Step 1: Write the failing tests**

```cpp
TEST(Conversions, OdometryIsTheBaseInTheOdomFrame)        // frame "odom", child "base_footprint", x/y/yaw, twist v, omega, cov[0]==1e-6
TEST(Conversions, JointStateHasUnitysTenJointsInOrder)    // names == kJointNames, 10 positions, wheels first, no velocity/effort
TEST(Conversions, WheelOdometerIntegratesTheSkidSteerSpeeds) // v=0.3, omega=0 for 1 s: all four angles == 0.3 / r; omega>0: right > left
TEST(Conversions, PointCloudHasUnitysXyziLayout)          // fields y@0 z@4 x@8 intensity@12, point_step 16, width == scan.rays, frame "livox_frame"
TEST(Conversions, PointCloudPutsEachPointInItsRaySlot)     // points on rays 3 and 7: slots 3, 7 hold them (read by field name); slot 0 all zeros
TEST(Conversions, AnEmptyScanIsAllZeros)                   // rays 20000, no points: width 20000, every byte 0 (Review Focus 5 of the scan)
TEST(Conversions, MoversAreSortedByNameInTheMapFrame)      // "w2","w1" -> w1 first; frame "map"; z kept
```

- [ ] **Step 2: Run to verify they fail** — `C "colcon build ... --packages-select mobile_manipulator_plant_ros"` fails (no sources) or the tests fail.
- [ ] **Step 3: Implement the conversions** in `conversions.cpp`; the package depends on `mobile_manipulator_plant`, `rclcpp`, `rosgraph_msgs`, `nav_msgs`, `sensor_msgs`, `geometry_msgs`, `tf2`, `ament_cmake_gtest`. Copy `CMAKE_CXX_STANDARD 17` and the export pattern from `mobile_manipulator_campaign/CMakeLists.txt`.
- [ ] **Step 4: Run the tests** — `C "source install/setup.bash && ./build/mobile_manipulator_plant_ros/test_conversions"`: all PASS.
- [ ] **Step 5: Commit** — `git add ros2_ws/src/mobile_manipulator_plant_ros && git commit -m "Spec 3 Task 1: the plant ROS package and Unity's message layouts"`

### Task 2: The bridge node (no controller manager yet)

**Files:**
- Modify: `ros2_ws/src/mobile_manipulator_plant/include/mobile_manipulator_plant/types.hpp` (`JointTarget`, `ArmReference::target`), `src/plant.cpp` (`realistic_substep`)
- Test: `ros2_ws/src/mobile_manipulator_plant/test/` (the plant's realistic-mode test file)
- Modify: `ros2_ws/src/mobile_manipulator_campaign/include/mobile_manipulator_campaign/closed_loop_case.hpp`, `src/closed_loop_case.cpp`, `src/session.cpp:514-520` (use `perturbed_start`)
- Create: `mobile_manipulator_plant_ros/include/mobile_manipulator_plant_ros/{bridge.hpp,pacer.hpp,truth_recorder.hpp}`, `src/{bridge.cpp,pacer.cpp,truth_recorder.cpp,plant_bridge_main.cpp}`, `launch/plant_stack.launch.py`
- Test: `mobile_manipulator_plant_ros/test/test_bridge_parts.cpp`

**Interfaces:**
- Produces (plant): `struct JointTarget { Vec6 q = Vec6::Zero(), v = Vec6::Zero(), a = Vec6::Zero(); };`
  `ArmReference` gains `std::optional<JointTarget> target;`. In realistic mode a set `target` is the servo's target
  (after the profile's arm command delay) and the reference (`q_ref_ = target->q`); the `JtcSampler` is not called.
  Ideal mode with a `target` throws `std::invalid_argument`. Every other path is unchanged.
- Produces (campaign): `mobile_manipulator_mpc::State perturbed_start(mobile_manipulator_mpc::State start, uint64_t seed, bool perturb, double nudge_rad);`
  (the arithmetic now in `Session::reset`, `kPerturbation` moved with it).
- Produces (plant_ros):
  - `class Pacer { public: Pacer(double real_time_factor, std::function<double()> wall_now, std::function<void(double)> sleep_until); void wait_for(double sim_t); double max_lag_s() const; double achieved_factor(double sim_t) const; };`
    (`wall_now` defaults to the steady clock in the node; the target wall time is `sim_t / real_time_factor`; lag = how
    far the wall clock is past the target when `wait_for` is called)
  - `class BaseCommandLatch { public: void receive(double v, double omega, double t_receipt); mobile_manipulator_plant::PlantCommand command() const; };`
    (before any receipt: stamp 0, v 0, omega 0)
  - `class TruthRecorder { public: TruthRecorder(std::string path, nlohmann::json header); void tick(const mobile_manipulator_plant::GroundTruth & g); void finish(long substep_contacts, nlohmann::json timing); ~TruthRecorder(); };`
    writes `plant_truth.json`: the header plus `plant_contacts` (ticks with at least one contact),
    `plant_substep_contacts`, `plant_min_clearance_m`, `plant_min_self_clearance_m` (null when infinite), and the
    timing (`real_time_factor`, `max_lag_s`, `sim_time_s`); the destructor writes it, with `"finished": false`, when
    `finish` was not called.
  - `struct BridgeConfig { std::string cell; uint64_t seed = 1; double real_time_factor = 1.0; double clock_hz = 100.0; std::string run_dir; bool arm_control = false; };`
    `class PlantBridge { public: PlantBridge(rclcpp::Node::SharedPtr node, BridgeConfig config); void run(); void stop(); };`
  - Executable `plant_bridge` (node name `plant_bridge`, parameters as in `BridgeConfig`, `use_sim_time` false).
  - `launch/plant_stack.launch.py` arguments `cell`, `seed:=1`, `real_time_factor:=1.0`, `run_dir`, `arm_control:=false`:
    starts `plant_bridge` and includes `mobile_manipulator_description/simulation.launch.py`.

- [ ] **Step 1: Write the failing plant test** `Plant.RealisticModeFollowsADirectJointTarget`: reset at `q0`; step
  0.5 s holding `ArmReference{.target = JointTarget{q1}}` (q1 = q0 + 0.1 rad on the shoulder lift): `state().q_ref == q1`
  after the first step and `|q - q1|_inf < 0.02` at 0.5 s. And `Plant.IdealModeRefusesAJointTarget` (throws).
- [ ] **Step 2: Run, see them fail; implement `JointTarget` and the branch in `realistic_substep`** (before the stream branch); **run** the plant suite: green.
- [ ] **Step 3: Extract `perturbed_start`**, use it in `Session::reset`; run the campaign suite and the reference-log check: EQUAL.
- [ ] **Step 4: Commit** — `"Spec 3 Task 2a: the plant takes a direct joint target; the session's start perturbation as a function"`
- [ ] **Step 5: Write the failing bridge-part tests** in `test_bridge_parts.cpp`:

```cpp
TEST(Pacer, NeverReturnsBeforeItsWallTime)          // rtf 0.5, fake clock at 0: wait_for(1.0) sleeps until 2.0
TEST(Pacer, RecordsTheLagWhenWallTimeRunsAhead)     // fake clock at 3.0, wait_for(1.0) at rtf 1: no sleep, max_lag_s == 2.0
TEST(BaseCommandLatch, KeepsTheReceiptStamp)        // receive(0.3, 0.1, 2.0); command() at any later time: stamp 2.0, v 0.3, omega 0.1
TEST(TruthRecorder, CountsContactTicksAndTheSmallestClearance) // 3 ticks, 2 with contacts, clearances 0.2, 0.05, 0.1 -> 2, 0.05
TEST(TruthRecorder, WritesItsFileWhenDestroyedUnfinished)      // scope ends without finish(): file exists, "finished": false
```

- [ ] **Step 6: Implement `Pacer`, `BaseCommandLatch`, `TruthRecorder`; run the tests: PASS.**
- [ ] **Step 7: Implement `PlantBridge`.** Start-up: `make_case(cell, "")`, `scenario_setup(case.bench->scene(), cell)`,
  `perturbed_start(case.start, seed, true, 0.0)`; load the profile, set `lidar.scan_mode = "instant"`, construct
  `mobile_manipulator_plant::Plant` (realistic), `reset(setup, start pose, start joints, seed)`, `enable_lidar()`.
  Loop, every 2 ms step: `plant.step(latch.command() with arm.target = the current target, 0.002)`; the current target
  is the start joints until Task 4. `/clock` every `1/clock_hz`; every 20 ms: `/odom`, the transform, `/joint_states`
  (the wheel odometer advanced every step with the measured v, omega), `truth.tick(plant.ground_truth())`; every 50 ms:
  `/scenario/movers` (z from the scenario's mover sizes); every queued `plant.scan()`: `/livox/lidar`;
  `pacer.wait_for(t)`. On stop (SIGINT, rclcpp shutdown): `truth.finish(...)`.
- [ ] **Step 8: Container smoke** — `C "ros2 launch mobile_manipulator_plant_ros plant_stack.launch.py cell:=v2_open_yard_nav run_dir:=/tmp/spec3_smoke"`, then in another `C`: `ros2 topic hz /clock` ≈ 100, `/odom` ≈ 50, `/joint_states` ≈ 50, `/livox/lidar` ≈ 10, `/scenario/movers` ≈ 20; `ros2 run tf2_ros tf2_echo map base_footprint` prints the cell's start; `ros2 topic echo --once /livox/lidar --field width` prints 20000. Stop with Ctrl-C: `/tmp/spec3_smoke/plant_truth.json` has `"finished": true`.
- [ ] **Step 9: Commit** — `"Spec 3 Task 2b: the bridge node and the plant stack launch"`

### Task 3: The runner's plant backend; checkpoint 1 (B1, B2)

**Files:**
- Create: `tools/plant_stack.py`
- Modify: `tools/run_nav_scenario.py` (`build_parser`, `_run_scenario`, `main`)
- Test: `tools/test_plant_stack.py` (pytest)
- Create: `docs/experiments/spec3/results.md`

**Interfaces:**
- Consumes: `plant_stack.launch.py` (Task 2), `plant_truth.json` keys (Task 2).
- Produces: `class PlantStack: __init__(self, runner, run_dir, cell, seed, real_time_factor, arm_control); start(self); stop(self); truth(self) -> dict`;
  runner options `--sim {unity,plant}` (default unity), `--seed N` (default 1), `--real-time-factor F` (default 1.0),
  `--domain N` (sets `ROS_DOMAIN_ID` for the stack and every `runner.ros`/`runner.start` call; default unset).

- [ ] **Step 1: Write the failing tests** (`tools/test_plant_stack.py`, a fake runner recording commands):
  `test_start_launches_the_plant_stack_with_the_cell_and_seed`, `test_truth_merges_the_shared_keys` (from a written
  `plant_truth.json`: `plant_contacts`, `plant_substep_contacts`, `plant_min_clearance_m`, `plant_min_self_clearance_m`,
  `real_time_factor`, `max_lag_s`), `test_plant_refuses_new_epoch_and_wholebody` (`--sim plant` with `--new-epoch` or
  `--controller wholebody`, or a site other than `construction_site_v2`, exits with a message).
- [ ] **Step 2: Run them, see them fail** — `python3 -m pytest tools/test_plant_stack.py -q`.
- [ ] **Step 3: Implement `PlantStack` and the backend.** With `--sim plant`, `_run_scenario` skips
  `scenario_obstacle_clear`, the qualified-pose restore, `scenario_place` and the obstacle and mover placement (the
  bridge loads them) and starts the `PlantStack` there instead; runs the navigate and mission tasks with
  `runner.ros(script, timeout=..., check=False)` in place of `run_watching_contacts` (no cancel at contact,
  `contact_cancel_s` None); skips the Unity arm recording; replaces `scenario_contacts`/`scenario_movers` with
  `stack.truth()`; stops the stack after the bag (which keeps `/plan`, Nav2's global plan, as for Unity runs). The summary adds `"sim": "plant"`, `seed`, the truth keys, and
  `reached` (the task's success) and `time_s` (the task's time to goal) from `task.json`. Run names end in `-plant`.
  Unity behaviour with `--sim unity` is unchanged.
- [ ] **Step 4: Run the tests: PASS.** Commit — `"Spec 3 Task 3: the runner's plant backend"`
- [ ] **Step 5: Review** (one Opus review of Tasks 1-3); fix its findings, one commit each.
- [ ] **Step 6: Run B1 on two cells** — `caffeinate -i python3 tools/run_nav_scenario.py --site construction_site_v2 --sim plant --controller dwb v2_open_yard_nav v2_door_130_nav`.
  Expected: `v2_open_yard_nav` reached, `plant_contacts` 0; `v2_door_130_nav` no plan (error 208, path 0 m, as Unity
  recorded); both: the lifecycle and ownership checks pass, `real_time_factor` ≥ 0.95 (a lower one is investigated
  before going on), the controller server's missed loops recorded.
- [ ] **Step 7: Run B1 and B2 on the four cells** — `--controller dwb` and `--controller mppi` on `v2_open_yard_nav v2_chicane_nav v2_worker_crossing_nav v2_door_130_nav`. Expected: as `docs/experiments/site-v2/plan-expectations.yaml` says for `carry` (reached, reached, reached, no plan). A failure from a known baseline fault is explained, not fixed.
- [ ] **Step 8: Record** in `results.md` (a table per run: cell, baseline, outcome, expected, time, smallest clearance, contacts, achieved factor, missed loops; problems and decisions) and commit — `"Spec 3 checkpoint 1: B1 and B2 on the plant"`. **Stop for the user.**

### Task 4: The arm through ros2_control; checkpoint 2 (B3, B4)

**Files:**
- Create: `mobile_manipulator_plant_ros/include/mobile_manipulator_plant_ros/arm_link.hpp`, `src/arm_link.cpp`, `src/mujoco_arm_system.cpp`, `mujoco_arm_plugin.xml`
- Modify: `mobile_manipulator_plant_ros/src/bridge.cpp` (the embedded controller manager), `CMakeLists.txt`, `package.xml`
- Modify: `ros2_ws/src/mobile_manipulator_control/launch/arm_control.launch.py` (`plant_hardware`), `launch/plant_stack.launch.py` (includes it when `arm_control:=true`), `tools/plant_stack.py` (arm control on by default)
- Test: `mobile_manipulator_plant_ros/test/test_mujoco_arm_system.cpp`

**Interfaces:**
- Produces (shared library `mujoco_arm_system`, linked by `plant_bridge` and loaded by pluginlib, so both see one link):
  - `struct ArmLinkState { std::array<double, 6> q{}, qd{}; };`
    `struct ArmLinkTarget { std::array<double, 6> q{}, v{}, a{}; };`
    `struct ArmLink { std::function<ArmLinkState()> read; std::function<void(const ArmLinkTarget &)> write; };`
    `ArmLink & arm_link();` (set by the bridge before its controller manager loads hardware)
  - Plugin `mobile_manipulator_plant_ros/MujocoArmSystem` (`hardware_interface::SystemInterface`): the six joints of
    `controllers.yaml` with state interfaces position, velocity and command interfaces position, velocity,
    acceleration; follow `UnityArmSystem`'s `on_init` signature and interface handling.
- `arm_control.launch.py` gains `plant_hardware:=false|true`. True: the hardware plugin is `MujocoArmSystem`; no
  `ros2_control_node` and no `arm_recovery_supervisor` (the bridge hosts the controller manager); `control_description`
  and the spawners as before. `use_mock_hardware` is unchanged.
- The bridge (`arm_control` true): before creating the controller manager it sets `arm_link()` to read the plant's
  measured arm (`state().q`, `state().qd`) and to set the current target; it creates
  `controller_manager::ControllerManager(executor, "controller_manager", "", options)` with `use_sim_time` true,
  `mobile_manipulator_control/config/controllers.yaml` as parameters and the remap `robot_description:=/arm/robot_description`
  (as `arm_control.launch.py` gives `ros2_control_node`); spins the executor on its own thread; every 20 ms of sim time
  calls `read`, `update`, `write` with `rclcpp::Time(t, RCL_ROS_TIME)` and a 20 ms period.

- [ ] **Step 1: Write the failing plugin tests** (direct instantiation with a `HardwareInfo` parsed from a
  `<ros2_control>` snippet of the six joints, `arm_link()` set to fakes):

```cpp
TEST(MujocoArmSystem, ReadCopiesThePlantsArmState)        // fake read q = {0.1..0.6}: state interfaces equal it
TEST(MujocoArmSystem, ActivationHoldsTheCurrentPose)       // after on_activate, position commands == read q, v = a = 0
TEST(MujocoArmSystem, WriteHandsTheJtcCommandToThePlant)   // commands q, v, a set: fake write receives them exactly
TEST(MujocoArmSystem, NaNCommandsHoldTheLastTarget)        // NaN commands: write passes the last finite target (Review Focus 4)
TEST(MujocoArmSystem, RejectsAJointWithoutTheJtcsInterfaces) // a joint lacking acceleration: on_init returns ERROR
```

- [ ] **Step 2: Run, see them fail; implement `arm_link` and `MujocoArmSystem`; run: PASS.** Commit — `"Spec 3 Task 4a: the MuJoCo arm hardware plugin"`
- [ ] **Step 3: Embed the controller manager in the bridge; add `plant_hardware` to `arm_control.launch.py` and `arm_control` to `plant_stack.launch.py`.**
- [ ] **Step 4: Container smoke** — `plant_stack.launch.py cell:=v2_open_yard_nav arm_control:=true run_dir:=/tmp/spec3_arm`:
  `ros2 control list_controllers` shows `arm_controller` and `arm_joint_state_broadcaster` active; publishing a 2 s
  trajectory on `/arm_controller/joint_trajectory` (shoulder lift +0.1 rad) moves `/joint_states`' shoulder lift by
  0.1 ± 0.02 rad; the arm holds still without one. Commit — `"Spec 3 Task 4b: the controller manager inside the bridge"`
- [ ] **Step 5: Review** (one Opus review of Task 4); fix its findings.
- [ ] **Step 6: Run B3 and B4** — `--sim plant` on `v2_door_105_mission` with the default footprint mode (B3, profiles) and with `--footprint-mode dynamic` (B4). Expected: both reconfigure through MoveIt and the JTC on the plant and pass the door as the scenario expects; MoveIt reports the known scene boxes loaded. Rerun B1 on `v2_open_yard_nav` once with arm control on: still reached, no contact.
- [ ] **Step 7: Record** in `results.md`; commit — `"Spec 3 checkpoint 2: B3 and B4 on the plant"`. **Stop for the user.**

### Task 5: The session's plant behind an interface

**Files:**
- Create: `ros2_ws/src/mobile_manipulator_campaign/include/mobile_manipulator_campaign/session_plant.hpp`
- Create: `include/mobile_manipulator_campaign/campaign_args.hpp`, `src/campaign_args.cpp`
- Modify: `include/mobile_manipulator_campaign/mujoco_plant.hpp`, `src/mujoco_plant.cpp`, `include/mobile_manipulator_campaign/session.hpp`, `src/session.cpp`, `src/plant_campaign.cpp`, `CMakeLists.txt`
- Test: `mobile_manipulator_campaign/test/test_session_plant.cpp`

**Interfaces:**
- Produces: `class SessionPlant : public mobile_manipulator_mpc::ClosedLoopPlant`, with pure virtuals for every call the
  session makes on its plant today, each with the signature it has now on `MujocoPlant` or `mobile_manipulator_plant::Plant`:
  `configure_arm_path`, `reset`, `set_feed_movers`, `set_movers_yield`, `enable_lidar`, `set_perception_feed`,
  `true_state`, `truth`, `run_min_self_clearance_m`, `substep_contacts`, `scan`, `profile`, `mover_positions`,
  `mover_status`, `reserved_positions`, `move_body`, `last_step_wall_s`, and `std::string site_checksum() const`
  (the text `session.cpp` now reads from the model). `MujocoPlant` derives from it and forwards to its `Plant`.
- `SessionConfig::plant_factory`: `std::function<std::unique_ptr<SessionPlant>(const mobile_manipulator_plant::RobotProfile &, const std::string & site_mjcf, mobile_manipulator_plant::PlantMode)>`; empty: a `MujocoPlant`.
  The session holds `std::unique_ptr<SessionPlant>`; `Session::plant()` keeps returning `MujocoPlant &` and throws
  `std::logic_error` when the session runs another plant.
- `struct CampaignArgs { SessionConfig config; /* plant_campaign's other locals: scenario, bag, seed, out, routes, ... */ };`
  `CampaignArgs parse_campaign_args(int argc, char ** argv);` `int run_campaign(const CampaignArgs & args);`
  `plant_campaign`'s `main` becomes these two calls.

- [ ] **Step 1: Write the failing test** `SessionPlant.ASessionRunsOnAPlantFromItsFactory`: a factory returning a
  `MujocoPlant` that counts its `step` calls; `Session` with it on `v2_open_yard_nav` for 50 cycles: the count is 50 and
  the summary equals a default session's (same seed) byte for byte. And `CampaignArgs.ParsesPlantCampaignsOptions`
  (`--scenario X --mode realistic --routes lattice --stop-check --perception perceived --lidar --seed 3`: the fields set).
- [ ] **Step 2: Run, see them fail; implement the interface, the factory and `campaign_args`; run the campaign suite: green.**
- [ ] **Step 3: Reference logs** — the check prints EQUAL for every log; `plant_campaign --scenario v2_open_yard_nav --mode realistic --routes lattice --stop-check --seed 1 --out experiment_runs/spec3/t5_smoke` reaches as before.
- [ ] **Step 4: Commit** — `"Spec 3 Task 5: the session's plant behind an interface; plant_campaign's options as a function"`

### Task 6: The framework's ROS node; checkpoint 3 (cross-check)

**Files:**
- Create: `mobile_manipulator_plant_ros/include/mobile_manipulator_plant_ros/ros_plant.hpp`, `src/ros_plant.cpp`, `src/framework_node.cpp`
- Create: `tools/plant/ros_crosscheck.sh`, `tools/plant/compare_ros_crosscheck.py`
- Test: `mobile_manipulator_plant_ros/test/test_ros_plant.cpp`

**Interfaces:**
- Consumes: `SessionPlant`, `CampaignArgs`, `parse_campaign_args`, `run_campaign` (Task 5); the bridge's topics (Tasks 2, 4).
- Produces: `class RosPlant : public mobile_manipulator_campaign::SessionPlant { public: RosPlant(rclcpp::Node::SharedPtr node, mobile_manipulator_plant::RobotProfile profile, double wall_timeout_s = 10.0); struct Timing { long late_steps = 0; double max_late_s = 0.0; }; Timing timing() const; };`
  - `step(command, cycle, t, dt)`: publishes `/cmd_vel` (command's v, omega) and, when the arm path sends a stream, the
    stream on `/arm_controller/joint_trajectory` in `wholebody_mpc_node`'s format (from its own `ArmCommandPath`, as
    `MujocoPlant` builds it); then waits until `/clock` ≥ t + dt (throws `std::runtime_error` after `wall_timeout_s` of
    wall time without reaching it); counts a late step when `/clock` was already past t + dt on entry.
  - State from the latest `/odom` and `/joint_states`, `q_ref` from `/arm_controller/controller_state`'s reference;
    `true_state()` = that state (the profile has no state delays); `truth()` empty, `contacts()` 0,
    `true_min_clearance()` nullopt (the bridge records truth).
  - `scan()`: each `/livox/lidar` cloud as one `PlantScan` batch at its stamp (all-zero points dropped; the sensor pose
    from TF `map` -> `livox_frame` at the stamp; the robot state the latest), fed to the perception feed as
    `MujocoPlant` does.
  - Movers from `/scenario/movers` (names from the scenario's sorted mover names); `reserved_positions()` empty;
    `move_body` throws `std::logic_error("move_body: not available over ROS")`; `reset` waits for the first `/clock`,
    `/odom`, `/joint_states` and warns when the start differs from the session's by more than 0.01 m.
- Executable `framework_node`: takes `plant_campaign`'s options, sets `plant_factory` to a `RosPlant`, spins its node
  on a second thread, runs `run_campaign`, writes `ros_timing.json` (late steps, largest lateness) next to the summary.

- [ ] **Step 1: Write the failing tests** (one in-process node, fake publishers for `/clock`, `/odom`, `/joint_states`, `/livox/lidar`, `/scenario/movers`):

```cpp
TEST(RosPlant, StepPublishesTheCommandAndWaitsForSimTime) // step(t=1.0, dt=0.02): /cmd_vel seen; returns only after /clock 1.02
TEST(RosPlant, StateFollowsOdomAndJointStates)            // odom x=2,y=3,yaw=0.5, joints q: state() equals them
TEST(RosPlant, ScanBecomesOneBatchAtItsStamp)             // cloud with 3 points + zeros: one batch, 3 points, t == stamp
TEST(RosPlant, MoversComeFromScenarioMovers)              // PoseArray of 2: mover_positions() named and placed
TEST(RosPlant, StepThrowsWhenTheClockStops)               // no /clock: throws after wall_timeout_s (Review Focus 5)
TEST(RosPlant, MoveBodyIsRefused)                         // throws std::logic_error
```

- [ ] **Step 2: Run, see them fail; implement `RosPlant` and `framework_node`; run: PASS.** Commit — `"Spec 3 Task 6a: the framework's ROS node"`
- [ ] **Step 3: Write `ros_crosscheck.sh`** (per cell and condition: the plant stack with `real_time_factor:=0.05 arm_control:=true` and `framework_node` with the options below; then `plant_campaign` in process with the same options) and `compare_ros_crosscheck.py` (a markdown table: cell, condition, reached ROS / in process, time_s, smallest clearance from `plant_truth.json` / the in-process summary, contacts, late steps, largest lateness). Options: `--mode realistic --routes lattice --stop-check --seed 1`, plus `--perception perceived --lidar --scan-decimation 100` for the perceived run.
- [ ] **Step 4: Review** (one Opus review of Tasks 5-6); fix its findings.
- [ ] **Step 5: Run the cross-check** — given on `v2_open_yard_nav`, `v2_door_105_nav`, `v2_worker_crossing_nav`; perceived on `v2_open_yard_nav`. Expected: the same outcome in both paths, no contact; times and clearances side by side; late steps 0 or explained (a 0.28 s solve at 0.05 costs 14 ms of sim time); the perceived row's difference (instant scans over ROS, sweep in process) noted.
- [ ] **Step 6: Record** in `results.md`; commit — `"Spec 3 checkpoint 3: F2 + B5 through ROS"`. **Stop for the user.**

### Task 7: Records

**Files:**
- Create: `docs/adr/0024-live-ros-stack-on-the-plant.md`
- Modify: `AGENTS.md`, `docs/roadmap.md` (spec 3 outcome; decision log 2026-12-09: functional checks only, the demo via the Unity viewer, the RViz click-to-goal demo dropped, instant scans; comparability-log row: B1-B4 move to the plant, contacts no longer cancel a drive), `docs/running-the-stack.md` (a section "The ROS stack on the MuJoCo plant": the plant stack launch, the runner's `--sim plant`, the framework node, the known traps), `docs/experiments/spec3/results.md` (the problems and decisions table, final)

- [ ] **Step 1: Write ADR 0024** (context, options, decision, consequences, revisit) from the spec's section 4 and the checkpoint results: the live ROS stack's physics and sensors move from Unity to the plant; Unity keeps the plant viewer (ADR 0020) as the demo; Unity's own ROS path stays unchanged and unmaintained.
- [ ] **Step 2: Update AGENTS.md's ownership lines** to match the ADR (the plant owns physics and sensors for the ROS stack through the bridge; Unity renders).
- [ ] **Step 3: Update the roadmap and the runbook**; check every command in the runbook section once in the container.
- [ ] **Step 4: Commit** — `"Spec 3 records: ADR 0024, AGENTS.md, roadmap, runbook, results"`. Prepare the branch for the user's whole-branch reviewer; merge and push only on the user's word.
