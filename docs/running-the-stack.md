# Running the Unity and ROS 2 stack

This is the operator runbook for the current mobile-manipulator simulation. Unity runs natively on the host. ROS 2 Jazzy, ROS-TCP-Endpoint, rosbridge, ROS-MCP, and RViz run in the development container.

## Daily startup

Start Docker Desktop, open the repository in VS Code, and run **Dev Containers: Reopen in Container**. This is the normal workflow on both macOS Apple Silicon and Windows/WSL2.

### 1. Build and source the ROS workspace

In a container terminal:

```bash
cd "$ROS_WS"
cb --packages-skip-regex '^clearpath_generator_.*_tests$'
srcws
```

`cb` uses symlink install, the configured parallelism and build type, and the persistent `ccache`. The skip expression is harmless on a fresh checkout and also avoids stale Clearpath generator-test packages that may remain in an older workspace.

Run the build again after changing ROS package source or launch files. A new container terminal automatically sources an existing workspace install; use `srcws` in the current terminal immediately after rebuilding.

### 2. Start the Unity ROS-TCP endpoint

Keep this running in its own container terminal:

```bash
ros2 run mobile_manipulator_control unity_control_endpoint --ros-args \
  -p ROS_IP:=0.0.0.0 \
  -p ROS_TCP_PORT:=10000
```

After rebuilding the development image, the `ros-tcp-server` alias expands to this command. In an older container use the explicit command above. It listens on `0.0.0.0:10000`. The endpoint is the project's C++ implementation of the ROS-TCP-Connector v0.7.0 protocol ([results](experiments/cpp-endpoint/README.md)). The Unity project is already configured to connect to `127.0.0.1:10000` through Docker Desktop's forwarded port.

### 3. Start the ROS-side mobile-manipulator description

Keep this running in another container terminal:

```bash
ros2 launch mobile_manipulator_description simulation.launch.py
```

This launch intentionally accepts no launch arguments; `use_sim_time` is set to `true` inside the launch file.

This launch owns:

- the static `map -> odom` transform
- `robot_state_publisher` and the URDF-derived robot transforms
- simulation-time configuration for its ROS nodes

Unity owns `/clock`, `/joint_states`, `/odom`, `/livox/lidar`, and the dynamic `odom -> base_footprint` transform. Do not start another publisher for these same contracts.

### 4. Start rosbridge for ROS-MCP

Keep this running in another container terminal:

```bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml \
  address:=0.0.0.0 \
  port:=9090
```

The shorter `rosbridge` alias uses port `9090`; the expanded command above also makes the bind address explicit. Start it before opening or restarting a Codex session that needs the live ROS graph.

Do **not** run `ros-mcp --transport=stdio` manually during normal use. The agent MCP configuration starts that process inside the running `ma-robot-sim` container, and [`.mcp.json`](../.mcp.json) gives Claude Code the same server. ROS-MCP connects to rosbridge at `127.0.0.1:9090` by default.

When asking Codex to inspect ROS for the first time in a session, tell it to connect to `127.0.0.1:9090`, then have it confirm the ROS version and discover the live graph before issuing commands.

### 5. Open and run Unity on the host

Run this from a **host** terminal at the repository root, not from inside the container:

```bash
unity open ./motion-planning-sim --editor-version 6000.5.2f1 --args "-automated"
```

The explicit version prevents an accidental project upgrade. The project is pinned to Unity `6000.5.2f1`; the CLI selects the native host architecture automatically.

In the Editor, open `Assets/Scenes/ConstructionSiteV1.unity` and enter Play mode after `ros-tcp-server` is listening.

The same action can be driven from a host terminal after the Editor and Pipeline connection are ready:

```bash
unity status
unity command editor_play --project-path ./motion-planning-sim
```

Unity MCP is not used. Unity CLI communicates with the native Editor through the installed `com.unity.pipeline` package.

### 6. Start static-map global planning

After the description stack and Unity are publishing the complete `map -> odom -> base_footprint` TF chain, keep this running in another container terminal:

```bash
ros2 launch mobile_manipulator_navigation global_planning.launch.py
# Narrow-passage transport footprint instead of the default home profile:
ros2 launch mobile_manipulator_navigation global_planning.launch.py footprint_profile:=vertical_carry
```

Two global planners are available through the action's `planner_id`: `GridBased` (NavFn baseline) and `Lattice` (Smac State Lattice, footprint-aware). The read-only gate check queries both:

```bash
ros2 run mobile_manipulator_navigation gate_planning_check --label home
```

The footprint profile must match the arm pose actually held in Unity; the profiles are defined in `mobile_manipulator_navigation/config/footprint_profiles.yaml`. This launch loads the map exported from `ConstructionSiteV1`, publishes it on `/map`, creates the static global costmap, and exposes Nav2's path-computation actions. It starts only `map_server`, `planner_server`, and their lifecycle manager. It does not start AMCL, a controller server, or base command execution.

If the planner remains in activation while reporting a missing `map -> base_footprint` transform, confirm that step 3 is running and Unity is in Play mode. The map server can publish `/map` without robot TF, but the planner's global costmap cannot activate without the complete chain.

To regenerate the map after changing authoritative scene obstacles, run from a host terminal:

```bash
unity command export_nav2_map --project-path ./motion-planning-sim
unity command validate_nav2_map --project-path ./motion-planning-sim
```

Rebuild and source the ROS workspace afterward so the installed package receives the updated artifact. The complete export contract is in [`mobile_manipulator_navigation/docs/unity-map-export.md`](../ros2_ws/src/mobile_manipulator_navigation/docs/unity-map-export.md).

## Demo launcher

`tools/demo.py` replaces steps 2, 3 and 5 (Play) and the per-scenario launches with one host-side menu. It needs the Unity Editor open with the scene loaded, a built workspace, and `novnc` running in the container. From a host terminal at the repository root:

```bash
python3 tools/demo.py            # interactive menu
python3 tools/demo.py up         # endpoint, description/TF, Unity Play, arm control (skips what is up)
python3 tools/demo.py rviz       # RViz in noVNC with the demo layout
python3 tools/demo.py run constrained_reconfiguration_mission --footprint-mode dynamic
python3 tools/demo.py drive --controller rpp   # free drive: click "2D Goal Pose" in RViz
python3 tools/demo.py drive --controller wholebody   # free drive with B5, the whole-body MPC (no MoveIt)
python3 tools/demo.py drive --controller wholebody --posture-mode comfort_only --clearance-weight 20 --no-slowdown-zone
python3 tools/demo.py drive --controller wholebody --comfort-pose home --no-slack-gate   # the recorded B5's 2026-10-13 settings (the recorded B5 itself: tag baselines-2026-10-13)
python3 tools/demo.py arm vertical_carry       # in free drive (footprint mode profiles or dynamic; not under B5);
                                               # home or vertical_carry: carry is not qualified with MoveIt
python3 tools/demo.py results 5  # results table of the five newest runs
python3 tools/demo.py down       # stop everything and leave Play
```

RPP cannot start an in-place turn from rest, so a free-drive goal behind the robot or with a new heading aborts (docs/experiments/nav2-navigation, known limitation). For a demo, run `ros2 param set /controller_server FollowPath.max_angular_accel 1.6` after `drive`; it lasts until Nav2 restarts and does not change the baseline configuration. B5 does not need this workaround: the whole-body MPC turns in place from rest, so goals behind the robot or with a new heading work as they are.

`drive --controller wholebody` is free drive with B5 (ruling R28): it launches `navigation.launch.py controller:=wholebody references:=none mpc_rate_hz:=50` with no MoveIt, and the footprint mode is forced to `wholebody` (base-only costmap footprint). With no `scenario` the MPC avoids the map boxes only, so Unity-side scenario obstacles are not known to it. In B5 nothing protects the arm and panel against an obstacle outside that known world above 0.60 m: the collision monitor's stop and slowdown zones (and the costmap) see lidar points from 0.05 to 0.60 m only, so a box or beam placed in Unity entirely above 0.60 m (at panel height) is invisible to every layer. The MPC moves the base and the arm itself, so `arm` refuses while it runs; restart `drive` with another controller to reconfigure the arm with MoveIt. RViz cannot display the MPC's `wholebody_mpc/plan` message (`WholeBodyPlan`); the demo layout shows the plan's swept hull as the yellow "Collision monitor slowdown zone", next to the stop zone, the global plan and the costmaps.

**Dragging an obstacle at B5 (demo only).** In B5 free drive, `python3 tools/demo.py drag-box [--ahead 1.5]
[--bottom 1.0] [--size 0.4 0.4 0.4]` creates an orange box ahead of the robot and selects it in the Unity editor;
drag it in the Scene view. Unity publishes every such box (`DraggableObstacle`, `DraggableObstaclePublisher`) with
its ground-truth pose on `/demo/draggables` (`visualization_msgs/MarkerArray`, 20 Hz). The demo's B5 subscribes
(`navigation.launch.py draggables_topic:=/demo/draggables`, which `drive --controller wholebody` sets) and avoids the
boxes like known movers: predicted at constant velocity, dropped 1 s after the last sample, a tilted box as its
axis-aligned bounds. RViz shows them ("Dragged boxes (B5 demo)"). `drag-clear` removes them. Scenario runs never set
the topic. The MPC plans only while it has a goal: send one before dragging (a robot at rest without a goal does not
react).

`run` calls `tools/run_nav_scenario.py` for one run and prints the `tools/summarize_nav_runs.py` table; the run directory is in `experiment_runs/`. `drive` starts Nav2 (and MoveIt, unless the footprint mode is `static`) where the robot stands, with the arm pose it holds. The demo layout is `mobile_manipulator_navigation/rviz/demo.rviz`; the MoveIt planning-scene display is off by default because its floor covers the map, so enable it for missions. RViz logs a GLSL link error for `indexed_8bit_image` under the container's software renderer; the map and costmaps still render.

## Sites (V1 and V2)

Every scenario file names its site: `scenarios.yaml` is `construction_site` (V1, `ConstructionSiteV1`),
`scenarios_site_v2.yaml` is `construction_site_v2` (`ConstructionSiteV2`, [docs/experiments/site-v2](experiments/site-v2/README.md),
[ADR 0012](adr/0012-site-selection-and-box-proxies.md)). The `site` launch argument and node parameter
(`navigation`, `global_planning`, `manipulation` and MPC launches; default empty = the scenario's site, else
`construction_site`) select `maps/<site>.*` and the boxes. V1 commands run unchanged.

```bash
python3 tools/run_nav_scenario.py v2_open_yard_nav            # the runner opens the scenario's Unity scene itself
python3 tools/demo.py up --site construction_site_v2          # or: demo.py up v2_open_yard_nav
ros2 launch mobile_manipulator_navigation global_planning.launch.py site:=construction_site_v2
python3 tools/check_site_plans.py                             # plan-only check of the V2 set against plan-expectations.yaml
```

Unity commands (host terminal, `--project-path ./motion-planning-sim`):

```bash
unity command site_active --project-path ./motion-planning-sim                              # active scene path and Play state
unity command site_open --scene Assets/Scenes/ConstructionSiteV2.unity --project-path ./motion-planning-sim   # Edit mode only
unity command site_disturbances --enabled true --project-path ./motion-planning-sim         # Play only; Tier 2 pieces on or off
```

The runner and the demo call these themselves: they stop Play and open the scene when the scenario's site
differs from the open one, and switch the disturbances on for scenarios with `disturbances: true` (off again
at the end of the run). `scenario_spec <name>` prints `site`, `scene` and `disturbances`.

Rebuilding V2 (only after changing the kit spec or the layout). The meshes in `Assets/SiteKit/Meshes` are
committed, so Blender is needed only to change a piece. It must be Blender 5.2 LTS (pinned; the scripts check the
version).
`<blender>` is the Blender executable: `/Applications/Blender.app/Contents/MacOS/Blender` on macOS,
`C:\Program Files\Blender Foundation\Blender 5.2\blender.exe` on Windows.

```bash
# pytest is not part of the host Python: python3 -m pip install pytest (or use a virtual environment)
<blender> --background --factory-startup \
  --python tools/blender/site_kit/build_kit.py -- [--only PIECE_ID ...]
python3 -m pytest tools/site_kit                                                    # spec and overhead-height tests (needs pytest)
unity command site_kit_assets --project-path ./motion-planning-sim                # materials and physics materials, after a texture change
unity command build_construction_site_v2 --project-path ./motion-planning-sim       # build, save, validate
unity command validate_construction_site_v2 --project-path ./motion-planning-sim
unity command export_nav2_map --site construction_site_v2 --project-path ./motion-planning-sim
unity command export_planning_boxes --site construction_site_v2 --project-path ./motion-planning-sim
```

`build_kit.py` exports FBX files and preview PNGs (`docs/experiments/site-v2/kit-previews/`) and fails when a
mesh differs from `tools/site_kit/kit_v2.json` by more than 0.02 m. Rebuild and source the ROS workspace
afterward so the installed package receives the new maps and boxes. `export_nav2_map` and
`export_planning_boxes` without `--site` write V1.

## Navigation scenarios

Fixed benchmark scenarios live in `mobile_manipulator_navigation/config/scenarios.yaml`
and run from a **host** terminal at the repository root once the endpoint, the
description launch, and Unity are running ([ADR 0007](adr/0007-navigation-scenario-reset.md)):

```bash
python3 tools/run_nav_scenario.py --new-epoch                 # all V1 scenarios, fresh Play epoch
python3 tools/run_nav_scenario.py --new-epoch --site construction_site_v2   # all V2 scenarios
python3 tools/run_nav_scenario.py open_space narrow_gate_home # selected scenarios, current epoch
```

`--new-epoch` restarts the ROS-TCP endpoint, Play, and `arm_control.launch.py`. For every scenario the runner
restarts Nav2 with the scenario's footprint profile, moves the arm through home to the
scenario pose, teleports the stopped robot after checking the start is free, records a
rosbag, and writes `experiment_runs/<UTC time>-<scenario>/summary.json`. Add
`--record-lidar` to include `/livox/lidar` in the bag. `--global-obstacles` chooses which lidar obstacles reach the
global costmap: `persistent` (default) adds only obstacles seen for 2 s, so a passing worker stays a local obstacle
while a blockage changes the route; `live` adds every lidar obstacle with a 10 s decay (the default from 2026-09-30
to 2026-10-01); `static` (or `--static-global-costmap`) is the Phase 1 static-map baseline. Non-default modes add
`-liveglobal` or `-staticglobal` to the run name. `--controller rpp|dwb|mppi` selects
the local controller for `navigate_to_pose` scenarios (default `rpp`); those runs are named
`<UTC time>-<scenario>-<controller>` and their summaries add the controller server's
loop-rate misses and errors from the launch log.

A host sleep freezes the Docker VM and Unity, and afterwards the container clock jumps forward, so
wall-time checks misfire (an idle Mac sleeps and wakes in a five-minute maintenance cycle). On macOS
the runner holds off idle sleep with `caffeinate` while it runs, and every summary records
`host_woke_during_run`; `summarize_nav_runs.py` skips runs where it is true. Run long unattended
commands such as `colcon test` under `caffeinate -i` too.

## Navigation (Phase 1)

With Unity in Play, arm control active, and the arm held in the pose matching the
profile, start the full stack instead of `global_planning.launch.py`:

```bash
ros2 launch mobile_manipulator_navigation navigation.launch.py footprint_profile:=home
ros2 service call /lifecycle_manager_global_planning/is_active std_srvs/srv/Trigger
ros2 service call /lifecycle_manager_navigation/is_active std_srvs/srv/Trigger
ros2 run mobile_manipulator_navigation check_cmd_vel_ownership --expect collision_monitor
```

The container runs every ROS process on Cyclone DDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`,
[ADR 0008](adr/0008-ros-middleware-cyclone-dds.md)); do not start nodes with another middleware.

Both `is_active` calls must return `success=True` before sending a goal. A lifecycle reply
lost during DDS discovery can leave a manager waiting indefinitely, and a planner whose
costmap failed to activate still accepts goals and plans on an empty costmap, straight
through walls. If either call fails, stop the launch and start it again. The lifecycle
managers start 3 s after the nodes so that `/clock` and the static `map -> odom`
transform arrive first.

It adds the Livox robot filter, the controller server (local costmap and one local
controller: `controller:=rpp` Regulated Pure Pursuit, the default bring-up controller;
`controller:=dwb` DWB, baseline B1; `controller:=mppi` Nav2 MPPI, baseline B2; all from
`config/nav2_controllers.yaml`), velocity smoother, collision monitor, behavior server (Wait only), and the BT
navigator (`NavigateToPose` with the Lattice planner by default). The default behaviour
tree replans only when the path becomes invalid; `behavior_tree:=replan_1hz` selects the
original 1 Hz replanning tree. Limits follow the
navigation operating envelope; `/cmd_vel` is published only by the collision monitor
([ADR 0006](adr/0006-base-command-ownership.md)).

### Navigation telemetry

In Unity, the **Telemetry** button (top-right of the Game view) or the `T` key shows the
telemetry window and the path overlay (planned path, goal ring, executed trail). From a
host terminal: `unity command telemetry_window --visible true`. Use this compiled command,
not `unity command eval`, during runs: runtime C# compilation stalls the Editor and can
trip the arm feedback watchdog.

`navigation.launch.py` also starts `nav_telemetry`, which aggregates ROS-side navigation state
for the Unity telemetry window: `/mm/telemetry` (`std_msgs/String` JSON at 5 Hz, about 0.6 KB:
goal status, recoveries, distance and time remaining, path length and age, cross-track error,
collision-monitor action, filtered-lidar rate and gaps, recent events) and
`/mm/telemetry/path` (the global plan downsampled to 0.1 m, on change and every 5 s). Label a
manual run with `ros2 param set /nav_telemetry scenario <name>`; the scenario runner does this.

## MoveIt arm reconfiguration (Phase 2, B3)

With Unity in Play and `arm_control.launch.py` active, start MoveIt, the known planning scene
(exported static boxes, the optional scenario's boxes, raised floor, attached panel) and the
`ReconfigurePanel` action server ([ADR 0009](adr/0009-moveit-panel-reconfiguration-baseline.md)):

```bash
ros2 launch mobile_manipulator_manipulation manipulation.launch.py \
  initial_footprint_profile:=home scenario:=<optional scenarios.yaml entry>
# Reconfigure at standstill; the server checks the footprint profile and switches it:
ros2 run mobile_manipulator_manipulation reconfigure_panel --named vertical_carry --profile vertical_carry
ros2 run mobile_manipulator_navigation panel_pose --pose vertical_carry   # panel goal for a qualified pose
ros2 run mobile_manipulator_manipulation reconfigure_panel \
  --panel-pose -0.08 0.225 1.32 -1.5707963 1.5707963 0 \
  --position-tolerance 0.01 0.01 0.01 --orientation-tolerance 0.01 0.01 0.01 --profile vertical_carry
```

`initial_footprint_profile` must be the profile Nav2 was launched with. When Nav2 runs alongside,
launch it with `footprint_mode:=profiles` so the collision monitor's stop and slowdown zones
follow the switched profile. Mission scenarios (`task: mission`) do all of this through the
scenario runner:

```bash
python3 tools/run_nav_scenario.py narrow_gate_mission wide_gate_mission \
  constrained_reconfiguration_mission --new-epoch --controller rpp --runs 3
python3 tools/summarize_nav_runs.py experiment_runs/*mission*
```

Without Unity, `ros2 launch mobile_manipulator_moveit_config mock_stack.launch.py base_pose:="x,y,yaw"`
runs the arm on ros2_control mock hardware (wall time; start `manipulation.launch.py use_sim_time:=false`
and publish a stamped zero `/odom`). Never run the mock stack alongside Unity.
`ros2 run mobile_manipulator_manipulation transition_validity_check --from home --to vertical_carry`
checks the qualified straight transition against the loaded scene without moving anything.
`manipulation.launch.py scene_source:=octomap` (runner: `--scene-source octomap`) adds MoveIt's lidar
Octomap and withholds the scenario boxes; it is experimental and not usable for experiments yet
(see the experiment record). `octomap_box_check --scenario NAME` reports what the Octomap holds in
each scenario box.

## Dynamic footprint (Phase 3, B4)

`footprint_mode` selects the one owner of both costmap footprints and the collision monitor's
zone inputs (ADR 0010): `static` (no publisher; the launch `footprint_profile` stays; the default
for navigate and plan-only scenarios), `profiles` (`ReconfigurePanel` switches named profiles; B3
missions), `dynamic` (`dynamic_footprint_node` publishes the padded convex hull of base, arm and
panel from `/joint_states`; B4). `navigation.launch.py` and `global_planning.launch.py` take
`footprint_mode` and `footprint_model:=mesh|disc` (dynamic only); `manipulation.launch.py` takes
`footprint_mode:=profiles|dynamic`. Settings are in
`mobile_manipulator_navigation/config/dynamic_footprint.yaml`.

```bash
# Any scenario with the dynamic footprint (missions too):
python3 tools/run_nav_scenario.py wide_gate_mission --footprint-mode dynamic --controller rpp
# A static launch footprint other than the scenario's (footprint strategies):
python3 tools/run_nav_scenario.py narrow_gate_home_nav --footprint-profile base_only
# Is the graph's footprint owner the expected one?
ros2 run mobile_manipulator_navigation check_footprint_ownership --mode dynamic
# Footprint update cost of the mesh and disc models (no Unity needed):
ros2 run mobile_manipulator_navigation footprint_benchmark --evaluations 5000
```

The runner checks ownership after the launch, waits for the costmaps to use the strategy's
footprint (`footprint_wait`), cancels a drive at the first robot-environment contact, and stores
the node's timing and publish statistics in the run summary (`footprint_stats`). The summarizer
labels rows `[dyn]`, `[dyndisc]` or `[fp:<profile>]`. Results: `docs/experiments/dynamic-footprint`.

The mock-hardware tests can leave `control_description` running with a latched
`/arm/robot_description`; check `ps -eo args | grep [c]ontrol_description` and stop it before a
Unity arm control launch or another mock test.

## Whole-body MPC (Phase 4, B5)

B5 replaces `controller_server` and `velocity_smoother` with `wholebody_mpc_node`, a `FollowPath` action server in its own process; the behaviour tree, planner server, collision monitor and recoveries are the same ([ADR 0011](adr/0011-wholebody-mpc-command-ownership.md)). Start it where the Phase 1 stack would start, with Unity in Play and arm control active, and no MoveIt or `controller_server` running:

```bash
ros2 launch mobile_manipulator_navigation navigation.launch.py controller:=wholebody \
  [scenario:=<name>] [references:=none|scripted] [mpc_rate_hz:=50] \
  [posture_mode:=blend|comfort_only|none] [comfort_pose:=home|carry] [clearance_weight:=<W>] [slowdown_zone:=false] \
  [slack_gate:=true|false]
ros2 run mobile_manipulator_navigation check_cmd_vel_ownership --expect collision_monitor --expect-upstream wholebody_mpc
```

- `footprint_mode` is forced to `wholebody` (base-only costmap footprints and stop zone, a slowdown zone that is the hull swept by the MPC's predicted configurations) and is refused with any other controller. Only the global costmap exists; its obstacle layers use lidar points from 0.05 to 0.60 m.
- `scenario` names a scenario in `scenarios.yaml` whose boxes (and movers) the MPC avoids besides the exported map boxes; without it (free drive) the MPC knows only the map boxes. `references:=none` (default) lets the MPC choose the arm configuration; `scripted` follows the panel poses of the scenario's `reconfigure` steps (the control row; the scenario must be a mission). `mpc_rate_hz` defaults to 50 since the Phase 4B-B re-freeze (20 before; the Phase 4 campaign and the demo used 50). `mpc_stats_file:=<path>` makes the node write its timing summary on shutdown. Weights, horizon and the fallback budget are in `mobile_manipulator_mpc/config/wholebody_mpc.yaml`; base and arm limits come from `nav_operating_envelope.yaml` (`wholebody_arm`).
- Follow-up switches (2026-10-13). Two defaults differ from the recorded B5: `comfort_pose` is `carry` since the pose was qualified, and the slack gate (below) is on. On the 2026-10-13 code, reproducing the recorded B5 takes both: `comfort_pose:=home slack_gate:=false` (runner and demo `--comfort-pose home --no-slack-gate`; add `--mpc-rate-hz 50` for the campaign rate); the other follow-up defaults (`posture_mode` `blend`, `clearance_weight` 0) are the recorded B5's. Phase 4B-A (below) changed more defaults, some without a switch, so the recorded B5 is now reproduced from the tag `baselines-2026-10-13`. `posture_mode` overrides `posture.mode` of `wholebody_mpc.yaml`: `blend` (default: the comfort pose, pulled towards `vertical_carry` by the tightness), `comfort_only` (the comfort pose alone; the tightness is still computed and logged) or `none` (no posture term). `comfort_pose` is `carry` (default since 2026-10-13: the qualified bent-arm level carry, panel top 1.32 m, see "carry pose qualification" in `docs/experiments/wholebody-mpc`) or `home` (the straight pose of the recorded B5); a pose missing from `qualified_payload.json` `poses_rad` stops the node at start-up by name. `clearance_weight` (default 0 = off; `clearance.target_m` 0.25 m in the yaml, node parameter `clearance_target_m`) adds a cost for every obstacle row closer than the target, rewarding distance beyond the 0.05 m margin; 20 (the contour weight) is the value tried in the follow-up runs. `slowdown_zone:=false` works for every controller: it disables the collision monitor's slowdown zone (`SlowdownZone.enabled` false; the zone stays declared, so footprint ownership and the zone checks are unchanged) and keeps the stop zone and `FootprintApproach`. Every recorded baseline ran with the zone, so runs without it are not comparable to them (roadmap comparability log).
- Phase 4B-A (2026-10-22; frozen as B5 at the tag `b5-frozen-2026-10-22`, [results](experiments/wholebody-mpc/phase4b-a.md)). In `footprint_mode` `wholebody` only:
  - **Collision monitor.** The StopZone is the base hull + `padding_m` 0.02 + `StopZone.wholebody_margin_m` 0.02 (`nav2_navigation.yaml`; B1-B4 keep 0.05).
  - **Slowdown zone.** The default `slowdown_zone:=""` is off for `controller:=wholebody` (on for B1-B4). `slowdown_zone:=true` (runner `--slowdown-zone true`, suffix `-slow`) is the slowdown ablation and also turns off the MPC's executed-command feedback (`executed_feedback` false).
  - **Executed command.** With the feedback on, the base's previous control in the QP is the executed `/cmd_vel` after the monitor.
  - **Base margin.** The MPC keeps base primitives `collision.base_margin_m` 0.12 m from obstacles: padding 0.02 + StopZone 0.02 + the measured lidar intrusion 0.08 m. Arm and panel rows keep 0.05 m.
  - **Blocked detection** (`wholebody_mpc.yaml` `blocked:` `detect_s` 1.0, `fail_s` 3.0, `clear_s` 0.5, `progress_m` 0.05). B5 commanding at least the breakaway while the base stays at rest and the executed command stays below the breakaway holds after `detect_s` (status `blocked`). The hold clears once `/collision_monitor_state` has not been STOP for `clear_s`. `fail_s` of blocked time without `progress_m` of base motion fails FollowPath (error 105, "blocked by the collision monitor").
  - **Swing side.** `tight_poses` (yaml `posture.tight_poses: [vertical_carry, vertical_carry_right]`; launch argument `tight_poses:=[...]`, no runner flag) lists the side picker's poses. With both poses eligible in the first-conflict window, the picker also probes them rigidly along the route up to 6 m ahead (`MpcCycle.posture_choice`, `probe_scores`). `tight_poses:=[vertical_carry]` gives a left-only picker, not exactly the recorded B5's blend (the clearance guard and the from-Comfort rule still apply).
  - **Slack weights.** `weights.slack_inside` 3000 weights the slack of arm and panel rows already inside their margin.
  - **Arm stream.** The arm stream starts from the one reference sample the QP used, clamped to the arm's velocity box. A `/arm_controller/controller_state` older than 0.5 s, once received, makes the state stale: brake, then error 106.
  - **Stops.** A cancel, an abort or a stale state ramps the base down at the envelope's limits (shutdown and a reached goal send zero at once).
  - **Closest approximation of the recorded B5 on the frozen code**, on a direct launch (the runner cannot pass `tight_poses`): `controller:=wholebody comfort_pose:=home slack_gate:=false slowdown_zone:=true mpc_rate_hz:=50 tight_poses:=[vertical_carry]`. It is not a reproduction. Nothing restores: the StopZone margin (+0.02 instead of +0.05 m, `nav2_navigation.yaml`), the 0.05 m base margin (0.12), `slack_inside` 3000, blocked detection, the stop ramp, the one-sample clamped arm stream, the arm-control staleness, the collision-checked arm hold, the side picker's guard and route probe. The recorded B5 is reproduced from the tag `baselines-2026-10-13` (at `--mpc-rate-hz 50`, the campaign rate; the launch default is 20).
- Phase 4B-B (2026-10-24; re-frozen as B5 at the tag `b5-frozen-2026-10-24`, [results](experiments/wholebody-mpc/phase4b-b.md),
  [ADR 0013](adr/0013-mpc-solver-iterations-and-rti.md), [ADR 0014](adr/0014-arm-actuator-feedforward.md)):
  - **Installed configuration.** HPIPM (`solver.backend`), one QP iteration, panel-against-arm-link rows
    (`collision.self_rows`), margin 0.05 m and no arm stream lead (`arm_stream_lead_s` 0).
  - **Configuration file.** `--mpc-config <yaml>` (launch `mpc_config_file:=`) runs B5 on another `wholebody_mpc.yaml`.
    The run name gets `-cfg<name>`.
  - **Unity arm.** `--arm-gravity-feedforward`, `--arm-motion-feedforward` (both on by default) and
    `--arm-setpoint-preview` (off). Each has a `--no-` form, and run names carry `[gff] [mff] [spv]`.
  - **Phase 4B-C switches.** Off by default; see [phase4b-c.md](experiments/wholebody-mpc/phase4b-c.md):
    `collision.midstage_rows`, `stream_dense_s`, `slack_gate_arm_tolerance_m` and `weights.slack_entry`.
  - **The frozen 4B-A B5 on the current code.** `--mpc-config ros2_ws/src/mobile_manipulator_mpc/test/data/frozen_wholebody_mpc.yaml
    --no-arm-gravity-feedforward --no-arm-motion-feedforward --mpc-rate-hz 50`. This reproduces the controller (the
    golden test checks it), not the whole 4B-A stack. The tag `b5-frozen-2026-10-22` reproduces everything.
  - **The offline bench.** `python3 tools/mpc_sweep.py run --corpus ... --variants ... --out ... [--base <yaml>]`
    replays recorded bags through `Controller::step` (`ros2 run mobile_manipulator_mpc mpc_replay --run <dir>
    --config <yaml>`). It measures compute and plan quality, not execution.
- Slack gate (2026-10-13, default on): after each solve the MPC compares the collision-row slack of the plan's first 1.0 s with each row pair's current violation; slack beyond 5 mm for a pair outside the 0.05 m margin, or beyond the current violation for a pair already inside it, means the plan pushes into an obstacle (a robot inside the margin may stay or move out, never deeper than 0.1 mm of solver noise per plan), and the MPC holds (`/wholebody_mpc/cycle` status `holding`, base braking, the arm's braking hold) and plans again, resuming once its plans are clean over 2 s for 0.2 s. A persistent hold ends the goal through the no-progress check; solver failures and missed deadlines while holding count towards the fallback budget (the held plan is never executed) and can end it with error 106. `slack_gate:=false` (runner and demo `--no-slack-gate`, suffix `-nogate`) executes every plan as the recorded B5 did (the recorded B5 itself is reproduced from the tag `baselines-2026-10-13`, above); `slack_gate_horizon_s`, `slack_gate_resume_horizon_s`, `slack_gate_resume_dwell_s` and `slack_gate_tolerance_m` are in `wholebody_mpc.yaml` (and node parameters). The stats file counts `holding_cycles`, `holding_events` and `gate_unsafe_cycles` (all 0 with the gate off, which computes no pair distances); the runner prints them.
- The node writes the options it used (`options`) and `arm_trace` (the measured joints, the panel's roll, pitch and yaw in `base_footprint`, and the tightness at 5 Hz while a goal is active) into its stats file; `python3 tools/arm_trace.py experiment_runs/<run>` summarizes a run's trace: the poses held (clustered at 0.1 rad, at least 1 s, named after the qualified poses), each joint's range and the panel orientation ranges.
- The MPC moves the base and the arm itself; do not send MoveIt goals or `arm_experiment` sequences while it runs.
- Send goals as for any Nav2 run (`ros2 action send_goal /navigate_to_pose ...`, or RViz "2D Goal Pose"). The MPC starts a turn from rest at the base's breakaway speed, so goals behind the robot or with a new heading work.

Scenario runs from a host terminal at the repository root:

```bash
python3 tools/run_nav_scenario.py narrow_gate_vertical_carry_nav --controller wholebody --mpc-rate-hz 50
python3 tools/run_nav_scenario.py wide_gate_mission --controller wholebody --mpc-rate-hz 50 --references scripted
python3 tools/run_nav_scenario.py overhead_course_nav --controller wholebody --mpc-rate-hz 50 --arm-pose carry
python3 tools/run_nav_scenario.py overhead_course_nav --controller wholebody --mpc-rate-hz 50 --arm-pose home \
  --comfort-pose home --no-slack-gate    # the recorded B5's 2026-10-13 settings (the recorded B5 itself: tag baselines-2026-10-13)
python3 tools/run_nav_scenario.py overhead_course_nav --controller wholebody --mpc-rate-hz 50 --arm-pose home \
  --posture-mode comfort_only --clearance-weight 20    # (--no-slowdown-zone is B5's default since Phase 4B-A)
```

`--slowdown-zone true|false` / `--no-slowdown-zone` (any controller; a departure from the controller's default adds `-noslow` for B1-B4 or `-slow` for B5), `--posture-mode` (`-posture<mode>`), `--comfort-pose` (`-comfort<pose>`; refused when the pose is not in `qualified_payload.json`) `--clearance-weight` (`-clear<W>`) and `--no-slack-gate` (`-nogate`) pass the switches above; the B5 ones need `--controller wholebody`. The summary records `slowdown_zone`, the options given (`mpc_overrides`) and the node's own `mpc.options`, and the runner prints the `tools/arm_trace.py` summary after a B5 run.

`--controller wholebody` is unscripted by default; `--references scripted` adds `-ref` to the run directory, other rates add `-<rate>hz`, and `--arm-pose NAME` (any controller) starts in that qualified pose with its footprint profile instead of the scenario's (not for B3/B4 missions), adding `-arm<pose>`. For B5 the runner checks `/cmd_vel` ownership with `--expect-upstream wholebody_mpc`, waits for the base-only footprint on the global costmap, records `/wholebody_mpc/cycle`, `/wholebody_mpc/plan` and the arm controller topics, writes the MPC's timing summary into `summary.json` (`mpc`) and scores the minimum 3D clearance to the known boxes (`clearance_3d`, on by default for B5). Free drive is `python3 tools/demo.py drive --controller wholebody` (see Demo launcher). Results and the arm qualification: `docs/experiments/wholebody-mpc`.

Stop any mock-hardware test that left `control_description` running before a B5 run (see Dynamic footprint, above), and keep the Mac awake for long batches (`caffeinate`, as the runner does).

## Medium-horizon layer (Phase 5A, F2)

F2 runs `medium_horizon_node` (package `mobile_manipulator_medium`, its own process) above B5: a piecewise Bézier plan
of the base and all six arm joints over 8 s, which B5 follows by arc length ([ADR 0015](adr/0015-medium-horizon-layer.md),
[results](experiments/medium-horizon/phase5a.md); F2 frozen at the tag `f2-frozen-2026-11-02`). B5 still owns
`/cmd_vel`, the arm stream and safety; without a valid plan it falls back to its own Nav2 route for that cycle.

```bash
ros2 launch mobile_manipulator_navigation navigation.launch.py controller:=wholebody medium:=bezier \
  [medium_config_file:=<medium.yaml>] [scenario:=<name>] [mpc_rate_hz:=50]
```

- `medium:=bezier` needs `controller:=wholebody` and sets B5's `reference_source: medium`; the default `medium:=none`
  is the frozen B5. Scripted references are refused with it.
- **Rate profiles.** `medium.yaml` (installed default) plans at 2.5 Hz with a 0.28 s cap, for the fanless MacBook Air;
  `medium_5hz.yaml` plans the same problem at 5 Hz with 0.14 s, for a faster host. B5's limit on a plan's age follows
  the file (`navigation.launch.py`: period + cap + 0.16 s, 0.84 s or 0.5 s). Runs record `rate_hz` and `solve_cap_s`;
  never pool runs of different profiles or hosts. `medium_4joint.yaml` is the 4-joint comparison option (2.5 Hz).
- The node publishes `/medium/plan` (`MediumPlan`) and `/medium/cycle` (`MediumCycle`); B5 announces its route on
  `/wholebody_mpc/route` and reports the reference it used and any fallback reason in `/wholebody_mpc/cycle`.

Scenario runs and free drive from a host terminal at the repository root:

```bash
python3 tools/run_nav_scenario.py v2_room_r4_nav --controller wholebody --mpc-rate-hz 50 --medium bezier
python3 tools/run_nav_scenario.py v2_room_r4_nav --controller wholebody --mpc-rate-hz 50 --medium bezier \
  --medium-config ros2_ws/src/mobile_manipulator_medium/config/medium_5hz.yaml    # suffix -mcfgmedium_5hz
python3 tools/demo.py drive --controller wholebody --medium bezier [--medium-rate 2.5|5] [--medium-joints 6|4]
```

`--medium bezier` adds `-f2` to the run directory; the summary's `medium` block holds the layer, profile, following and
fallback cycles. `python3 tools/medium_run_stats.py <run>` (in the container) writes `medium_stats.json` from the bag
(cycle times, capped cycles, sides, static torques).

The offline bench (no Unity; from the host, it runs the built workspace in the container):

```bash
python3 tools/medium_bench.py closed --corpus docs/experiments/medium-horizon/phase5a/corpus.json --out <dir> \
  [--iteration-budget 52|30] [--config <medium.yaml>]       # B5 at 50 Hz on a kinematic plant below the medium layer
python3 tools/medium_bench.py gate --corpus docs/experiments/medium-horizon/phase5a/corpus.json --out <dir> [--no-timing]
python3 tools/medium_bench.py campaign --since <utc> [--table <md>]   # score live F2 runs (spec 7.1 cells)
```

An iteration budget per cycle stands in for the wall-clock cap reproducibly (52 and 30: the cool and the hot Mac at
2.5 Hz). Live campaigns: `docs/experiments/medium-horizon/phase5a/campaign_a.sh` and `campaign_b.sh`, one run per Play
epoch with cooling between runs (about 3.3 h and 2.6 h on the Mac; nothing else running).

## MuJoCo campaign plant (headless, no Unity)

A ROS-free plant for planner campaigns: B5 and F2 run in process against MuJoCo (ideal: kinematic; realistic: the
URDF-based wheel-contact base and arm), unpaced and in parallel ([ADR 0016](adr/0016-mujoco-campaign-plant.md),
[acceptance](experiments/mujoco-plant/acceptance.md)). Routes come from recorded Unity runs (a corpus); MuJoCo results
are their own profile, never pooled with Unity's. Build in the container like the other packages:

```bash
colcon build --packages-up-to mobile_manipulator_campaign --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
```

- **One run** (container, repository root): `ros2_ws/install/mobile_manipulator_campaign/lib/mobile_manipulator_campaign/plant_campaign
  --scenario v2_door_105_nav --bag experiment_runs/<run>/bag --mode realistic [--b5-only] [--lidar] [--seed N]
  [--profile FILE] [--timeout-s T] [--profile-timing] [--stall-s 45] --out DIR` writes `DIR/summary.json` and
  `DIR/run.mmlog`. The timeout defaults to the scenario's `timeout_s`; a run without progress for `--stall-s` seconds
  (default 45, 0 off) ends as stalled, a failure like a timeout (no success in the 2026-11-06 replicas paused longer
  than 42 s).
- **Campaigns** (host, parallel `docker exec`): `python3 tools/plant/plant_campaign.py run --corpus
  docs/experiments/mujoco-plant/corpus_campaign_a.json --mode realistic --seeds 20 --jobs 3 --out experiment_runs/X
  [--kinds f2,b5] [--profile FILE --tag NAME]`; a rerun skips finished runs. `... table --out experiment_runs/X`
  prints the per-run and per-cell tables; `tools/plant/compare_campaigns.py` compares against Unity's campaigns
  (gate R; `docs/experiments/mujoco-plant/replicas.sh` is the full replica campaign, about 2.3 h with 3 jobs).
- **Variants, twins and judging (E1):** `plant_campaign --b5-config FILE` runs a variant of `wholebody_mpc.yaml`
  (repository-relative; the runner's `--b5-config FILE --tag NAME`, a tag without hyphens), `--start-nudge EPS` adds
  EPS rad to the start yaw after the seed's perturbation (a twin run, names ending `-n`), `--diagnostics` adds the
  gate's depth trace (`diag`) to the State frames. `tools/plant/divergence.py pair A B | twin ... | ensemble ...`
  finds where twin runs part (first diverging decision, flip rates); `tools/plant/compare_variants.py regressions
  BASE VARIANT [--baseline-tag T] --tag T` (Fisher, contacts, clearance) and `... locks DIR [--tag T]` (final holds
  by kind) judge a variant against a baseline; `docs/experiments/execution-fixes/e1_ensembles.sh` runs E1's sets
  (`equivalence`, `twins`, `a3`, `variant CONFIG TAG`; `KINDS=f2` for a medium-mode-only variant). Keep the Mac awake
  on long ensembles (power and lid open: `caffeinate -i` does not stop a lid-closed sleep on battery).
- **B5 gate and medium-mode switches (E1, ADR 0017):** `slack_gate_inside` (`absolute`, the default since E1, or the
  frozen `increment`), `medium_max_infeasible_s` (2.0, -1 = the frozen behaviour), `slack_gate_depth_guard_m` (-1,
  off: the measured-depth guard); in `wholebody_mpc.yaml` and as node parameters (validated, recorded in the stats
  file's options); `slack_gate_inside` also as a launch argument; for the frozen B5 as a whole,
  `mpc_config_file:=<absolute path>/docs/experiments/execution-fixes/configs/b5_frozen.yaml`.
- **B5's tracking model (E2, ADR 0018):** plant runs predict with `tracking_model_mujoco.yaml` (the turn map and a
  turning centre that follows the centre of mass) and correct the turn gain online, whenever the B5 config names no
  `tracking_model` of its own. `--tracking-model none` runs the unicycle (the behaviour before E2's CP4; every config
  under `docs/experiments/execution-fixes/configs/` but `b5_tracking*.yaml` reproduces its results only with it, and
  `e1_ensembles.sh`, `e2_measure.sh` and `replicas.sh` pass it). `--tracking-model FILE` uses another model;
  `--tracking-adaptation on|off|gain` the correction (gain: the turn gain alone, the default with the MuJoCo model;
  `none` takes no correction). `plant_campaign --b5-config FILE --print-config-tracking-model` prints the model a
  config names, as B5's loader reads it (the ensemble scripts decide from it). Resume reruns a run whose B5 config,
  model or effective default changed (installed files are hashed in the container).
  The summary and the hello record the model's path and hash. The ROS node (Unity) keeps the unicycle until E5.
  `breakaway_follows_plan: true` (the output stage lifts to the breakaway only in the plan's direction) is in the
  shared `wholebody_mpc.yaml` since CP4, for Unity too.
- **B5's prediction in a run log (spec 4B-2):** `plant_campaign --prediction` adds a Prediction frame (B5's solved
  plan) every fifth B5 cycle that solved. It is off by default, so campaign logs stay small. It never changes the run.
- **Generated routes (spec 2):** `plant_campaign ... --routes lattice` plans each destination in the session with
  the Smac Lattice port ([routing README](../ros2_ws/src/mobile_manipulator_routing/README.md)) instead of a bag's
  recorded Nav2 route: no `--bag`. With `--b5-only` B5 alone drives the generated route (campaign revision: the
  comparison with F2 on the same routes; no worker policy, which plans through the medium layer, so the campaign
  tool refuses `--worker-policy` with the b5 kind; the campaign tool: `--kinds b5 --routes lattice`, run names
  `<cell>-b5-<mode>-lattice[-<tag>]-s<seed>`; `--kinds` defaults to both, so name the kind, and keep the b5 runs in a
  directory of their own: the perception and 5C statistics group a directory's runs by cell and refuse a directory with
  runs of one cell under two conditions: kind, routes, perception, configuration). Without `--goals` the run takes the
  scenario's destination. `--goals FILE` runs a goal script (JSON: goals with `at_s` or `after: "previous"`, at most
  64), and `--sim-time-limit S` ends it. The summary records the route condition (`routes`), the routing fingerprint
  (`routing`) and, for a script, `script_success`. The campaign tool takes `--routes lattice` (run names `-lattice`;
  its tables keep the two conditions apart). Generated and recorded routes are separate conditions (roadmap
  comparability log, 2026-11-19); `docs/experiments/plant-routing/task13_conditions.sh` runs both on campaign B.
  Routes are planned on the static map plus declared known obstacles; with `--perception perceived` also on what the
  lidar's layer has confirmed (perception phase), otherwise lidar obstacles reach B5 only. `--profile-timing` adds the route planner's setup and per-tick search wall times.
- **Viewer** (host, `.venv-plant`: `uv venv --python 3.12 .venv-plant && uv pip install mujoco==3.17.0`):
  `.venv-plant/bin/mjpython tools/plant/view_run.py DIR/run.mmlog [--speed 1.0]` replays a run log (on macOS the
  viewer needs `mjpython`).
- **Live demo:** start the server in the container (`plant_demo_server --mode realistic [--lidar] [--log FILE]
  [--no-prediction]`; B5's Prediction frames are made by default, in the log too, and sent only to clients that accept
  them; port 7700, published on this host only; `--log FILE` keeps one log per session: `FILE`, then `FILE-2`...,
  never overwriting), then `.venv-plant/bin/mjpython tools/plant/view_run.py --live localhost:7700
  --scenario v2_door_105_nav` (a corpus cell's recorded route by default; `--bag DIR`, `--straight`, `--goal x y yaw`).
  `plant_demo_server --routes lattice` serves a generated-route session instead: clients send `submit_goal`,
  `schedule_goal` and `request_replan`, and receive Goal and Route frames (schema 3); `view_run.py --live` drives
  recorded-route servers only (the handoff below has a minimal Python client). The protocol:
  [stream-protocol.md](experiments/mujoco-plant/stream-protocol.md); the contracts for the Unity viewer:
  [viewer-handoff.md](experiments/plant-routing/viewer-handoff.md).
- **Commissioning and gates:** `tools/plant/commission_plant.py all --out docs/experiments/mujoco-plant` (container),
  `tools/plant/compare_lidar.py` (gate L; `record` needs the Unity Editor), `tools/plant/visual_check.py` (gate V).
- **Tests:** `colcon test --packages-select mujoco_vendor mobile_manipulator_routing mobile_manipulator_plant mobile_manipulator_campaign`; the
  tools: `python3 -m pytest -q tools/plant` in the container (the viewer's mujoco tests run on the host's
  `.venv-plant`).

## Plant viewer (Unity player of the MuJoCo plant)

A macOS player that renders the MuJoCo plant's live session and sends only the user's requests
([ADR 0020](adr/0020-plant-viewer-renderer-mode.md), [records](experiments/plant-viewer/README.md)).

1. **Server** (container, after building `mobile_manipulator_campaign`): `ros2_ws/install/mobile_manipulator_campaign/lib/mobile_manipulator_campaign/plant_demo_server --mode realistic --routes lattice [--b5-only] [--lidar] [--log FILE] [--perception perceived] [--stop-check]`
   (port 7700, published on the host's 127.0.0.1; one client at a time). `--perception perceived` (with `--lidar`
   and `--routes lattice`) and `--stop-check` are `plant_campaign`'s: the planners learn a scenario's unknown
   obstacles through the lidar, and every command passes the whole-body stop check. Without them the server runs
   the given condition.
2. **Viewer scene** (only after ConstructionSiteV2's art changes): `unity command build_plant_viewer` with the Editor open.
3. **Player**: `unity command build_plant_viewer_player` with the Editor open (about 4 minutes), or
   `-executeMethod MotionPlanningSim.Editor.PlantViewerBuild.Build` with it closed. Output:
   `motion-planning-sim/Builds/PlantViewer-macOS/PlantViewer.app` (git-ignored; the routing map is copied in).
   The first launch after a build compiles shaders for about 20 s; later launches start in under a second.
4. **Run**: `open motion-planning-sim/Builds/PlantViewer-macOS/PlantViewer.app --args [-host H] [-port P] [-quality "High Fidelity"|Balanced|Performant]` (default Balanced, the level that holds 30 FPS on the MacBook Air).
   Keys: Space run/pause, `.` step, `[`/`]` speed, C camera (orbit, chase, payload, free: WASD, Q/E, Shift, scroll,
   right- or Control-drag), M minimap (click a destination, drag for its heading), X cancel, Shift+R reset, F1 scenario
   picker. The view journal goes to `~/Movies/PlantViewer/<UTC>/journal-N.jsonl` (`-journal-dir` to change).
   **Inspection (4B-1):**
   - **Overlays:** 1 route, 2 travelled path, 3 F2 plan path, 4 F2 ghosts, 5 the panel's planned sweep, 6 lidar
     points (needs `--lidar` on the server), 7 B5's prediction (4B-2: its 2 s plan's path and ghosts at 0.5, 1, 1.5
     and 2 s; violet when executed, red when B5 holds it, grey when older than 1 s or while the executor holds).
   - From a 4B-2 server, F2's ghosts and sweep follow the plan every 0.1 s, and lidar points take their own times. From
     an older server the viewer falls back to 4B-1's approximations, and the legend says which is in use.
   - **Panels:** T telemetry, backquote console (filters, search, copy, export to the journal folder), L legend, H the
     status line.
   - **P cycles the presets:** Off (the 4A picture), Demo (route, travelled path, ghosts and sweep; no panels), and
     Diagnose (every overlay, B5's prediction included, the status line, telemetry, console and legend; the minimap as
     it was). `-preset off|demo|diagnose` sets it at start; `-overlays 1,4` (1-7, or `none`) then sets exactly those
     overlays on.
   - **K switches the pace** between 60 FPS (vsync) and a steady 30 (vsync every second refresh); `-fps 30` starts at
     the 30 lock.
   **Recording on the Mac:** keep the viewer windowed (`-screen-fullscreen 0`). Fullscreen slowed the backend in
   the container to about 0.65x, windowed kept 0.99x ([slowdown experiments](experiments/plant-viewer/README.md)).
   To record only the viewer, use macOS's window selection in the screen recorder.
5. **A rendered video (spec 4C)**, for a clean recording at 60 FPS in High Fidelity whatever the Mac manages live:
   1. Record once: a live session on `plant_demo_server ... --log FILE` (one file per session: `FILE`, `FILE-2`...;
      written to disk at a pause, a stop and every 5 s), or a `plant_campaign` run's `run.mmlog`. About 1.6 MB per
      second with lidar.
   2. Direct: `open ...PlantViewer.app --args -replay /abs/path/demo.mmlog`. Space plays and pauses, `[`/`]` change
      the speed, Shift+R restarts and starts a new take (a new journal file under `~/Movies/PlantViewer/<UTC>/`).
      Drive the cameras, presets, overlays, legend and minimap as you want them in the video. Moves made while paused
      are cuts. Goals, cancel and scenario resets are off.
   3. Render: `python3 tools/plant/render_video.py LOG JOURNAL OUT.mp4 [--from T] [--to T] [--speed S] [--png]`
      (host; `ffmpeg` from Homebrew). It checks disk space, runs the player in a 1920 x 1080 window, encodes H.264 at
      60 fps and deletes the frames; a 20 s clip took about 70 s on the MacBook Air, encoding included. A journal
      directed on another log is refused.
   - Rebuild the player after viewer changes (step 3). Keep the screen unlocked and the Mac awake while it renders: a
     locked screen gives no valid frames.
   - JOURNAL is the take you want: each pass (each Shift+R) is its own `journal-N.jsonl` in the folder of that
     directing session.
   - Keep takes to a few minutes: the player holds the whole log in memory (about 1.6 MB per second with lidar, more
     once decoded).
6. **Scripted take or measurement**: add `-scenario v2_open_yard_nav [-seed N] [-goal x,y,yaw] [-speed S] [-minimap]`
   (resets once after connecting, submits the goal and runs). For a measurement:
   - `-frame-times FILE`: an absolute path. The file is overwritten and written at exit. One line per frame: the wall
     time (s) and the simulation time drawn.
   - `-fps N`: caps the frame rate in place of vsync; `-fps 30` is the vsync lock instead.
7. **The showcase** (campaign revision): the scenario `showcase_nav` holds the two tilted passages exactly as in
   their cells (`tilt_beam_nav`, `tilt_gap_nav`; their bays are dead ends, the robot leaves through the lane), and
   copies of other cells' objects, each on its own row: an unknown pallet on the west spine, 5 m ahead of the start
   (x -13.5, y 1.3), a 1.23 m low beam on the yard row y -5.5 (x 0.5), a 0.60 m gap between raised braces on the
   yard row y -8.5 (x -3.5), and a worker who crosses the spine on walkway W2 (x 5.275) once the robot is within
   2.5 m. The viewer draws a tilted box with its roll and pitch, and every scenario box in one orange material.
   - **Live:** the server of step 1 with `--lidar --perception perceived --stop-check`, then the player with
     `-scenario showcase_nav` (or F1); send destinations on the minimap. In the perceived condition the planners do
     not have the pallet and the low beam at the start: the first route runs through the pallet and is re-planned
     once the lidar has confirmed it, as in the scripted tour. Without `--perception perceived` the server runs the
     given condition and the first route already passes beside the pallet. Leaving a bay, send the robot a goal in
     the bay that faces the lane first (the minimap's drag sets the heading), then the goal outside: sent straight
     from the bay's goal pose, 2 of 9 exits of the scripted tour held under the beam
     ([results](experiments/campaign-revision/results.md)).
   - **The scripted tour** (perceived: the pallet and the beam are learned through the lidar, the first route runs
     through the pallet and is re-planned), on the host as the ensembles run (the campaign tool starts its runs in
     the container itself; `DIR` must lie under the repository):
     `python3 tools/plant/plant_campaign.py run --corpus docs/experiments/campaign-revision/corpus_showcase.json
     --mode realistic --routes lattice --kinds f2 --seeds 1 --stop-check --prediction --perception perceived --lidar
     --scan-decimation 100 --out DIR`. Twelve goals
     ([showcase_goals.json](experiments/campaign-revision/showcase_goals.json)), about 7.5 minutes of simulated
     time. Two of the goals turn the robot on the spot in a bay before it leaves through the lane.
     Watch it in the player with `-replay /abs/path/run.mmlog` (step 5).

## The ROS stack on the MuJoCo plant (spec 3)

Since spec 3 ([ADR 0024](adr/0024-live-ros-stack-on-the-plant.md)) the ROS stack can run on the MuJoCo plant instead
of Unity: `plant_bridge` steps the plant on sim time and publishes Unity's contracts (`/clock`, `/odom` and
`odom -> base_footprint`, `/joint_states`, `/livox/lidar`, `/scenario/movers`); `/cmd_vel` drives the base; the arm's
controller manager runs inside the bridge. No Unity, no ROS-TCP endpoint. One run per plant stack: start a fresh one
for every run.

```bash
# In the container: the plant stack on one cell (the bridge, the description, arm control)
ros2 launch mobile_manipulator_plant_ros plant_stack.launch.py cell:=v2_open_yard_nav run_dir:=/tmp/run \
    arm_control:=true [seed:=1] [real_time_factor:=1.0]
# Then any ROS consumer, for example Nav2 as the runner starts it; Ctrl-C writes /tmp/run/plant_truth.json
```

B1-B4 through the runner, from a host terminal (every run starts its own plant stack; contacts are counted, not
canceled; runs are named `-plant`):

```bash
python3 tools/run_nav_scenario.py --site construction_site_v2 --sim plant --controller dwb v2_open_yard_nav
python3 tools/run_nav_scenario.py --site construction_site_v2 --sim plant --controller rpp v2_door_105_mission  # B3
python3 tools/run_nav_scenario.py --site construction_site_v2 --sim plant --controller rpp --footprint-mode dynamic \
    v2_door_105_mission  # B4
# --seed N (the plant's seed), --real-time-factor F (1.0; B1 kept up at 3x on the Mac), --domain N (ROS_DOMAIN_ID)
```

The summary adds the plant's ground truth (`plant_contacts`, `plant_min_clearance_m`, ...), `reached` and `time_s`
in the in-process summaries' keys, and the bridge's pacing (`real_time_factor`, `late_steps`, `stalls`). `--sim plant`
refuses `--new-epoch`, `--controller wholebody` (B5 runs in process), `--arm-pose` and sites other than V2.

F2 + B5 as a ROS node on the bridge (a functional proof; their numbers come from `plant_campaign`):

```bash
# plant_campaign's options; start the plant stack on the same cell first (a low real-time factor, see below)
ros2 run mobile_manipulator_plant_ros framework_node --scenario v2_open_yard_nav --mode realistic --routes lattice \
    --stop-check --seed 1 --out /tmp/ros_run
# the cross-check: per cell, plant_campaign in process, then the plant stack at 0.05x and framework_node; a table
tools/plant/ros_crosscheck.sh experiment_runs/spec3/crosscheck [v2_open_yard_nav:given ...]
```

The framework node solves the medium plan inline, as in process, so the bridge runs slowly enough that a solve costs
less than one B5 cycle of sim time (0.05x on the Mac). It refuses options without effect over ROS (`--map-error`,
`--profile`, `--start-nudge`, `--movers-no-yield`); its summary's ground-truth keys are null (the bridge's
`plant_truth.json` has them).

Traps:
- One plant stack per container: a plant start stops every `robot_state_publisher`, `static_transform_publisher`,
  `ros2_control_node`, `control_description` and spawner in the container (also Unity's or a mock test's).
- The plant's arm hardware is still named `UnityArm`: B3's `ReconfigurePanel` server checks for that name.
- Stacks side by side need one ROS domain each, stop patterns and /tmp files scoped to their stack, and discovery kept
  local (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, or one container per stack on an isolated network): containers on
  one network otherwise discover each other.
- Above a real-time factor of 1, Nav2's and MoveIt's wall-clock budgets (planning times, transform tolerances, bond
  timeouts) shrink in sim time: compare a few cells at 1x before relying on 2-3x.

## Local costmap qualification harness

`local_costmap.launch.py footprint_profile:=<profile>` runs the Livox robot filter and a
standalone rolling local costmap (`/local_costmap/costmap`) without a controller. Use it
with the global-planning launch; the full navigation launch replaces it. Obstacles can be
added in Play with `unity command scenario_obstacle --name box --x 9.5 --y 0` (add
`--z 1.1` to float it with its bottom 1.1 m above the ground) and removed
with `unity command scenario_obstacle_clear`; `tools/local_costmap_obstacle_trials.py`
repeats the qualification trials. A moving worker is added with
`unity command scenario_mover --name worker --start_x 11 --start_y 2.5 --end_x 11 --end_y -2.5`
(it starts walking when the robot comes within 2.5 m of the segment midpoint); its
ground-truth position is published on `/scenario/movers`, `unity command scenario_movers`
reports its progress, and `scenario_obstacle_clear` removes it.

## RViz on macOS

RViz runs in the container and appears in a browser-based Linux desktop; it does not open as a native macOS window.

Run noVNC once in a container terminal:

```bash
novnc
```

This command starts Xvfb, Openbox, x11vnc, and the noVNC proxy in the background and then returns to the prompt. Do not expect it to remain attached to the terminal. Running it again safely reuses the existing session.

Open [http://localhost:6080/vnc.html?autoconnect=1&resize=scale](http://localhost:6080/vnc.html?autoconnect=1&resize=scale) in the host browser.

For the mobile-manipulator stack with its configured RViz display, use this command **instead of** `simulation.launch.py` in step 3:

```bash
DISPLAY="${NOVNC_DISPLAY:-:99}" \
  ros2 launch mobile_manipulator_description simulation_rviz.launch.py
```

That launch includes the same description stack and starts RViz with `map` as its fixed frame and a `/livox/lidar` PointCloud2 display. Starting both mobile-manipulator launch files would duplicate the TF and state-publisher nodes.

The portable Windows setup can use the same noVNC workflow. The optional WSLg/NVIDIA overlays are documented in [the Dev Container guide](../.devcontainer/README.md).

## Verify the live system

Run these in another container terminal after Unity enters Play mode:

```bash
ros2 node list
ros2 topic list | sort
ros2 topic info --verbose /clock
ros2 topic info --verbose /joint_states
ros2 topic info --verbose /livox/lidar
ros2 topic info --verbose /map
ros2 topic hz /clock
ros2 topic hz /joint_states
ros2 topic hz /livox/lidar
ros2 run tf2_ros tf2_echo map base_footprint
```

Each rate or TF command keeps running until you press `Ctrl-C`. Check them one at a time. Expected Unity publications are:

| Interface | Expected role |
| --- | --- |
| `/clock` | Unity simulation clock |
| `/joint_states` | Simulated robot joint state |
| `/livox/lidar` | Livox Mid-360 `sensor_msgs/msg/PointCloud2` |
| `/map` | Unity-derived static `nav_msgs/msg/OccupancyGrid`, published by Nav2 `map_server` |
| `/odom` | Unity ground-truth `nav_msgs/msg/Odometry`, same sample as the TF |
| `/tf` | Unity's dynamic `odom -> base_footprint` plus ROS robot transforms |
| `/tf_static` | Static transforms from the ROS description stack |
| `/cmd_vel` | `geometry_msgs/msg/Twist` input to Unity's low-level skid-steer actuator |

If ROS topics exist but stay silent, confirm that Unity is in Play mode, the Editor's ROS connection HUD reports connected, and `ros-tcp-server` is still running.

### Manual base-controller smoke test

For a Unity-only test drive, select the `MobileManipulator` root and enable
`Skid Steer Keyboard Teleop > Enable Keyboard Teleop`. Click the Game view, then use:

- `W/S` or `Up/Down`: forward/reverse
- `A/D` or `Left/Right`: positive/negative ROS yaw
- `Space`: command a stop

Keyboard teleop is disabled by default. While enabled it deliberately overrides `/cmd_vel`, but
the same actuator clamps, acceleration limits, and wheel-speed saturation still apply. Disabling
the checkbox immediately returns command ownership to `/cmd_vel`; an old ROS command must still
pass the existing 0.5 s watchdog.

The same root has `Arm Actuator Controller`, which automatically captures and holds the six arm
joints at Play startup with gravity enabled. Keep it enabled when ROS arm control runs; it is the
physical actuator used by ros2_control. The temporary `Arm Joint Hold Controller` has been removed
from this scene. See [the arm controller document](unity-arm-controller.md).

The `RobotThirdPersonCamera` provides three views. Press `C` to cycle through them:

1. `Orbit`: follows `base_link`; scroll to zoom and hold the right mouse button to orbit.
2. `Rear Left Chase`: a close GTA-style view from behind the robot's left side, aimed across the
   left wheel pair.
3. `Payload First Person`: mounted just above the centre of `PayloadPanel`, aimed along its local
   forward axis and rotating rigidly with it.

Press `F` from any view to return to and recenter the orbit view. Nearby scene geometry
automatically shortens the external camera boom so walls do not hide the robot.

#### ROS command smoke test

Run these commands one at a time from a sourced container terminal. Stop each publisher with `Ctrl-C`; the Unity actuator also starts braking when `/cmd_vel` is silent for 0.5 s.

```bash
# Forward
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.2}, angular: {z: 0.0}}"

# Reverse
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: -0.2}, angular: {z: 0.0}}"

# Counter-clockwise rotation in ROS FLU coordinates
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.4}}"

# One-metre nominal radius arc
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.2}, angular: {z: 0.2}}"
```

The command topic is intentionally generic: a manual publisher, Nav2 controller, or future MPC/QP may publish the same Twist without changing Unity. Only one of them may publish at a time ([ADR 0006](adr/0006-base-command-ownership.md)); check before any experiment:

```bash
ros2 run mobile_manipulator_navigation check_cmd_vel_ownership                           # no publisher expected
ros2 run mobile_manipulator_navigation check_cmd_vel_ownership --expect collision_monitor  # full Nav2 chain
``` For ROS tests, leave keyboard teleop disabled. Keep the arm actuator enabled during both Unity-only HOLD and ROS control.

Controller equations, parameters, measured commissioning results, and the reproducible test matrix are in [the skid-steer controller document](unity-skid-steer-base-controller.md).

To confirm the relevant TCP listeners from inside the container:

```bash
lsof -nP -iTCP:10000 -sTCP:LISTEN
lsof -nP -iTCP:9090 -sTCP:LISTEN
lsof -nP -iTCP:6080 -sTCP:LISTEN
```

## Package command reference

### `mobile_manipulator_description`

Use with Unity, without RViz:

```bash
ros2 launch mobile_manipulator_description simulation.launch.py
```

Use with Unity and RViz:

```bash
ros2 launch mobile_manipulator_description simulation_rviz.launch.py
```

The package also has a standalone model-inspection launch:

```bash
ros2 launch mobile_manipulator_description display.launch.py
```

`display.launch.py` starts its own joint-state GUI and RViz. It is for inspecting the URDF, not for running alongside the active Unity simulation.

### `mobile_manipulator_control`

After Unity enters Play and `/arm/state` is fresh, run in a sourced container terminal:

```bash
ros2 launch mobile_manipulator_control arm_control.launch.py
```

This starts `controller_manager`, `arm_controller` (JointTrajectoryController), and
`arm_joint_state_broadcaster`. Keep the existing description launch running. The arm control
launch publishes its augmented model on `/arm/robot_description` without publishing TF.
`/joint_states` remains Unity's ten-joint stream; broadcaster output is local to
`/arm_joint_state_broadcaster/joint_states`.

A bounded +0.05 rad trajectory, independently of MoveIt:

```bash
ros2 run mobile_manipulator_control arm_experiment --joint shoulder_pan_joint --delta 0.05 --duration 4
# Test cancellation with an explicit stop request after two wall-clock seconds:
ros2 run mobile_manipulator_control arm_experiment --joint shoulder_pan_joint --delta 0.2 --duration 10 --cancel-after 2
```

Only one action/command source should own the arm. Inspect obstacles and payload clearance
before any experiment. Stop this launch before exiting Play; restart it after every simulation
clock reset or hardware feedback fault. Unity continues finite-torque HOLD when the command
stream stops. Configuration, measured performance, logging, and the complete test matrix are
in [the arm controller document](unity-arm-controller.md).

For the complete 3 kg payload, level-extension and 1.05 m gate tests, use the host
runner and [qualification procedure](experiments/arm-controller/qualification/README.md#reproduce).
It requires a fresh active manager and teleports the stopped robot to declared
simulation fixtures before bounded physical motion. The report includes failed
low-frame-rate stress trials and the limits to use when starting planner work.

### ROS-TCP endpoint (`unity_control_endpoint`)

The project alias is convenient in an interactive Dev Container terminal:

```bash
ros-tcp-server
```

Its expanded form is:

```bash
ros2 run mobile_manipulator_control unity_control_endpoint --ros-args \
  -p ROS_IP:=0.0.0.0 \
  -p ROS_TCP_PORT:=10000
```

### `clearpath_gz` and Gazebo

Clearpath Gazebo is an **alternative simulator**, not part of the normal Unity run. Do not run it for the same robot at the same time as Unity unless topic namespaces and simulation ownership have first been isolated.

The launch also requires a valid Clearpath `robot.yaml` under a setup directory. The current container does not have `$HOME/clearpath/robot.yaml`, so this stack is not currently configured for this project. Once a valid configuration is deliberately added, the complete upstream launch form is:

```bash
ros2 launch clearpath_gz simulation.launch.py \
  setup_path:="$HOME/clearpath" \
  world:=warehouse \
  use_sim_time:=true \
  rviz:=false \
  auto_start:=true \
  generate:=true \
  x:=0.0 \
  y:=0.0 \
  z:=0.3 \
  yaw:=0.0
```

Available worlds are `construction`, `office`, `orchard`, `pipeline`, `solar_farm`, and `warehouse`.

### Nav2 and MoveIt 2

The project now has a validated static-map and global-planner launch:

```bash
ros2 launch mobile_manipulator_navigation global_planning.launch.py
```

The full Phase 1 navigation stack is `navigation.launch.py` (above) and the Phase 2 arm planning is
`manipulation.launch.py` (MoveIt with known geometry); lidar-to-planning-scene filtering (Octomap) is
the next scene source. Stock demo launches should not be treated as the thesis system.

## Shutdown and restart

Stop each ROS launch, endpoint, and bridge with `Ctrl-C`, then exit Unity Play mode. The `novnc` command has already returned because its helper processes run in the background; they stop with the container. VS Code's normal **Reopen Folder Locally** or window close stops the Compose service because the Dev Container uses `shutdownAction: stopCompose`.

If a later session finds Docker stopped, start Docker Desktop and use **Dev Containers: Reopen in Container** again. The ROS build, install, log, and `ccache` data are persisted in named Docker volumes.

## Run Unity automated

```bash
unity open motion-planning-sim --args "-automated"
unity open "$PWD/motion-planning-sim" --args "-automated"
```
