# Spec 3: the MuJoCo ROS 2 bridge — results

Design: [2026-12-09-mujoco-ros2-bridge-design.md](../../superpowers/specs/2026-12-09-mujoco-ros2-bridge-design.md).
Plan: [2026-12-09-mujoco-ros2-bridge.md](../../superpowers/plans/2026-12-09-mujoco-ros2-bridge.md). Branch
`spec3-ros-bridge`.

Spec 3 checks that things work; it collects no statistics (the user's ruling, 2026-12-09). Each cell runs once with
seed 1. The final baseline run produces B1-B4's numbers on better hardware.

## Checkpoint 1: the bridge, B1 and B2

**What runs.** The real Nav2 stack (`navigation.launch.py`: Smac Lattice, the controller, the velocity smoother, the
collision monitor, the behaviour tree) drives the MuJoCo plant through the bridge, started by
`tools/run_nav_scenario.py --site construction_site_v2 --sim plant --controller dwb|mppi`. Each run starts a fresh
plant stack on its cell (seed 1). The runner's checks passed on every run: both lifecycle managers active, `/cmd_vel`
owned by the collision monitor, the footprint owner and the controller's parameters as configured.

**Interfaces checked** (container smoke, `v2_open_yard_nav`): `/clock` 100.0 Hz, `/odom` 50.0 Hz, `/joint_states`
50.0 Hz in Unity's joint order, `/livox/lidar` 10.0 Hz with 20,000 points per scan in Unity's layout, `map ->
base_footprint` at the cell's start plus the seed's perturbation. Ctrl-C writes `plant_truth.json` finished.

**The runs** (one each; outcome as the navigate task scores it, decision log 2026-10-04; clearance and contacts from
MuJoCo's ground truth over the stack's whole life; late steps: 2 ms steps more than 20 ms behind the wall clock):

| Cell | Baseline | Outcome | Expected | Time (s) | Path (m) | Final error (m / rad) | Smallest clearance (m) | Contact ticks | Loop misses | Achieved factor | Late steps | Stalls | Run |
|---|---|---|---|---:|---:|---|---:|---:|---:|---:|---|---:|---|
| `v2_open_yard_nav` | B1 (DWB) | reached | reached | 36.0 | 10.177 | 0.145 / 0.056 | 1.718 | 0 | 0 | 1.0 | 66 / 44582 | 0 | `20261209T170404Z-v2_open_yard_nav-dwb-plant` |
| `v2_chicane_nav` | B1 (DWB) | aborted | reached | 122.77 | 28.706 | 0.086 / 0.186 | 0.314 | 0 | 0 | 1.0 | 43 / 87938 | 0 | `20261209T170544Z-v2_chicane_nav-dwb-plant` |
| `v2_worker_crossing_nav` | B1 (DWB) | reached | reached | 38.35 | 7.869 | 0.142 / 0.115 | 0.397 | 0 | 0 | 1.0 | 20 / 45748 | 0 | `20261209T170847Z-v2_worker_crossing_nav-dwb-plant` |
| `v2_door_130_nav` | B1 (DWB) | no plan | no plan | 24.21 | 0.0 | 11.662 / 1.571 | - | 0 | 0 | 1.0 | 80 / 38640 | 0 | `20261209T171026Z-v2_door_130_nav-dwb-plant` |
| `v2_open_yard_nav` | B2 (MPPI) | off_goal | reached | 70.65 | 15.817 | 0.748 / 0.199 | 0.221 | 0 | 0 | 1.0 | 76 / 61843 | 0 | `20261209T171308Z-v2_open_yard_nav-mppi-plant` |
| `v2_chicane_nav` | B2 (MPPI) | off_goal | reached | 106.36 | 29.774 | 0.962 / 0.11 | 0.338 | 0 | 0 | 1.0 | 35 / 79730 | 0 | `20261209T171519Z-v2_chicane_nav-mppi-plant` |
| `v2_worker_crossing_nav` | B2 (MPPI) | reached | reached | 68.17 | 18.712 | 0.14 / 0.121 | 0.506 | 0 | 0 | 0.9999 | 32 / 60650 | 0 | `20261209T171806Z-v2_worker_crossing_nav-mppi-plant` |
| `v2_door_130_nav` | B2 (MPPI) | no plan | no plan | 24.17 | 0.0 | 11.662 / 1.571 | - | 0 | 0 | 1.0 | 60 / 38655 | 0 | `20261209T172015Z-v2_door_130_nav-mppi-plant` |

**Reading.**
- The stack kept up on every run: no stall, at most 0.18 % late steps, achieved factor 1.0, no missed controller loop.
  No run touched anything.
- Both baselines behave as the scenario file expects on the open yard (B1), the worker crossing (both) and door A
  (both find no plan in the carry pose, as Unity recorded).
- **B1 on the chicane** reached the goal's position (0.086 m) but stopped turning 0.186 rad short of the 0.15 rad yaw
  tolerance and aborted: 9 × "Resulting plan has 0 poses in it", then "Failed to make progress". This is DWB's
  failure at the goal seen in Unity's Phase 1 runs: `wide_gate_home_nav` with DWB on 2026-10-04 aborted the same way
  (0.134 m / 0.312 rad, 9 × the same error, then "Failed to make progress"). A known baseline fault: explained, not
  fixed.
- **B2 on the open yard and the chicane** ended `off_goal`. On the open yard it passed within 0.15 m of the goal at
  66 s without stopping, overshot by 1.8 m, looped back, and Nav2 reported success at 102 s with the base 0.75 m away
  (the stateful goal checker latched the position at the first pass). Stock MPPI's goal overshoot is a documented B2
  result (roadmap, 2026-09-29: kept untuned, overshoot reported; scored `off_goal` since 2026-10-04: Unity's Phase 1
  rerun had MPPI at 12/24, 11 failures `off_goal`). Its long paths (15.8 m for a 10 m drive, 18.7 m for 8 m) are the
  same behaviour. A known baseline fault: explained, not fixed.

## Checkpoint 2: the arm through ros2_control, B3 and B4

**What runs.** The bridge hosts the arm's controller manager (`controllers.yaml`: the JTC and the joint state
broadcaster) and steps its read, update and write every 20 ms of sim time in the physics loop; `MujocoArmSystem` hands
the JTC's command to the plant's arm servo after the profile's 30 ms arm command delay. `arm_control.launch.py
plant_hardware:=true` starts only the description topic and the spawners. Every plant run now holds the arm with the
real JTC, as Unity's runs had arm control active.

**Smoke** (`v2_open_yard_nav`): both controllers active; the arm holds 3 s with no drift; a 2 s trajectory of +0.1 rad
on the shoulder lift moves it 0.100 rad, the other joints 0.000; Ctrl-C ends every process cleanly, the truth file
finished.

**The runs** (one each, seed 1):

| Cell | Baseline | Steps | Outcome | Smallest clearance (m) | Contact ticks | Late steps | Stalls | Run |
|---|---|---|---|---:|---:|---|---:|---|
| `v2_door_105_mission` | B3 (RPP, footprint profiles) | drive 20.0 s; MoveIt reconfiguration to vertical carry SUCCESS (motion 2.47 s); drive through door B aborted after 35.2 s, 3.65 m | failed at step 3 | 0.116 | 0 | 3 / 59338 | 0 | `20261209T183120Z-v2_door_105_mission-rpp-plant` |
| `v2_door_105_mission` | B4 (RPP, dynamic footprint) | drive 20.2 s; reconfiguration SUCCESS (motion 2.49 s); drive through door B aborted after 28.4 s, 3.69 m | failed at step 3 | 0.109 | 0 | 7 / 56174 | 0 | `20261209T183326Z-v2_door_105_mission-rpp-dyn-plant` |
| `v2_open_yard_nav` | B1 (DWB), arm held by the JTC | - | reached, 36.0 s, 10.18 m | 1.715 | 0 | 9 / 45078 | 0 | `20261209T183526Z-v2_open_yard_nav-dwb-plant` |

**Reading.**
- The arm path works on the plant: MoveIt plans and the real JTC executes the reconfiguration in both missions, the
  dynamic footprint follows the arm (B4), and nothing touches. B1 is unchanged with the JTC holding the arm.
- **B3 and B4 stall at door B (1.05 m)**, a difference from Unity, where B3 completed this cell in 64.6 s. The first
  drive ends within RPP's 0.15 m goal tolerance 5 cm west of the door's centre line (the plant's base dynamics); the
  third drive's lattice plan does not re-centre (it runs at x 16.221, the door's centre is 16.275); the vertical-carry
  stop zone (the footprint + 0.05 m, half-width 0.435 m) then ends 3.6 cm from the west jamb, under 2 sigma of the
  0.02 m lidar range noise, and the collision monitor holds the base until Nav2 gives up. The mechanism was checked by
  replaying the run's lidar through Nav2's own robot filter: 2-22 jamb points a scan inside the stop zone, and the
  jamb face's points average x 15.748 against the face at 15.75 (sd 0.019 m): no sensor bias, the geometry alone. A
  brittleness of the stock stack in a 1.05 m door, sensitive to where the first drive ends: recorded, not fixed.
- **B3 with seed 2** (the user's request, 2026-12-09; `20261209T185738Z-v2_door_105_mission-rpp-plant-s2`): the same
  outcome. The first drive again ends at x 16.224 (seed 1: 16.225), so the offset is systematic for this approach on the
  plant, not the seed's start perturbation (+-1 mm); the drive through door B aborted after 35.9 s, 3.64 m, no contact.

## Problems and decisions

| Problem | Cause | Resolution |
|---|---|---|
| The run name carried Unity's arm feedforward suffixes (`-gff-mff-bff`) | the suffixes come from Unity-only switches | none on plant runs; their summary keys None (036e5f3d) |
| A failure after the plant stack started left the bridge running (review I1) | the stack stopped only in the task's `finally` | `PlantScope` stops Nav2, MoveIt and the stack on any exit (a0352ad3) |
| An exception in the bridge's loop called `std::terminate` (review I2) | the spin thread was still joinable during unwinding | `SpinThread` cancels and joins on any exit (965585d3) |
| Stalls were hidden from the achieved factor (review I3) | the absolute schedule sprinted sim time to catch up | late steps and stalls counted; the schedule restarts after a stall (9a263bb0) |
| The summary lacked keys spec 5.3 names (review I4) | the truth file's `plant_profile` held the path | `profile`, `plant_profile`, `cell`, `real_time_factor_set`, `sim_time_s`, `host` (fb8415d3) |
| `/joint_states` without velocities (review M4) | the plan said "positions only"; Unity sent velocities | positions and velocities (1613d557) |
| B1 aborted near the chicane's goal | DWB's empty pruned plan at the goal (as in Unity, 2026-10-04) | explained, not fixed (a baseline fault) |
| B2 ended `off_goal` on the open yard and the chicane | stock MPPI's goal overshoot (roadmap 2026-09-29, 2026-10-04) | explained, not fixed (a baseline fault) |
| plant_bridge aborted on Ctrl-C with arm control (exit -6) | the controller manager's statistics thread threw on the shut-down ROS context | the bridge handles SIGINT/SIGTERM by a flag and takes the controller manager down first (db537414) |
| The runner's mission printout read Unity's contact key | the plant's ground truth has other keys | `mission_contact_line` (e9c3975b) |
| The controller wait accepted `inactive` (review I1) | `arm_controller .*active` matches `inactive` | the state column matched (2348664c) |
| A leftover Unity or mock arm stack could sit beside the bridge's controller manager (review I2) | the plant start stopped only its own processes | the plant start stops every arm control (2348664c) |
| A stopped controller left velocity and acceleration in the servo's target (review M1) | the claim ends before the JTC zeroes its command | hold at rest on a stop (3bca3827) |
| B3 and B4 stall at door B | the first drive ends 5 cm off the door's centre line; the 0.05 m stop zone and 0.02 m lidar noise then hold the base | recorded as a plant-vs-Unity difference, not fixed |
