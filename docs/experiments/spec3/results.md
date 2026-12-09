# Spec 3: the MuJoCo ROS 2 bridge — results

Design: [2026-12-09-mujoco-ros2-bridge-design.md](../../superpowers/specs/2026-12-09-mujoco-ros2-bridge-design.md).
Plan: [2026-12-09-mujoco-ros2-bridge.md](../../superpowers/plans/2026-12-09-mujoco-ros2-bridge.md). Branch
`spec3-ros-bridge`.

Spec 3 checks that things work; it collects no statistics (the user's ruling, 2026-12-09). Each cell runs once with
seed 1. The final baseline run produces B1-B4's numbers on better hardware.

**Summary.** The real Nav2, MoveIt and collision monitor run on the MuJoCo plant through the bridge: B1 and B2 on four
cells (checkpoint 1), B3 and B4 with the arm through ros2_control (checkpoint 2), and F2 + B5 run as a ROS node with
the same outcome as in process on four cells (checkpoint 3). No run touched anything; the bridge kept up at 1x on every
run (and B1 at 2x and 3x: 36.4 and 36.6 s against 36.0 s). Every failure is a baseline's own: B1's DWB abort near the
chicane's goal and B2's MPPI overshoot (as in Unity), and B3/B4's stall at door B (a plant-vs-Unity difference).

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
- The stack kept up on every run: no stall, at most 0.21 % late steps, achieved factor 1.0, no missed controller loop.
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
- Unlike checkpoint 1, the controller server missed its loop rate 4 times in each mission run (B3, B4 and B3's seed 2;
  lowest 14.3, 16.7 and 12.5 Hz against its 20 Hz), with MoveIt running beside Nav2; the bridge itself kept up. A load
  to watch on the final run's machine.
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

## Checkpoint 3: F2 + B5 as a ROS node (the cross-check)

**What runs.** `framework_node` runs the same session code as `plant_campaign` (F2, B5, the lattice router, the
worker policy, the stop check; perception in the perceived condition) on a `RosPlant`: the state from the bridge's
`/odom` and `/joint_states` at each step's end, scans from `/livox/lidar`, the movers from `/scenario/movers` at their
own stamps; `/cmd_vel` straight to the bridge (no collision monitor, as in process) and the arm stream to the real JTC.
The bridge runs at 0.05x real time so the inline medium solve costs less than one B5 cycle of sim time.
`tools/plant/ros_crosscheck.sh` runs each cell in process (`plant_campaign`) and then through ROS, with the same
options (`--mode realistic --routes lattice --stop-check --seed 1`, plus `--perception perceived --lidar
--scan-decimation 100`).

**The runs** (`experiment_runs/spec3/crosscheck`; clearance and contacts from ground truth: the in-process summary, the
bridge's `plant_truth.json`):

| Cell | Condition | Reached (in process / ROS) | Time (s) | Smallest clearance (m) | Contact ticks | Late steps (ROS) |
|---|---|---|---|---|---|---|
| `v2_open_yard_nav` | given | yes / yes | 46.26 / 46.52 | 1.720 / 1.721 | 0 / 0 | 0 of 2326 |
| `v2_door_105_nav` | given | yes / yes | 54.34 / 53.32 | 0.084 / 0.105 | 0 / 0 | 0 of 2666 |
| `v2_worker_crossing_nav` | given | yes / yes | 40.10 / 40.08 | 1.041 / 1.047 | 0 / 0 | 0 of 2004 |
| `v2_open_yard_nav` | perceived | yes / yes | 46.26 / 46.54 | 1.720 / 1.714 | 0 / 0 | 0 of 2327 |

**Reading.**
- The same outcome and end (`goal_reached`) in every cell, times within 1.02 s, smallest clearances within 0.021 m,
  no contact. On the worker crossing the worker walked its 6 m and finished in both paths, and the smallest true
  distance to it was 1.041 / 1.047 m. The ROS path does not change the result on these cells; the runs are not
  identical (the arm goes through the real JTC, ROS timing, instant scans over ROS against sweep scans in process).
- In process the runs went 3.4-5.4x real time (one job on the Mac); through ROS 0.05x, by design.
- Not identical, as expected: on `v2_door_105_nav` the two paths passed the door on different sides (in process right,
  no switch; through ROS left, one switch), both reaching without contact.
- What the four runs do not cover: the perceived open yard has no unknown obstacle and no mover (it checks the scan path
  and that nothing phantom appears, not detection); no run exercised the worker policy's holds, detours or back-offs,
  a mission cell, a goal script, a route invalidation, a failure or a contact, a real-time factor above 0.05, or a
  seed other than 1. The claim is the narrow one: the ROS path runs the framework and gives the same outcome on these
  cells.
- Two findings on the way, both fixed test-first before these runs: the review of Tasks 5-6 found the given
  condition's mover velocity built from the session's 50 Hz cycles instead of the 20 Hz samples' stamps (C1), and the
  session reading a state 10-20 ms older than its time (I1); the first cross-check run of the worker crossing then
  ended in a segmentation fault (the ROS plant's empty mover-clearance list, read per mover by the session's worker
  statistics; 866ad749). After the fixes an 8 s smoke ended 7 mm and 0.002 rad from the in-process run (before I1:
  0.016 rad).

## The whole-branch review (2026-12-10)

An independent review of the whole branch found 4 Critical, 9 Important and 7 Minor findings; all were checked against
the code, one (the framework node's clock frozen without its default group spun) did not hold (Jazzy's time source has
its own /clock thread by default), and the rest were fixed test-first (commits a3ba9ea4 to 2aec9861 and the records).
The ones that would have bitten: a spin thread stopped before it spun hung the bridge and the ROS plant on an early
signal; a scan stamped after the session's time killed the framework node when the bridge ran ahead; the table script
(`summarize_nav_runs.py`) scored plant runs with contacts as clean passes; the runner called macOS's sysctl
unguarded, which fails on Windows; a torn read could zero a worker's velocity over ROS; the arm kept its feedforward on
a non-finite command or a deactivation; a non-finite `/cmd_vel` reached MuJoCo; the truth file was not written
atomically. The final run's open questions it raised are in the roadmap's decision-log follow-up and ADR 0024.

Verification after the fixes: reference logs EQUAL 9 of 9; suites plant 153, plant_ros 67, control 22, tools 104;
B1 on `v2_open_yard_nav` reached in 35.9 s (no contact, no late step); B3 on `v2_door_105_mission` as before (the
reconfiguration through the JTC, the stall at door B); the cross-check again on the cells whose ROS paths changed:
`v2_worker_crossing_nav` given 40.10 / 40.12 s, `v2_open_yard_nav` perceived 46.26 / 46.34 s, the same outcomes,
no contact.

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
| Through ROS the given condition's mover velocity alternated between 0 and 2.5x the true speed (review C1) | the 20 Hz samples were fed at every 50 Hz cycle's time | fed at their own stamps; a wrong mover count ignored (77703909) |
| Through ROS the session read a state 10-20 ms older than its time (review I1) | the bridge publishes /clock before that step's state | a step waits for the state stamped at its end (77703909) |
| framework_node crashed on the worker crossing (segmentation fault) | the session reads one mover clearance per mover; the ROS plant gave none | one entry per mover, distances infinite (866ad749) |
| framework_node accepted options without effect over ROS; its summary showed ground truth it did not have (review M5, M6) | plant_campaign's options and summary reused unchanged | refused; truth keys null with a pointer to plant_truth.json (dd73895c) |
| A spin thread destroyed before it spun hung its process (whole-branch C1) | Jazzy's Executor::cancel() does not latch | stop flag checked before spinning, cancel repeated until the thread is out (a3ba9ea4) |
| A scan from the session's future killed framework_node (whole-branch C2) | scans arrive asynchronously; the observation pipeline refuses them | queued until the session reaches them; bad clouds dropped (9187656a) |
| Plant runs with contacts scored as clean passes by summarize_nav_runs.py (whole-branch C3) | it read Unity's contact key only | the plant's contacts and unfinished truth count; plant runs labelled apart (06050667) |
| The runner failed on Windows after each run (whole-branch C4) | macOS's sysctl called unguarded (pre-existing) | macOS only (7e31ca0e) |
| The arm kept its feedforward on a non-finite command or a deactivation (whole-branch I5) | the last target was repeated with its velocity and acceleration | held at rest; the target limited as the JTC model limits its samples (5959a2a3) |
