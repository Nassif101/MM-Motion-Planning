# Campaign Revision Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or
> superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Scenario obstacles can be tilted, two or three cells need the wrist joints to pass, one showcase scenario
shows them live in the Unity viewer, and the pipeline and its cell list are frozen for the final baseline run.

**Architecture:** `Box` gains roll and pitch; every consumer that today narrows a box to yaw takes the full rotation
for a tilted box and keeps today's arithmetic for an upright one, so existing results do not move. The tilted cells
are scenario obstacles found with the F2 bench; F2 is measured on them as it is, and tilt seeds are built only if it
misses the bar. The showcase is one more scenario; the viewer draws what the Hello sends.

**Tech Stack:** C++17, Eigen, gtest (colcon, ctest) in the dev container; Python 3 + pytest for tools; the MuJoCo
plant's `plant_campaign` and `medium_bench`; Unity (HDRP) EditMode tests and the PlantViewer player on the host.

**Spec:** [docs/superpowers/specs/2026-12-09-campaign-revision-design.md](../specs/2026-12-09-campaign-revision-design.md)
(approved by the user 2026-12-09; "5.x" below refers to it).

## Global Constraints

- Branch `campaign-revision` (worktree `.worktrees/campaign-revision`), rebased onto main c65e52fa on 2026-12-10,
  after spec 3's merge (design Section 10). Line numbers in this plan are from 8ca7932d; find the symbols again
  (spec 3 moved lines in `session.cpp`). Never commit on main; one commit per task or fix; push and merge only on
  the user's word.
- **Unchanged numbers for upright boxes.** A box with roll = pitch = 0 goes through the arithmetic it goes through
  today. At every task that touches navigation, mpc, medium, perception, plant, campaign or plant_ros:
  `python3 tools/plant/check_reference_logs.py --reference docs/experiments/phase5b/reference_logs.json --repeat 3
  --out experiment_runs/campaign-revision/refcheck-taskN` prints EQUAL x3.
- **The format (5.1).** `roll`, `pitch`, `yaw` in radians, optional, default 0, fixed-axis RPY:
  R = Rz(yaw) Ry(pitch) Rx(roll). The box turns about its centre; centre height = `z + height / 2`.
- Values the spec fixes: the bar 18 of 20 runs without contact; the 4-joint mask at most 2 of 20; ensembles of 20
  seeds; E3's margins 0.05, 0.04, 0.03, 0.02 m on the realistic and the ideal plant.
- Values this plan fixes (the spec leaves them to the builder): `Box` carries `roll` and `pitch` beside `yaw`; the
  Hello field is `"rpy": [roll, pitch, yaw]`, present only for a tilted box; the route map takes the exact floor
  projection of the box's part inside the band 0.02-0.60 m; angles must be finite and within [-pi, pi]; the tilt
  seed's room must beat the others by `tilt_seed_gain_m: 0.02` (Task 7 only).
- **The ensemble condition** (one, 5.2): each tilted cell on its own `route:` (as E3's cells in perception's `gaps`
  set), perceived: `--mode realistic --stop-check --prediction --seed-detail --diagnostics --perception perceived
  --lidar --scan-decimation 100`, with `--kinds f2` or `--kinds b5`. No `--routes lattice` for the cells: a generated
  route may go around a free-standing lane, and the b5 kind has no lattice mode until Task 11. The showcase tour alone uses
  lattice routes (Task 9).
- Container commands as in the spec 3 handoff: `docker exec mm-motion-planning-ma-robot-sim-1 bash -lc "source
  /opt/ros/jazzy/setup.bash && cd /workspaces/mm-motion-planning/ros2_ws && ..."`; build with `MAKEFLAGS=-j3 colcon
  build --executor sequential --packages-select PKG --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo`; `touch` edited
  files inside the container first. The container builds `ros2_ws` of the main checkout: before Task 1, remove the
  worktree, check this branch out in the main checkout and build there. `mobile_manipulator_plant_ros` (spec 3) and
  `mobile_manipulator_manipulation` include the changed headers: rebuild them with Tasks 1 and 2 and keep the
  plant_ros suite green.
- The fanless Mac: long runs under `caffeinate`, never beside Unity Play or another timed run; a running ensemble is
  checked about every 30 minutes and stopped early if a cell goes wrong.
- Process: TDD; one Opus review per task, before that task's long runs; fix its findings, then move on; stop only at
  the checkpoints and for rulings. Problems and decisions go into
  `docs/experiments/campaign-revision/results.md` as they are solved.

## Review Focus

1. **A scenario obstacle with yaw only** (new: scenario obstacles had no yaw). It must behave as a site box with yaw
   does everywhere. Tests in Tasks 1, 2 and 3.
2. **A tilted box whose `z` lies above the route band but whose low corner dips into it,** or below the ground. The
   validation and the route map must use the tilted box's real extent. Tests in Tasks 1 and 3.
3. **Angles that are not numbers, not finite, or beyond [-pi, pi].** The scenario is refused with the obstacle's name.
   Test in Task 1.
4. **A tilted obstacle that is unknown (`known: false`) or moved by a map error.** The plant keeps its tilt, the
   planners are not told, and the perception audit gets its true bounds. Tests in Tasks 2 and 3.
5. **A Hello without `rpy`** (every old log, every upright box) read by the Unity viewer and `view_run.py`. It draws
   as today. Tests in Tasks 4 and 8.

---

## Slice 1: orientation through the data path (5.1)

### Task 1: `Box` and the scenario format

**Files:**
- Modify: `ros2_ws/src/mobile_manipulator_navigation/include/mobile_manipulator_navigation/known_world.hpp`,
  `src/known_world.cpp`, `src/scenario_spec.cpp` (`kObstacleKeys`, `obstacle_problems`, `box_points`),
  `config/scenarios.yaml` (the header's obstacle paragraph), `tools/run_nav_scenario.py` (`check_plant_spec` for
  `--sim plant`; the Unity path before `scenario_obstacle`)
- Test: `ros2_ws/src/mobile_manipulator_navigation/test/test_known_world.cpp`, `test_scenario_spec.cpp`,
  `tools/test_run_nav_scenario.py`

**Interfaces (Produces):**
```cpp
struct Box { std::string name; Eigen::Vector3d center, size; double yaw = 0.0; double roll = 0.0, pitch = 0.0; };
bool tilted(const Box & box);                 // roll != 0 || pitch != 0
Eigen::Matrix3d rotation(const Box & box);    // upright: exactly AngleAxisd(yaw, UnitZ); tilted: Rz(yaw) Ry(pitch) Rx(roll)
Eigen::Vector3d half_extent(const Box & box); // |R| * size / 2: the box's axis-aligned half size in the map frame
```
`scenario_box` reads optional `roll`, `pitch`, `yaw`.

- [ ] **Step 1: failing tests.**
```cpp
TEST(KnownWorld, AnUprightBoxRotatesExactlyAsToday) {
  Box b{"b", {1, 2, 3}, {2, 0.2, 0.2}, 0.7};
  EXPECT_FALSE(tilted(b));
  EXPECT_EQ(rotation(b), Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()).toRotationMatrix());  // bitwise
}
TEST(KnownWorld, APitchedBoxHasItsMapFrameExtent) {
  Box b{"b", {0, 0, 1}, {2, 0.2, 0.2}, 0.0, 0.0, 0.3};
  EXPECT_TRUE(tilted(b));
  EXPECT_NEAR(half_extent(b).x(), 0.98489, 1e-5);
  EXPECT_NEAR(half_extent(b).y(), 0.1, 1e-12);
  EXPECT_NEAR(half_extent(b).z(), 0.39105, 1e-5);
  EXPECT_NEAR((rotation(b) * Eigen::Vector3d::UnitX()).z(), -std::sin(0.3), 1e-12);  // +pitch: the +x end goes down
}
TEST(KnownWorld, AScenarioObstacleReadsRollPitchYaw)   // {.., "roll": 0.2, "pitch": -0.1, "yaw": 1.0}; absent keys: 0
TEST(ScenarioSpec, AnObstacleMayCarryRollPitchAndYaw)  // resolve() accepts; an unknown key is still refused
TEST(ScenarioSpec, AnAngleMustBeFiniteAndWithinPi)     // "roll": "x", nan, 3.2 -> a problem naming the obstacle
TEST(ScenarioSpec, ATiltedObstaclesLowCornerCountsForTheBaseBand)
  // z 0.60, height 0.2, size_x 2, pitch 0.3 over a wall cell: its low end is at 0.60 + 0.1 - 0.391 < 0.60, so the
  // free-space rule applies and the scenario is refused; the same box with pitch 0 is accepted
TEST(ScenarioSpec, AYawedObstaclesOutlineIsRotated)    // size 2 x 0.2, yaw pi/2 beside a wall: accepted where the
                                                       // unrotated outline would touch the wall, and the reverse
```
The runner: `test_a_tilted_or_yawed_obstacle_is_refused` (both backends; the message names the scenario and the
obstacle; an upright scenario runs as before).
- [ ] **Step 2:** run them; they fail to compile or fail.
- [ ] **Step 3:** implement. `box_points` samples the box's top and bottom faces at the spacing, rotated and
  projected; `above_base_band` becomes `center.z - half_extent.z >= kBaseBandTop`; the lowest point must be >= 0.
- [ ] **Step 4:** the navigation suite passes; the reference logs are EQUAL x3.
- [ ] **Step 5:** commit.

### Task 2: the planner world and the plant

**Files:**
- Modify: `mobile_manipulator_mpc/src/world.cpp` (`World::set_static`), `include/.../world.hpp` (the comment "yaw
  only for known boxes"); `mobile_manipulator_plant/include/mobile_manipulator_plant/types.hpp` (`SceneBox`),
  `src/model_builder.cpp` (`set_box`, `same_box`, the scenario geoms); `mobile_manipulator_campaign/src/scenario_setup.cpp`
- Test: `mobile_manipulator_mpc/test/test_world.cpp`; `mobile_manipulator_plant/test/test_site_model.cpp`,
  `test_lidar.cpp`; `mobile_manipulator_campaign/test/test_scenario_setup.cpp`, `test_distance_agreement.cpp`

**Interfaces:** Consumes `rotation(box)`, `tilted(box)`. Produces `SceneBox { name, center, size, yaw, roll = 0.0,
pitch = 0.0 }`; `set_box(mjsGeom *, center, size, yaw, roll, pitch)` writes today's z-quaternion when roll = pitch = 0.

- [ ] **Step 1: failing tests.**
```cpp
TEST(World, ATiltedStaticBoxKeepsItsRotation)
  // set_static({{"beam", {0,0,1}, {2,0.2,0.2}, 0, 0, 0.3}}): statics()[0].pose.linear() == rotation(box);
  // static_bounds()[0] spans center -+ half_extent(box)
TEST(SiteModel, ATiltedScenarioBoxIsATiltedGeom)       // geom scenario/beam: quat == Quaterniond(Rz Ry Rx) up to sign
TEST(SiteModel, AnUprightScenarioBoxKeepsItsQuaternion) // quat == {cos(yaw/2), 0, 0, sin(yaw/2)} bitwise
TEST(Lidar, ARayMeetsATiltedBoxOnItsTiltedFace)
  // a vertical ray down at x = 0.5 on the pitched beam above: range to z = 1 - 0.5 tan(0.3) + 0.1 / cos(0.3), 1e-6
TEST(ScenarioSetup, CopiesRollAndPitch)                 // also for an unknown obstacle and with a map error on it
TEST(DistanceAgreement, ATiltedScenarioBox)             // the plant's and the collision model's panel-to-box distance
                                                        // agree as the existing cases do, on a tilted box
```
- [ ] **Step 2:** run; fail. **Step 3:** implement (`set_static`: `pose.linear() = rotation(box)`).
- [ ] **Step 4:** the mpc, plant, campaign and plant_ros suites pass (the bridge and `RosPlant` build their plant
  from the same `scenario_setup`); the reference logs are EQUAL x3. **Step 5:** commit.

### Task 3: the route map and perception

**Files:**
- Modify: `mobile_manipulator_campaign/src/routing_inputs.cpp` (`in_route_band`, `rasterize`, the `additions`
  metadata), `src/session.cpp` (the hidden-obstacle audit's half extents); `tools/plant/plant_campaign.py`
  (`route_additions`); `mobile_manipulator_perception/include/.../map_subtraction.hpp`, `src/map_subtraction.cpp`
- Test: `mobile_manipulator_campaign/test/test_routing_inputs.cpp`, `test_perception_session.cpp`;
  `tools/plant/test_plant_campaign.py`; `mobile_manipulator_perception/test/test_map_subtraction.cpp`

**Interfaces:** Consumes Task 1's helpers. No new public names. `MapSubtraction::Known` keeps `cos_yaw`, `sin_yaw`
for upright boxes and gains a rotation used only when the box is tilted.

- [ ] **Step 1: failing tests.**
```cpp
TEST(RoutingInputs, ATiltedBoxMarksOnlyItsPartInsideTheBand)
  // a 4 m beam, centre z 1.0, pitch 0.3 along x: cells under its low end (z <= 0.60) are Occupied, cells under its
  // high end are not; with pitch 0 at z 1.0 the grid and its revision are unchanged
TEST(RoutingInputs, AnUprightAdditionKeepsItsMetadata)   // no "roll"/"pitch" keys; a tilted one has both
TEST(MapSubtraction, ATiltedBoxExplainsItsOwnSurface) {
  MapSubtraction m({{"beam", {0, 0, 1}, {2, 0.2, 0.2}, 0.0, 0.0, 0.3}}, 0.05);
  EXPECT_NEAR(m.distance({0.88933, 0.0, 0.82956}), 0.0, 1e-4);   // on the tilted top face
  EXPECT_NEAR(m.distance({0.9, 0.0, 1.1}), 0.2615, 1e-3);        // where the upright box's top face would be
}
TEST(PerceptionSession, ATiltedKnownBoxLeavesNoPerceivedBoxes)
  // a perceived session on a scenario with one tilted known box in view, standing: no perceived box near it
TEST(PerceptionSession, TheAuditBoundsATiltedHiddenBoxByItsExtent)   // known: false; bounds == half_extent
```
```python
def test_a_tilted_obstacle_joins_the_route_additions_by_its_low_corner():  # z 0.7, height 0.2, size_x 2, pitch 0.3
```
- [ ] **Step 2:** run; fail.
- [ ] **Step 3:** implement. The tilted polygon: the box's corners inside the band plus the points where its twelve
  edges cross z = 0.02 and z = 0.60, projected to the floor, as a convex hull in counter-clockwise order (the
  existing `intersects` takes a convex polygon). The Python copy computes the same low and high point.
- [ ] **Step 4:** the campaign and perception suites and `pytest -q tools/plant` pass; the reference logs are EQUAL
  x3. **Step 5:** commit.

### Task 4: the Hello, the protocol, the MuJoCo viewer

**Files:**
- Modify: `mobile_manipulator_campaign/src/session.cpp` (the Hello's `boxes`),
  `docs/experiments/mujoco-plant/stream-protocol.md` (`boxes`), `tools/plant/view_run.py`
- Test: `mobile_manipulator_campaign/test/test_session.cpp`, `tools/plant/test_view_run.py`

- [ ] **Step 1: failing tests.** `TEST(Session, TheHelloCarriesRpyOnlyForATiltedBox)`: a scenario with one upright
  and one tilted box: the upright entry has exactly the keys `name, center, size, yaw`; the tilted one also
  `rpy == [roll, pitch, yaw]`. `test_a_tilted_box_is_drawn_tilted` and `test_a_hello_without_rpy_draws_as_before`
  (the geom's quaternion).
- [ ] **Step 2:** run; fail. **Step 3:** implement. **Step 4:** suites pass; reference logs EQUAL x3.
- [ ] **Step 5: the end-to-end probe.** A temporary scenario with one tilted box, one `plant_campaign` run in the
  ensemble condition: the run reaches its goal, the log shows no perceived box at the tilted box, and
  `view_run.py` shows it tilted. Record the command and the outcome in `results.md`; do not keep the scenario.
- [ ] **Step 6:** commit. **Opus review of Tasks 1-4** (one review for the slice: the tasks are one data path); fix
  its findings.

---

## Slice 2: the tilted cells (5.2)

### Task 5: the cells, by the bench

**Files:**
- Modify: `ros2_ws/src/mobile_manipulator_navigation/config/scenarios_site_v2.yaml` (the tilted cells, each with its
  own `route:`), `mobile_manipulator_medium/src/medium_bench.cpp` (`geometry`: the passage span from
  `half_extent`, if it still reads `size_x`/`size_y`)
- Create: `docs/experiments/campaign-revision/corpus_tilt.json` (entries `{"cell", "scenario", "synthetic": true}`,
  as `corpus_e3_tight.json`), `docs/experiments/campaign-revision/results.md`
- Test: the scenario file's existing validation test; `tools/plant/test_final_corpus.py` (started here: every corpus
  cell names a scenario of the file)

The cells (5.2): `v2_tilt_beam_nav` (an inclined beam in a confined lane), `v2_tilt_gap_nav` (a leaning gap in a
confined lane), `v2_tilt_compound_nav` (roll and pitch together; dropped if it cannot be built). A confined lane
leaves less than the side swing's 1.3 m beside the robot. Each cell stands on free ground where the showcase can
hold all of them with clear approaches (5.3); record the chosen places. Place each passage as the only way to the
ground behind it (a bay closed on its other sides by site walls or by the cell's own boxes), and check with one
lattice route request that a generated route goes through it: the showcase drives on generated routes.

- [ ] **Step 1:** check that `medium_4joint.yaml` differs from `medium.yaml` only in `arm_joints` and `segments`
  (ignoring comments); bring it in line first if not, as its own commit.
- [ ] **Step 2:** author one cell. Validate it three ways and record the numbers in `results.md`:
  1. `medium_bench geometry --scenario NAME`: every qualified pose (`carry`, `vertical_carry`,
     `vertical_carry_right`, `fold`, `fold_back`, `level_extension`) leaves less room than the 0.05 m margin.
  2. `medium_bench synthetic --scenario NAME --joints 6`: feasible plans through the passage.
  3. `medium_bench synthetic --scenario NAME --joints 4`: none.
  Adjust the geometry until all three hold. If the six-joint bench never finds a plan from today's seeds, try it
  with `--config` naming a copy of `medium.yaml` whose `seeds` add `carry+wrist_1_joint:0.5` and `:-0.5`: a plan then
  means the cell is valid and Task 7 will be needed.
- [ ] **Step 3:** repeat for the other cells. A cell that cannot be made valid is dropped and reported.
- [ ] **Step 4:** the scenario validation test and `pytest -q tools/plant` pass; commit.

### Task 6: the ensembles

**Files:**
- Create: `docs/experiments/campaign-revision/ensembles.sh` (sets `f2`, `j4`, `b5`, in the style of
  `phase5c/ensembles.sh`), `tools/plant/tilt_report.py`, `tools/plant/test_tilt_report.py`

**Interfaces (Produces):** `tilt_report.py RUN_DIR... --scenario NAME`: per run, at the base pose nearest the
passage's centre: pan, wrist_1, wrist_2 and the panel normal's roll and pitch in the base frame, by forward
kinematics on the URDF's axes (pan z, lift y, elbow y, wrist_1 z, wrist_2 y, wrist_3 z).

- [ ] **Step 1: failing tests.** `test_carry_is_level` (roll and pitch 0 within 1e-6 at `carry`),
  `test_vertical_carry_is_a_quarter_roll` (|roll| = pi/2), `test_a_forearm_roll_tilts_the_panel_sideways`
  (`carry` with wrist_1 + 0.5: |roll| > 0.3, the pan still 0).
- [ ] **Step 2:** implement; `pytest -q tools/plant/test_tilt_report.py` passes; commit.
- [ ] **Step 3: Opus review of Tasks 5 and 6**, before the ensembles; fix its findings.
- [ ] **Step 4: smokes,** one seed per cell and set; then the ensembles under `caffeinate`, seeds 1-20, all in the
  ensemble condition: `f2`, `j4` (`--kinds f2 --medium-config
  ros2_ws/src/mobile_manipulator_medium/config/medium_4joint.yaml --tag j4`), `b5` (`--kinds b5`).
- [ ] **Step 5: judge.** Per cell: `f2` reached without contact in at least 18 of 20, and `tilt_report.py` shows the
  roll with the pan near 0 at the passage; `j4` reached in at most 2 of 20 (more: back to Task 5 once, then drop the
  cell); `b5` recorded. Tables into `results.md`.
- [ ] **Step 6: the gate.** Every cell at the bar: skip Task 7 and record "no tilt seeds needed". Otherwise Task 7.

### Task 7 (only if Task 6's gate says so): tilt seeds

**Files:**
- Modify: `mobile_manipulator_medium/config/medium.yaml` and `medium_4joint.yaml` (`passage.tilt_seeds`,
  `passage.tilt_seed_gain_m`), `src/medium_config.cpp`, `include/.../problem.hpp` (the config fields),
  `src/planner.cpp` (beside the edge-seed rule, about line 655)
- Test: `mobile_manipulator_medium/test/test_planner.cpp`, the config test

**Interfaces (Produces):** config `passage.tilt_seeds: [names]` (default `[]`: today's behaviour) in the form
`pose+joint:offset`; `passage.tilt_seed_gain_m: 0.02`. Rule: in front of a passage, a tilt seed joins the cycle's
pose seeds only if its `passage_room` exceeds the best room of the comfort pose and every other offered pose by the
gain. `medium_4joint.yaml` keeps `tilt_seeds: []`.

- [ ] **Step 1: failing tests.** `TiltSeedsAreOfferedOnlyWhereTheirRoomBeatsTheOthers`: an inclined beam in a lane
  (offered); an upright 1.05 m door (not offered); no passage (not offered). `AnEmptyTiltSeedListChangesNothing`:
  the seed rows of a planning cycle equal those without the field. `ATiltSeedOnAnUnplannedJointIsRefused`.
- [ ] **Step 2:** run; fail. **Step 3:** implement; tune the offsets on the tilted cells with the bench.
- [ ] **Step 4:** the medium suite passes; the reference logs are EQUAL x3 with the shipped list; commit.
- [ ] **Step 5: Opus review;** then Task 6's Steps 4-5 again, plus the `controls` set of
  `phase5c/ensembles.sh` with a count of tilt seeds offered there (expected 0, from the seed rows).

**Checkpoint 1 (stop for the user):** the cells and their places, the three ensembles' tables, any dropped cell,
whether seeds were needed, and whether the plan flips between a tilted and an untilted candidate (the label
question, 5.2). Shut down Docker afterwards.

---

## Slice 3: the showcase and the viewer (5.3)

### Task 8: the viewer draws tilted boxes

**Files:**
- Modify: `motion-planning-sim/Assets/Scripts/Runtime/ROS/RosMapPose.cs`,
  `Assets/Scripts/Viewer/Unity/PlantEnvironmentView.cs`, `Assets/Scripts/Viewer/Editor/PlantViewerSetup.cs` (the
  scenario boxes' material, if it is assigned there)
- Test: `Assets/Tests/EditMode/RosMapPoseTests.cs`, a new `Assets/Tests/EditMode/Viewer/PlantEnvironmentViewTests.cs`

**Interfaces (Produces):** `public static Quaternion RosMapPose.ToUnityRotation(double rosRoll, double rosPitch,
double rosYaw)`: the ROS rotation Rz Ry Rx with ROS x = Unity z, ROS y = -Unity x, ROS z = Unity y. Build it from the
rotated ROS x and z axes with `Quaternion.LookRotation(forward, up)`.

- [ ] **Step 1: failing tests.** `RpyWithZeroRollAndPitchEqualsTheYawRotation` (angle to `ToUnityRotation(yaw)` below
  1e-4 degrees for yaw 0, 0.7, -2.0); `APositivePitchLowersTheForwardEnd` (`q * Vector3.forward` has y =
  -sin(0.3)); `APositiveRollLowersTheRightSide` (`q * Vector3.right` has y = -sin(0.3): Unity's right is ROS -y, and
  Rx lifts ROS +y); `ATiltedHelloBoxIsDrawnTilted` and `AHelloBoxWithoutRpyIsDrawnAsBefore`
  (a JObject hello into `ApplySession`); `ScenarioBoxesShareOneMaterial`.
- [ ] **Step 2:** run in the Editor's test runner (`unity` CLI); fail. **Step 3:** implement; no collider, no ROS,
  physics or sensor component enters the scene (the existing `ViewerSceneContractTests` stay green).
- [ ] **Step 4:** EditMode tests pass; commit.

### Task 9: `v2_showcase` and the tour

**Files:**
- Modify: `scenarios_site_v2.yaml` (`v2_showcase`), `docs/running-the-stack.md` (the plant viewer section)
- Create: `docs/experiments/campaign-revision/showcase_goals.json` (a goal script, the form lattice cells' `goals`
  take), an entry for it in `corpus_tilt.json` or its own one-cell corpus
- Test: `tools/plant/test_final_corpus.py`

- [ ] **Step 1: failing test.** `test_the_showcase_holds_each_tilted_cell_exactly`: every obstacle of each tilted
  cell appears in `v2_showcase` with the same fields (the name may carry the cell's prefix).
- [ ] **Step 2:** author `v2_showcase`: the tilted passages as in their cells, plus one tight gap, one low beam, the
  unknown pallet and one worker, each where it fits, approaches and exits clear of one another; a start pose in the
  middle. The goal script visits a point behind every passage. The scenario validation and the test pass; commit.
- [ ] **Step 3: Opus review of Tasks 8 and 9;** fix its findings.
- [ ] **Step 4: the tour.** One run of the goal script on lattice routes (`--routes lattice`, realistic, perceived,
  lidar, stop check): every goal reached, no contact, every route through its passage. Keep the log under `docs/reviews/campaign-revision/` and name it in
  `results.md`. A goal that fails is a finding: fix the layout, not the pipeline, unless a tilted cell shows the
  same failure.
- [ ] **Step 5:** rebuild the player (`unity command build_plant_viewer_player`), start `plant_demo_server --mode
  realistic --routes lattice --lidar`, run the tour once in the player (`-scenario v2_showcase`), then stop Play
  and the server.

**Checkpoint 2 (stop for the user):** the user drives the showcase in the player. Shut down Docker and Unity
afterwards.

---

## Slice 4: the measurement, B5 alone on generated routes, the final list, the freeze (5.4 to 5.7)

### Task 10: E3's measurement on the tilted cells

**Files:**
- Create: `docs/experiments/campaign-revision/e3_tilt.sh` (from `docs/experiments/execution-fixes/e3_ensembles.sh`:
  the same margins, tags `m050 ... m020` and `i050 ... i020`, row traces, on `corpus_tilt.json`),
  `docs/experiments/campaign-revision/e3_tilt_sweep.md` and `e3_tilt_cp1_m050.md` (generated)

- [ ] **Step 1:** write the script; one smoke run per mode. **Opus review** of the script against E3's
  (`e3.md` "CP1"), before the sweep.
- [ ] **Step 2:** the sweep under `caffeinate` (cells x 4 margins x 2 modes x 20 seeds).
- [ ] **Step 3:** `margin_sweep.py`, `margin_analysis.py report` and `margin_cp1.py gather` / `report` as in
  `e3.md` (lines 192-193 and 321-322 at 8ca7932d). A short section in `results.md`: whether the no-go of
  2026-11-18 holds on the tilted cells. The margin stays 0.05 m; commit.

### Task 11: B5 alone on generated routes (5.7; user ruling 2026-12-10)

**Files:**
- Modify: `mobile_manipulator_campaign/src/session.cpp` (the constructor's guard), `tools/plant/plant_campaign.py`
  (`runs_of`: the b5 kind with `routes == "lattice"`), `docs/running-the-stack.md` (the lines that say "no
  `--b5-only`" for lattice routes)
- Test: `mobile_manipulator_campaign/test/test_generated_session.cpp`, `tools/plant/test_plant_campaign.py`

**Interfaces:** no new names. `SessionConfig{generated_routes = true, medium = false}` is accepted; run names are
`<cell>-b5-<mode>-lattice[-tag]-s<seed>`, the summary's `kind` is `b5`.

- [ ] **Step 1: failing tests.** `RefusesRecordedInputs` (the old test without its reduced-hierarchy half);
  `B5AloneReachesAGeneratedGoal` (open yard, ideal plant: reached, `kind == "b5"`, no medium plan frame in the log);
  `B5AloneTakesARouteUpdateWhileDriving`; `B5AloneTurnsInPlaceForAGoalBehindIt`; `B5AloneHoldsOnCancel`;
  `B5AloneHasNoWorkerPolicy` (a worker cell with `workers.policy: true`: the Hello's config has no `worker_policy`).
  Python: `test_the_b5_kind_runs_on_lattice_routes` (the run's name and arguments: `--routes lattice --b5-only`).
- [ ] **Step 2:** run; fail. **Step 3:** lift the two guards; fix what the tests show in the generated-goal path
  (the stepper already checks `ClosedLoopOptions::medium` at every use).
- [ ] **Step 4:** the campaign and plant_ros suites and `pytest -q tools/plant` pass; the reference logs are EQUAL
  x3; commit.
- [ ] **Step 5: Opus review;** fix its findings.
- [ ] **Step 6: the comparison,** under `caffeinate`: B5 alone, realistic, seeds 1-20, on `v2_door_105_nav`,
  `v2_gate_right_swing_nav` and `v2_store_room_nav`: generated routes (`--kinds b5 --routes lattice`) against
  recorded routes (`corpus_campaign_b.json`'s bags, `--kinds b5`), both at this commit. A table in `results.md`
  (reached, contacts, smallest clearance, time). No bar; a new kind of failure on generated routes is fixed here.

### Task 12: the final corpus, the records, the freeze

**Files:**
- Create: `docs/experiments/campaign-revision/corpus_final.json`
- Modify: `tools/plant/test_final_corpus.py`, `docs/roadmap.md`, `docs/running-the-stack.md`,
  `scenarios.yaml` (header, if not complete since Task 1), `results.md`

**Interfaces (Produces):** `corpus_final.json`: `{"description", "cells": [{"cell", "scenario", "set", "methods":
[...], "expected": {method: outcome}, "routes": "lattice" | "own", ...}]}` with sets `core`, `low_passes`,
`tightness`, `workers`, `unknown`, `tilted` and methods from `b1, b2, b3, b4, b5, f2, f2_4joint`. A cell keeps the
fields its source corpus carried (`goals`, `map_error`, `synthetic`). The Phase 6 draft derives its run matrix from
this file.

- [ ] **Step 1: failing tests.** `test_every_v2_scenario_but_the_showcase_is_in_exactly_one_set`;
  `test_the_tilted_and_low_pass_and_tightness_sets_run_no_b1_to_b4`; `test_the_tilted_set_runs_f2_f2_4joint_and_b5`;
  `test_every_method_has_an_expected_outcome`; `test_an_own_route_cell_has_a_route_in_the_scenario_file`
  (`"routes": "own"` only where the scenario has `route:`; the tightness and tilted sets are `own`).
- [ ] **Step 2:** write the corpus from the existing corpora (`corpus_campaign_b.json`, `corpus_phase5c.json`,
  `corpus_perception.json`, `corpus_e3_tight.json`, `corpus_tilt.json`); expected outcomes from each cell's
  description in the scenario file, by the rule of spec 3's results table (`docs/experiments/spec3/results.md`): the
  scenario's property, not a baseline's known fault on the plant. Tests pass; commit.
- [ ] **Step 3: records.** The roadmap: step 7 as built; decision-log entries (B5 alone on generated routes, with a
  row in the comparability log; the showcase approach, "richer V2" closed, the wrist joints' roles corrected in step 7, "From Phase 5A" and the Phase 5A notes that name wrist_1 for
  pitch and wrist_3 for roll, B1-B4 not on the tilted cells, baselines plan with their own footprint, tilt seeds
  built or not, the E3 follow-up closed); section 12's line on the rerun. `results.md`: the problems and decisions
  table complete. Commit.
- [ ] **Step 4: the whole-branch Opus review,** before anything is frozen; fix its findings; the reference logs
  EQUAL x3; the suites of every touched package green.

**Checkpoint 3 (stop for the user):** the review's outcome; Task 11's comparison; the open items (`parallel_seeds`' default; the
perception review's M10 and M2). On the user's word: the tag `pipeline-frozen-<date>`, a new reference file
`docs/experiments/campaign-revision/reference_logs.json` regenerated at the tag (the phase 5B runs plus one run per
tilted cell), a row in the roadmap's comparability log (E5's B5 re-freeze) that states `parallel_seeds`,
`workers.policy`, F2's rate profile and that the stop check is on (`--stop-check`), then merge and push. Phase 6
starts from this tag.
