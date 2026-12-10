# Campaign revision — results

Design: [2026-12-09-campaign-revision-design.md](../../superpowers/specs/2026-12-09-campaign-revision-design.md).
Plan: [2026-12-09-campaign-revision.md](../../superpowers/plans/2026-12-09-campaign-revision.md). Branch
`campaign-revision`.

## Slice 1: orientation through the data path (Tasks 1 to 4)

**What changed.** A box carries roll and pitch beside its yaw (`mobile_manipulator_navigation::Box`; fixed-axis
angles, R = Rz(yaw) Ry(pitch) Rx(roll), the box turned about its centre). A scenario obstacle may set `roll`,
`pitch` and `yaw` (rad, each optional, within [-pi, pi]). Every stage that narrowed a box to its yaw now takes the
whole rotation when the box is tilted, and keeps its earlier arithmetic when it is upright:

| Stage | Upright box | Tilted box |
|---|---|---|
| Scenario check (`scenario_spec.cpp`) | the footprint's grid, turned by the yaw | the floor projection of the turned box (its six faces); judged by its lowest corner: not below the ground, and inside the base band (below 0.60 m) the whole projection must stand in free map space |
| Planner world (`World::set_static`) | the yaw's matrix | `rotation(box)` |
| Plant (`set_box`, `scenario_setup`) | the z-quaternion | the quaternion of Rz Ry Rx; also for an unknown box and one a map error moves |
| Route map (`routing_inputs.cpp`) | the yawed footprint if the box reaches into 0.02-0.60 m | the floor projection of the box's part inside the band |
| Map subtraction | the yawed box | the point in the box's own axes; the cells of its real footprint |
| Perception audit (`true_obstacle`) | the yawed footprint's bounds | the extent \|R\| size / 2 about the plant's centre |
| Hello (`boxes`) | `{name, center, size, yaw}` | also `rpy: [roll, pitch, yaw]` |
| `view_run.py` | the yaw's quaternion | the quaternion from `rpy` |

The runner (`tools/run_nav_scenario.py`, both backends) refuses a scenario with a turned obstacle: B1 to B4 do not
run on the tilted cells (the user's ruling, 2026-12-09), and Unity's `scenario_obstacle` places upright boxes.

**The test fixture.** `tilt_fixture_nav` (in `scenarios_site_v2.yaml`, not a campaign cell): across the open delivery
yard under a beam rolled 0.15 rad (its underside 1.28 m at the low end), past a crate rolled 0.2 and pitched 0.3 rad
that the map does not have, and a pallet with yaw 0.6 rad alone.

**Evidence.**

- The plant's model and the planner's collision model agree on the fixture's three boxes within 4e-8 m over 2,500
  near pairs of robot link and box (`DistanceAgreement.ATiltedScenarioBox`). With only one side tilted the same test
  shows 0.22 m.
- A lidar scan's points on a box turned about all three axes lie on the exact tilted box within 1e-6 m plus the float rounding of the range (about 1.5e-6 m at 2 m), by MuJoCo's
  rays and by the static tree (`TiltedBox.ScanPointsLieOnTheTiltedBox`).
- A perceived session standing 3 m before the fixture's known beam builds no perceived box on it and counts no
  phantom; the unknown crate is found. Before the change the same session built boxes on the beam in 5,475
  box-cycles and counted 62 phantoms (`Session.ATiltedKnownBoxLeavesNoPerceivedBoxes`).
- Upright boxes: the reference logs (`docs/experiments/phase5b/reference_logs.json`) are EQUAL in 9 of 9 reruns after
  each of the four tasks.
- Suites after Task 4: navigation 219, mpc 593, plant 158, perception 107, campaign 421, plant_ros 67, `tools/plant`
  488, `tools/test_run_nav_scenario.py` 52.

**The end-to-end probe** (Task 4 Step 5; one run, seed 1, the ensemble condition of the tilted cells):

```
python3 tools/plant/plant_campaign.py run --corpus experiment_runs/campaign-revision/probe/corpus.json \
  --mode realistic --seeds 1 --jobs 1 --kinds f2 --stop-check --prediction --seed-detail --diagnostics \
  --perception perceived --lidar --scan-decimation 100 --out experiment_runs/campaign-revision/probe
```

The corpus names one cell, `tilt_fixture_nav` (no recorded route: the straight line from start to goal). The run
reached its goal in 40.9 s without contact (0 contact ticks, 0 substep contacts; minimum clearance 0.185 m). The
perception found the unknown crate 2.1 s after its first return and built nothing on the known tilted beam (0 phantom
boxes). The log's Hello carries `rpy` for the beam and the crate and none for the pallet; `view_run.py`'s scene built
from that Hello has the three geoms with the expected quaternions, and the replay check applied all 2,563 frames.

## Slice 2, Task 5: the tilted cells, by the bench

Two cells, both in the open yard of site V2, west of the delivery yard's cells, on ground no site box reaches
(x -11.5 to 5.5, y -4 to 4 holds only the forecourt's lane door, the rebar and a timber stack at its north edge).
Each is a lane along +x, 1.4 m wide and 3 m long (two walls 1.6 m high), with the tilted passage at its middle
(x = -6.0) and a bay behind it closed by 0.5 m fences, so the lane is the only way to the goal in the bay. The cells'
names are outside `v2_*`: that prefix is the set the B1-B4 tooling walks, and the runner refuses turned obstacles.

| Cell | Lane centre | Start, goal | The passage |
|---|---|---|---|
| `tilt_beam_nav` | y = 1.3 | (-10.0, 1.3) to (-3.2, 1.3) | A beam across the lane, rolled 0.45 rad: its underside is 0.63 m at the south wall, 0.97 m at the centre and 1.31 m at the north wall. |
| `tilt_gap_nav` | y = -1.7 | (-10.0, -1.7) to (-3.2, -1.7) | The same beam rolled the other way (high at the south wall) and a board leaning the same way 0.45 m below its underside on the south side (0.40 m to 0.75 m from the centre, lowest corner 0.61 m). The panel passes between the two. |

The beams' ends stand inside the walls, and no tilted box reaches into the route band inside a lane (lowest corners
0.60 m and 0.61 m), so the route map sees a free 1.4 m lane.

### How validity was found

The plan's three bench checks were run (below). They do not settle validity alone, for two reasons found here:

- The synthetic bench plans one 8 s horizon from the carry pose at rest. A plan there does not show that the robot
  gets through, and no plan does not show that no posture exists.
- F2's problem keeps the panel off the base and the floor, not off the arm's own links (`CollisionConfig{}`
  everywhere F2's problem is built); B5 has those rows (`wholebody_mpc.yaml`, `collision.self_links`). F2 can
  therefore plan a posture B5 will not execute. An early posture search without those rows "passed" the beam with four
  joints by holding the panel flat and upside down behind the base, 0.057 m inside the shoulder and 0.044 m inside the
  upper arm in the plant's model.

A posture search was therefore added to the bench (`medium_bench postures`, `mmd::best_postures`): the fixed arm
postures with the most room through the passage (the base along the route from 1.6 m before the obstacle to 1.6 m
beyond it, at one sideways offset within 0.25 m), over the arm mask's joints, scored with B5's collision settings. A
posture counts when the panel keeps 0.05 m from the base, the floor and B5's self links, and the planner's problem
takes it standing still (torque). The search draws random postures, keeps the best 16 and improves each by 800
shrinking random steps; the start posture is always among the candidates. It is a search, not a proof: a fixed
posture with room is one way through; the best room without any says that this search found none. A moving arm is
not searched, and the search depends on its start, so both masks were given the same starts.

```
cd ros2_ws && ros2 run mobile_manipulator_medium medium_bench postures --scenario CELL --around sloped_beam \
  --samples N [--start a,b,c,d,e,f] [--config src/mobile_manipulator_medium/config/medium_4joint.yaml] --out FILE.json
```

Without `--config` the six joints are searched. The outputs are kept (not tracked) in
`experiment_runs/campaign-revision/task5-bench/post_<cell>_<j6|j4>_<start>.json`; every record carries its settings
(the start, the samples, the seed), and the search is deterministic. The `geometry` and `synthetic` outputs are beside
them.

### Results

The posture search: the best room (m), per start. B5 needs 0.05 m.

| Start (samples) | `tilt_beam_nav`, 6 joints | `tilt_beam_nav`, 4 joints | `tilt_gap_nav`, 6 joints | `tilt_gap_nav`, 4 joints |
|---|---|---|---|---|
| `carry`, the scenario's pose (20,000) | 0.130, the arm behind the base (pan 2.96, wrist_1 -0.48) | -0.039 | -0.100 | -0.101 |
| `level_extension` (3,000) | 0.149 (pan 0.07, lift 1.70, elbow 0.22, wrist_1 0.49, wrist_2 -1.73) | -0.015 | 0.146 (pan -0.16, lift 1.74, elbow -0.11, wrist_1 -0.46, wrist_2 -1.65) | -0.044 |
| forward (3,000): six joints from (0, 1.58, 0.24, +-0.48, -1.76, -+4.58), a hand posture; four joints from the first six-joint result with wrist_1 and wrist_3 at 0 | 0.168 (pan -0.07, lift 1.73, elbow 0.04, wrist_1 0.55, wrist_2 -1.70, wrist_3 -4.55; base 0.16 m to the north) | -0.012 | 0.160 (pan 0.02, lift 1.60, elbow 0.22, wrist_1 -0.52, wrist_2 -1.76, wrist_3 4.58; base 0.13 m to the south) | -0.048 |
| behind (3,000): the six-joint posture behind the base with wrist_1 and wrist_3 at 0 | | -0.018 | | |

- **Six joints** find a fixed posture with 0.15 m or more on both cells from `level_extension` alone: the arm forward
  and slightly lowered, the forearm rolled about half a radian (wrist_1 +-0.5), the panel rolled 0.45 to 0.54 rad
  before the base with its low edge 0.25 to 0.43 m above the ground. From `carry` the random draw alone finds the
  beam cell's posture behind the base and none on the gap cell. In the plant's model the four postures of the
  `level_extension` and forward rows have no contact and keep the panel 0.05 m or more from every arm link (MuJoCo's
  geom distances: upper arm 0.052 to 0.066 m).
- **Four joints**: no fixed posture found. The best meets the beam by 0.012 m on `tilt_beam_nav` (the panel level and
  low in front, lift at its limit, the base 0.14 m to the high side) and by 0.044 m on `tilt_gap_nav` (the panel rolled
  by the pan and wrist_2 over the base). That is 0.06 m and 0.09 m short of B5's margin, and on the beam cell only
  0.012 m short of touching: the beam cell separates the masks by B5's margin, not by a wide geometric gap. Whether
  that is enough is for the four-joint ensemble (Task 6) and for checkpoint 1.

The plan's three bench checks:

| Check | `tilt_beam_nav` | `tilt_gap_nav` |
|---|---|---|
| 1. `geometry`: the qualified poses' rooms | carry -0.132, fold -0.179, fold_back -0.197, level_extension -0.086, vertical_carry -0.385, vertical_carry_right -0.225 m (home -0.130): all below 0.05 m | carry -0.132, fold -0.180, fold_back -0.197, level_extension -0.086, vertical_carry -0.225, vertical_carry_right -0.385 m (home -0.130): all below 0.05 m |
| 2. `synthetic`, 6 joints: a plan through | yes: `comfort+pass` from 2.5 m before the beam, `lowered+pass` from 2.0 m and 1.5 m (seed level_extension) | yes: `lowered+pass` from 2.0 m and 1.5 m before the beam (seed level_extension) |
| 3. `synthetic`, 4 joints (`medium_4joint.yaml`): no plan through | **does not hold**: `comfort+pass` from 3.0 m before the beam (seed fold) and `lowered+pass` from 1.5 m (seed level_extension, 0.87 m long, clearance 0.0000 m); the others between are `blocked` | **does not hold**: `comfort+pass` from 3.0 m before the beam (seed fold); from 2.5 m to 1.0 m before it every plan is `blocked` |
| One lattice route request | 6.80 m, on the lane's centre line (y 1.299 to 1.300) | 6.80 m, on the centre line (y -1.701 to -1.700) |

The plan's third check does not hold on either cell: the synthetic bench reports four-joint plans labelled `+pass`
on both. They are plans in F2's model over one horizon: the plans from 3.0 m end more than a metre before the beam,
and the beam cell's `lowered+pass` plan has no clearance left. F2's model also has no panel-against-arm rows; whether
these plans use that was not checked (the bench keeps no postures). The cells are kept on the posture search's
result, and the ensembles (Task 6) are the test: the four-joint mask must reach in at most 2 of 20.

One closed-loop probe per mask on `tilt_beam_nav` (realistic, perceived, seed 1) before the ensembles: neither
reached the goal (both held until the 120 s timeout, no contact). With six joints F2 changed between its seeds'
plans (mostly `blocked`) and stopped with the base under the beam and the arm bent back. F2 as it is does not find
the rolled posture from today's seeds in that run; Task 6 measures it on 20 seeds.

## Slice 2, Task 6: the ensembles, F2 as it is

Condition (design 5.2): the realistic plant, perceived (the lidar, scan decimation 100), the stop check, each cell
on its own route, seeds 1 to 20. `docs/experiments/campaign-revision/ensembles.sh t6`; the runs are in
`experiment_runs/campaign-revision/t6/<set>`. The posture at the passage is `tools/plant/tilt_report.py`'s: the
panel's roll and pitch in the base's frame where the panel's centre crosses the passage.

| Set | `tilt_beam_nav` | `tilt_gap_nav` |
|---|---|---|
| `f2`: the hierarchy, six joints, the seeds of before | reached 10 of 20, all without contact | reached 4 of 20, all without contact |
| `j4`: the hierarchy, the four-joint mask | 0 of 20, no contact | 0 of 20, no contact |
| `b5`: B5 alone | 0 of 20, no contact (stalled before the beam, x -6.2) | 0 of 20, no contact (stalled before the beam, x -6.1) |

- **The runs that reached** all passed the same way: the arm forward, the forearm rolled (wrist_1 0.47 to 0.51 rad on
  the beam cell), the panel rolled 0.46 rad (beam) and -0.45 rad (gap) at its crossing, the pan within 0.20 rad. They
  took 35 to 37 s. The least clearance of any run was 0.034 m; no run of the three sets had a contact, at a sample or
  at a substep.
- **The runs that did not** settled early on a plan of another posture family (labelled `right+blocked` or
  `comfort+blocked`: the arm to the side or the panel over the base), crept up to the beam and held or stalled there;
  from under the beam the rolled posture before the base cannot be reached any more. The seed `level_extension` gave
  the passing plan (`lowered+pass`) in some cycles and a blocked or infeasible one in others.
- **The four-joint mask** reached in no run: the cells hold their claim by the plan's bar (at most 2 of 20).
- **Gate:** F2 as it is misses 18 of 20 on both cells. Tilt seeds are needed (Task 7).

## Slice 2, Task 7: tilt seeds

**The seeds** (`passage.tilt_seeds` in `medium.yaml` and `medium_5hz.yaml`; `medium_4joint.yaml` ships none, it does
not plan wrist_1). Two pose seeds in the seeds' own form, one the mirror of the other:

```
level_extension+shoulder_pan_joint:+-0.15+shoulder_lift_joint:0.09+elbow_joint:0.2+wrist_1_joint:+-0.5+wrist_2_joint:-0.13
```

`level_extension` a little lower, the forearm rolled half a radian, the arm panned 0.15 rad to the roll's side. The
pan keeps the rolled panel on the route's line: the panel is not on the forearm's axis, and with wrist_1 alone it sits
0.11 m to the side, where the lane's wall leaves 0.05 m. The posture was chosen on a grid by two numbers: its room
through both lanes in F2's model with the base on the route (0.106 m), and the panel's distance from the arm's links
in the plant's model (0.077 m). F2's own best rolled posture has more room (0.157 m) but the panel 0.006 m inside the
upper arm; F2's problem has no rows for the panel against the arm. There are no pitch seeds (design 5.2 lists
wrist_2 too): no cell needs pitch, the compound cell was not built.

**The rule** (design Section 4; `MediumPlanner::plan`). While a passage begins ahead of the robot, a tilt seed joins
the cycle's pose seeds where its room through the passage (`passage_room`) exceeds the comfort pose's and every other
offered pose's by `passage.tilt_seed_gain_m` (0.02 m). The rule compares rooms; it does not ask whether another pose
passes. Two effects beside the seed list, both recorded by the review:

- An admitted tilt seed counts toward the passage clearance's target, as every offered pose does (Phase 5B Task 12).
  On the tilted lanes the target is the seed's room (0.106 m) while the seed is admitted, and the planner's poses'
  best (below 0.05 m) inside the passage. So the ensemble below measures the seeds and this target together.
- From the passage's start on, the seed is not offered again. A plan born from it lives on as the incumbent.

**The ensemble** (`ensembles.sh t7`, set `f2`; the condition and the seeds of Task 6; runs in
`experiment_runs/campaign-revision/t7/f2`). The sets `j4` and `b5` were not rerun: the four-joint profile has no tilt
seeds and B5 alone has no medium planner.

| | `tilt_beam_nav` | `tilt_gap_nav` |
|---|---|---|
| F2 before (Task 6) | reached 10 of 20 | reached 4 of 20 |
| F2 with the tilt seeds | reached 20 of 20, all without contact | reached 19 of 20, all without contact |
| Panel's roll at its crossing (median) | 0.46 rad | -0.46 rad |
| Largest pan at the crossing | 0.11 rad | 0.12 rad |
| Time to the goal | 32.6 to 36.7 s | 33.4 to 38.0 s |
| Least clearance of any run | 0.042 m | 0.042 m |
| Least panel-to-arm distance of any run (plant) | 0.052 m | 0.058 m |
| Cycles in which a tilt seed was solved | 165 of 1727 | 175 of 1955 |
| Plans a tilt seed won | 40 | 41 |

- **Both cells meet the bar** (18 of 20 without contact, the roll with the pan near 0). No run had a contact, at a
  sample or at a substep.
- **How the seed acts:** a tilt seed was solved in every run and won about two plans per run, between 3.3 m and
  0.7 m before the beam (x -9.3 to -6.7; the beam is at x -6.0). The rolled plan is then carried as the incumbent.
  The arm is rolled from x -8.0 to -7.5 on.
- **The postures at the crossing:** 38 of the 39 reached runs passed in the seeds' posture family (the arm forward,
  the forearm rolled). One (`tilt_gap_nav`, seed 2) passed with the arm folded and wrist_2 up, the panel rolled the
  same -0.45 rad; that plan was F2's own from 4 s on, before a tilt seed was solved. Two reached runs of the gap cell
  (seeds 15 and 19) rolled the other way for up to 3 s while swinging out of carry 1.9 m before the beam, then rolled
  the passing way.
- **The run that did not reach** (`tilt_gap_nav`, seed 17) had the rolled plan from 8 s to 16 s and lost it 1.3 m
  before the beam to plans of other families (`right+blocked`, `left+blocked`, `comfort+blocked`). It went under the
  beam with the arm folded behind the base, held there with infeasible plans, and timed out at 120 s. No contact
  (least clearance 0.044 m).
- **The label question** (design 5.2: a tilt label only if the plan flips between a tilted and an untilted candidate
  under one label). Not seen: no tilt label is added. The rolled plans are published as `lowered+pass` (then
  `lowered`). The published label does change in the approach in most runs, mostly in the first 10 s and more than
  1.5 m before the beam, but to plans of other labels (`comfort+pass`, `comfort+blocked`, `right+blocked`,
  `left+blocked`): the existing labels tell those apart from the rolled plan. Seed 17's loss is such a change
  between existing labels, which a tilt label would not alter. Not checked: that every plan published as
  `lowered+pass` is rolled (read from the executed joints, not from each plan).

**The existing cells** (`phase5c/ensembles.sh perceived cr_t7_ctl_perc`, `SETS=controls SEEDS=3`: the five static
cells and the three door routes, 24 runs, as 5C's closing controls). No tilt seed appears in any seed row of any
run. Compared plan by plan with 5C's last perceived controls (`bo_ctl_perc`, before the tilt seeds): all 24 runs
have the same medium plans (time, status, winning seed, label and seed rows, 4369 plans), the same times to the goal
and the same number of capped cycles (1511). All 24 reached without contact. Solve times: p99 0.140 s against
0.146 s. The reference logs (given condition) are EQUAL x3 (`refcheck-task7`).

**Tests** (medium suite 365): the rule's clauses each (`TiltSeedsAreOfferedOnlyWhereTheirRoomBeatsTheOthers`, with a
near-twin seed for "every other offered pose"), `NoTiltSeedIsOfferedInsideAPassage`,
`WhereNoTiltSeedIsAdmittedTheCyclesAreThoseOfAnEmptyList` (ten cycles, the seeds in turn),
`AnAdmittedTiltSeedSetsThePassageTargetAsEveryOfferedPoseDoes`, `TheShippedTiltSeedsKeepThePanelOffTheArmAndTheBase`,
the torque limits, the refusals (an unknown pose, an unplanned joint, `previous`, a negative gain, tilt seeds without
`passage.commitment`), and that the 5 Hz profile ships `medium.yaml`'s seeds.

## Slice 3, Task 8: the viewer draws tilted boxes

The Hello message carries `rpy` for a tilted scenario box (roll, pitch, yaw; an upright box keeps `yaw` alone). The
viewer turns it into Unity's rotation with `RosMapPose.ToUnityRotation(roll, pitch, yaw)`, R = Rz(yaw) Ry(pitch)
Rx(roll) about the box's centre, as the plant and the planners read it. Every Hello box gets one material,
`ViewerScenarioBox.mat` (HDRP/Lit, orange); movers and reserved bodies keep theirs. Display only, no colliders. The
scene `PlantViewer.unity` was rebuilt with the material wired. EditMode tests: 483 of 483 (the rotation's axes and
order, a tilted and an upright Hello box, the shared material, the scene's contract).

## Slice 3, Task 9: the showcase and its tour

The scenario is `showcase_nav`, not `v2_showcase` as the design names it: the `v2_*` names are the set B1 to B4's
tools walk, and those tools refuse turned obstacles. It is a demo scenario. Its one-cell corpus
(`corpus_showcase.json`) exists to run the tour with the campaign tool; no corpus of numbers lists it.

**Layout.** The two tilted passages stand exactly as in their cells, every obstacle of each cell included, so the
bays behind the lanes are dead ends. The copies stand each on its own row: the unknown pallet on the west spine, 5 m
ahead of the start, on the tour's first leg; the 1.23 m low beam on the yard row y -5.5; the 0.60 m gap between
raised braces on the yard row y -8.5, 3.7 m from the beam along the rows; the worker on walkway W2 of the east
spine, set off when the robot is within 2.5 m of the crossing. The layout's tests hold these distances
(`tools/plant/test_final_corpus.py`).

**The tour** (`showcase_goals.json`, twelve goals): past the pallet, through the sloping beam's lane into its bay,
a turn on the spot, out through the lane, the same for the leaning gap, then the low beam, the worker's crossing and
the braces. Five seeds, lattice routes, realistic plant, perceived condition, lidar, stop check
(`experiment_runs/campaign-revision/showcase/tour2`; the log of seed 1 is kept at
`docs/reviews/campaign-revision/showcase_tour_s1.mmlog`, a local folder that is not tracked).

| Passage | Over the five seeds |
|---|---|
| The run | 12 of 12 goals in every run, 447 to 452 s, no contact (none between steps either), least clearance 0.043 to 0.045 m, least self distance 0.059 to 0.064 m |
| Unknown pallet | The first route runs through it. The route is invalidated at 2.2 to 2.3 s and re-planned. The base passes 1.2 m south of the row (seeds 1, 5) or 1.1 to 1.3 m north of it (seeds 2 to 4) |
| Sloping beam's lane | Eastward with wrist_1 at 0.39 to 0.47 rad, westward at -0.40 to -0.42 rad |
| Leaning gap's lane | Eastward with wrist_1 at -0.41 to -0.44 rad, westward at 0.39 to 0.42 rad |
| Low beam (y -7 to -4) | Crossed under its middle, at y -5.41 to -5.46, with the arm lowered |
| Braces (gap y -8.8 to -8.2) | Crossed at y -8.35 to -8.37 with the pan at 0.37 to 0.49 rad |
| Worker | Starts to walk with the robot 2.5 m before the crossing, crosses once; least distance to the base 1.84 to 1.87 m |

**The exits from the bays.** The first tour over five seeds had no turn on the spot (ten goals,
`experiment_runs/campaign-revision/showcase/tour`). Seeds 1, 2 and 5 completed. Seeds 3 and 4 held under a beam while
leaving a bay westward, without contact: 2 of 9 exits. Leaving straight from the cell's goal, the robot turns around
while it drives and faces the lane 0.3 m before the passage begins. Tilt seeds are offered only before a passage, so
they were offered in two or three cycles. Where the rolled plan was not gained there, or was lost, nothing brought
it back inside the passage. This is the mechanism of `tilt_gap_nav`'s one failure (seed 17). With a stop that turns
the robot on the spot first, the exit starts as the cell's crossing starts, at rest and facing the lane: 10 of 10
exits rolled. Free drive in the player is still exposed: a goal sent from the bay's goal pose leaves as the first
tour did. A way back to the rolled plan inside a passage is a planner change (Task 7's tests, review and ensembles
again): future work (user, checkpoint 2, 2026-12-10; `docs/roadmap.md`, "Future work").

**The live demo.** `plant_demo_server` ran the given condition and had no stop check: it dates from the viewer's
phase, and the perception phase gave its options to `plant_campaign` alone. Live, the planners knew the pallet from
the start and the first route already passed beside it. After checkpoint 2 (user, 2026-12-10) the server takes
`--perception perceived` and `--stop-check` as `plant_campaign` does. A server test runs the unknown pallet's cell
behind it: the first route is invalidated and planned again. The player was rebuilt with the tilted boxes and the
material (2026-12-10) and ran the showcase live against the perceived server, to the sloping beam's bay: the first
route was invalidated at 2.3 s and planned again, the base passed 1.8 m south of the pallet's row, crossed the lane
with wrist_1 at 0.43 rad and reached the goal at 86.7 s; the player's log holds no error.

## Slice 4, Task 10: E3's measurement on the tilted cells

**Question** (design 5.4). E3 closed on 2026-11-18 with a no-go for a learned tracking margin: the tracking error was
large enough to matter, but the plan's features did not predict it. E3 measured upright beams and gaps. Does the
no-go hold where the panel passes rolled?

**What ran.** E3's fixed-margin sweep on the two tilted cells
([`e3_tilt.sh`](e3_tilt.sh), the corpus [`corpus_tilt.json`](corpus_tilt.json)): the arm and panel margin 0.05,
0.04, 0.03 and 0.02 m in B5 and in the medium planner alike, on the realistic and on the ideal plant, seeds 1 to 20,
F2 with the tilt seeds, the given condition as in E3 (no lidar, no stop check): 320 runs. The row trace is on the
0.05 m and 0.03 m realistic legs and on the 0.05 m ideal leg. The configs are the day's adopted files with the one
value changed ([`configs/`](configs/)); the runs' summaries record their hashes, and a test pins them. A control
(below) reran two of E3's own cells on today's stack. All of it ran on one build (the binary's hash is the same
before and after every leg: `provenance.txt` in the run directories), on the MacBook Air, with nothing built
meanwhile. Analysis: `margin_sweep.py` ([`e3_tilt_sweep.md`](e3_tilt_sweep.md)) and `margin_cp1.py`
([`e3_tilt_cp1_m050.md`](e3_tilt_cp1_m050.md), [`e3_tilt_cp1_m030.md`](e3_tilt_cp1_m030.md)).

**The sweep.** No contact in any of the 320 runs, at a 50 Hz sample or at a substep. Unsafe: a contact or a true
clearance under 0.02 m (E3's rule).

| Cell | Plant | Margin (m) | Reached | Unsafe runs | Smallest clearance of the runs that reached (mm) | Median (mm) |
|---|---|---|---|---|---|---|
| `tilt_beam_nav` | realistic | 0.05 | 20 of 20 | 0 | 42.2 | 44.1 |
| `tilt_beam_nav` | realistic | 0.04 | 20 of 20 | 0 | 31.6 | 37.0 |
| `tilt_beam_nav` | realistic | 0.03 | 20 of 20 | 0 | 20.5 | 23.5 |
| `tilt_beam_nav` | realistic | 0.02 | 20 of 20 | 13 | 11.1 | 14.3 |
| `tilt_gap_nav` | realistic | 0.05 | 19 of 20 | 0 | 42.4 | 44.3 |
| `tilt_gap_nav` | realistic | 0.04 | 20 of 20 | 0 | 32.8 | 36.0 |
| `tilt_gap_nav` | realistic | 0.03 | 20 of 20 | 0 | 21.0 | 27.4 |
| `tilt_gap_nav` | realistic | 0.02 | 20 of 20 | 12 | 11.5 | 15.7 |
| `tilt_beam_nav` | ideal | 0.05 | 20 of 20 | 0 | 46.1 | 48.4 |
| `tilt_beam_nav` | ideal | 0.04 | 20 of 20 | 0 | 36.8 | 38.4 |
| `tilt_beam_nav` | ideal | 0.03 | 20 of 20 | 0 | 25.6 | 28.6 |
| `tilt_beam_nav` | ideal | 0.02 | 20 of 20 | 15 | 16.1 | 17.8 |
| `tilt_gap_nav` | ideal | 0.05 | 20 of 20 | 0 | 46.9 | 48.6 |
| `tilt_gap_nav` | ideal | 0.04 | 20 of 20 | 0 | 37.0 | 38.7 |
| `tilt_gap_nav` | ideal | 0.03 | 19 of 20 | 0 | 27.0 | 28.0 |
| `tilt_gap_nav` | ideal | 0.02 | 20 of 20 | 15 | 15.3 | 17.9 |

- **Reaching does not depend on the margin here.** 318 of 320 runs reached. The two that did not are single holds on
  the gap cell: seed 17 at 0.05 m on the realistic plant (the hold under the beam after the rolled plan is lost,
  Task 7's failure, future work) and seed 7 at 0.03 m on the ideal plant (holding 1.6 m before the passage). The
  beam cell passes every run at every margin, so by E3's rule it is uninformative, and no threshold in the margin
  can be read from either cell.
- **The clearance follows the margin.** F2 crosses at the margin whatever it is: the smallest clearance is 7 to 10 mm
  under the margin on the realistic plant and 3 to 5 mm under it on the ideal one. At 0.03 m the realistic plant
  keeps 20.5 mm, on E3's 20 mm floor; at 0.02 m most runs are under it. A smaller margin buys nothing on these
  cells: they pass at 0.05 m.
- **Every run that reached crossed with the panel rolled** (`tilt_report.py` per leg): the panel's roll at its
  crossing is 0.45 to 0.46 rad in every leg (negative on the gap cell), the pan at most 0.16 rad.
- **Contacts are counted more strictly than in E3's sweep** (substep contacts and the robot's self-contacts count
  since the perception phase, and B5's rows of the panel against the arm use the swept margin too). The smallest
  self-clearance in any leg is 40.7 mm and does not follow the margin; no leg has a substep contact.

**The tracking error on the tilted boxes** (the 0.05 m realistic leg; rows of B5's plan against the sloping beam and
the leaning board; per run the 95th percentile over its rows, then the median and range over the 39 runs that
reached; mm, positive when the pair ends up closer than B5 predicted):

| Rows | Lookahead (s) | Tracking error from B5's state | From the true state | The arm's reference offset at the planning cycle |
|---|---|---|---|---|
| panel | 0.1 | 3.7 (2.7 to 7.6) | 1.0 (0.5 to 2.2) | 4.5 (2.9 to 6.6) |
| panel | 0.2 | 3.5 (2.4 to 7.9) | 1.8 (0.9 to 3.5) | 4.9 (3.4 to 6.2) |
| panel | 0.5 | 2.5 (0.9 to 10.0) | 4.4 (1.1 to 8.2) | 6.3 (4.3 to 9.9) |
| panel | 1.0 | 2.1 (0.7 to 13.1) | 7.7 (1.8 to 20.9) | 10.3 (6.7 to 14.7) |
| arm | 0.1 | 1.1 (0.4 to 3.8) | 0.4 (0.1 to 1.0) | 1.2 (0.5 to 3.6) |
| arm | 1.0 | 1.8 (-0.3 to 5.6) | 2.0 (-0.4 to 5.9) | 2.0 (1.1 to 3.3) |

- **Size** (CP1's first criterion: a median of at least 5 mm): met at no row type and lookahead. In E3 it was met
  at six of eight (panel 6.7 mm at 0.1 s).
- **Predictability** (a margin fitted on the plan's speed features must save at least 30 % against a constant with
  the same coverage, on held-out runs): the saving is between -4 % and 10 % from B5's state and between -1 % and 13 %
  from the true state. No go, as in E3 (-13 % to -2 %).
- **History** (the commands of the last 0.5 s as further features): a gain of 0 % or less. **Linearization:** the
  rows' linearization error is 0.0 mm at 0.1 and 0.2 s.
- The 0.03 m leg reads the same (panel 3.8 mm at 0.1 s; savings between -5 % and 5 % from B5's state and between
  -2 % and 11 % from the true state). On the ideal plant the
  tracking error is 0.0 mm in every group, the check that the measure is of tracking. With the rows against every
  obstacle of the world (the lane's walls give three quarters of the rows) the verdicts are the same.

**The control: E3's own cells on today's stack.** E3's numbers are from 2026-11-18, before 5B, 5C and the tilt
seeds. The same two cells of E3 (the first beam and gap steps, straight) were rerun at this build, 0.05 m, realistic,
seeds 1 to 20 (20 of 20 and 20 of 20 reached, no contact), and E3's own runs of those cells were read back from its
cache ([`e3_tilt_control.md`](e3_tilt_control.md) has every row). Panel rows, tracking error from B5's state, median (range) over the runs that reached, mm:

| Runs | Reached | 0.1 s | 0.5 s | 1.0 s |
|---|---|---|---|---|
| `e3_beam_straight_1`, E3 (2026-11-18) | 20 of 20 | 5.4 (1.1 to 8.6) | 3.9 (1.2 to 7.9) | 5.6 (1.4 to 12.9) |
| `e3_beam_straight_1`, today | 20 of 20 | 2.3 (2.0 to 3.0) | 2.2 (1.9 to 3.0) | 2.4 (1.6 to 3.1) |
| `e3_gap_straight_1`, E3 (2026-11-18) | 17 of 20 | 9.6 (7.4 to 10.9) | 9.1 (6.7 to 13.9) | 13.3 (7.9 to 20.0) |
| `e3_gap_straight_1`, today | 20 of 20 | 4.5 (2.6 to 6.7) | 5.2 (2.8 to 7.3) | 8.4 (5.4 to 12.7) |
| `tilt_beam_nav`, today, the tilted boxes | 20 of 20 | 4.1 (3.2 to 4.5) | 2.1 (0.9 to 3.5) | 1.4 (0.7 to 2.1) |
| `tilt_gap_nav`, today, the tilted boxes | 19 of 20 | 3.3 (2.7 to 7.6) | 2.8 (2.0 to 10.0) | 4.6 (2.8 to 13.1) |

On E3's own cells the error is about half of what E3 measured, and the runs pass far wider (smallest clearance 121 mm
under the beam and 61 mm in the gap, against 31 mm and 40 mm in E3). The tilted cells lie
within today's two upright cells at 0.1 s. So the smaller error on the tilted cells against E3's tables is the
stack's change since E3, not the tilt; the tilt adds no tracking error that this measure shows.

**Verdict.** The no-go of 2026-11-18 holds where the panel passes rolled: the tracking error against the tilted boxes
is under CP1's size at every lookahead, and the plan's features predict none of it. The margin stays 0.05 m. Nothing
here speaks for reopening the learned margin; the E3 follow-up owed on irregular passages is closed.

**Limits.**
- Two cells and 40 runs a leg, against sixteen cells and 320 runs in E3. Both cells pass at every margin, so E3's
  third criterion (a smaller margin trading passages for safety) cannot be evaluated here: no margin fails.
- The gap cell's passage is under the sloping beam and beside the leaning board; its rows are against both. Its
  numbers are a tilted passage's, not a lateral gap's, and are not set beside E3's gap cells as like for like. Only
  the control's two rows are.
- The given condition, as in E3. Task 7's ensembles of the same cells were perceived, with the lidar and the stop
  check; their counts are not this sweep's baseline.
- `margin_sweep.py` names 0.04 m the best fixed margin: 40 of 40 against 39 of 40 at 0.05 m. The difference is the
  one hold of seed 17, which is not a matter of the margin.

## Slice 4, Task 11: B5 alone on generated routes

**What changed.** The session refused generated routes without the medium layer, and the campaign tool refused the
b5 kind with `--routes lattice`. Both were guards (spec 2 Task 7), not missing mechanisms: the closed loop checks
`ClosedLoopOptions::medium` at every use. Both guards are lifted; no other production code changed. The demo server
takes `--b5-only` with `--routes lattice` as a consequence. The thesis compares F2 with B5 alone on the same route
(RQ2), and the final run takes generated routes (design 5.5), so B5 alone must drive them (user, 2026-12-10).

**Tests** (`test_generated_session.cpp`, `test_stop_check_session.cpp`, `test_demo_server.cpp`,
`test_plant_campaign.py`). B5 alone reaches a generated goal with no medium plan in the log; takes a replacement
goal's route while driving; turns in place for a goal behind it; holds on cancel; holds base and arm while a
replacement is planned; has no worker policy (the policy plans through the medium layer, so the campaign tool refuses
`--worker-policy` for the b5 kind); drives under the stop check with every cycle checked and none refused (open yard,
the 1.05 m door); and, in the perceived condition, re-plans around the unknown pallet and reaches the goal without a
contact. The reference logs are EQUAL three times: no existing run changed.

**The review** (Opus) checked every use of the medium planner in the closed loop: each is behind the switch or needs
worker inputs that exist only with a worker policy. It found the recorded bags missing (below) and minor points, all
taken: the two tests of the stop check and the perceived condition, the worker-policy refusal, the runbook's lines.

**B5 alone on three core cells, generated routes** (`--kinds b5 --routes lattice`, realistic plant, seeds 1 to 20,
given condition, no stop check; commit 7132c7aa, the build of 5522e7a9;
`experiment_runs/campaign-revision/task11/lattice`):

| Cell | Reached | Runs with a contact | Smallest clearance (m) | Time of the runs that reached, median (range) (s) | The others |
|---|---|---|---|---|---|
| `v2_door_105_nav` | 20 of 20 | 0 | 0.113 | 42.3 (42.2 to 42.3) | |
| `v2_gate_right_swing_nav` | 20 of 20 | 0 | 0.094 | 29.0 (29.0 to 29.1) | |
| `v2_store_room_nav` | 14 of 20 | 0 | 0.082 | 59.2 (58.7 to 60.0) | 6 stalled |

No contact at a 50 Hz sample or at a substep in any run. The six store-room runs that failed all stopped at the same
place, 1.9 m east of the goal at the turn into the 1.05 m door of store S, and were ended by the goal manager's stall rule. This is
the failure B5 alone is known for in this cell on recorded routes: it holds at this door (E1: every run; E2: seeds 1
to 5). It is not a new kind of failure on generated routes, so nothing is fixed here.

**The recorded half was not run; Task 11 is closed on the generated half (user, 2026-12-11).** The comparison at
the same commit needs the bags of campaign B's corpus for the three cells. They were moved to the backup drive with
the dated runs on 2026-12-03, and the drive was not mounted. What a table that sets the two route sources side by
side would have to state, should the runs be made later (review): on
generated routes the summary's top-level clearance and contact counts cover every tick, on recorded routes the
goal's tracking ticks (the table above reads the goal's own record, which equals the top level in these runs); the
time on generated routes includes the route search's hold at the start (store room about 0.6 s, the others at most
0.04 s); a recorded run starts from the bag's state and a generated one from the scenario's start (up to 4.3 mm and
3.3 mrad apart, plant-routing Task 13).

**For the final run.** B5 alone and F2 can share one route source in every cell. The b5 runs go to a directory of
their own: the perception and 5C statistics group a directory's runs by cell, not by kind, and since the whole-branch
review they refuse a directory that holds both kinds' runs of one cell.

## Checkpoint 1's answers (user, 2026-12-10)

Raised after Tasks 6 and 7, answered with "I'll take your suggestions":

1. An admitted tilt seed counts toward the passage clearance's target, as every offered pose does.
2. The tilted cells stay as they are. The beam is not lowered; the four-joint mask's thin margin on the beam cell
   (the best fixed posture found is 0.012 m short) and the bench's third check stay recorded as they are.
3. F2 gets no panel-against-arm rows. The tilt seeds are chosen so that their postures are executable.

## Slice 4, Task 12: the final corpus and the whole-branch review

`corpus_final.json` holds forty-six cells in six sets: core 16, low passes 3, tightness 16, workers 8, unknown 1,
tilted 2. Its description states each field's rule. Three rulings of the executor are for checkpoint 3: a cell is in
one set, so campaign B's three worker cells are in `workers` and core holds sixteen, not the design's nineteen; B3 and
B4 run on the three missions only; the perception phase's forty map-error variants are not cells of the corpus.

**The whole-branch review** (Opus, 2026-12-10, the forty commits since main, before anything is frozen): no critical
finding, one important, six minor; the tilt geometry is one convention in every place that implements it, and the
record's numbers were recounted against the reports and the run data.

| Finding | Outcome |
|---|---|
| Important: the three mission cells run on generated routes without a goal script, so F2 and B5 alone drive to the scenario's goal only. On `v2_door_105_mission` and `v2_scaffold_tunnel_mission` that is their navigate cell's drive; on `v2_through_building_mission` it is 3 m without the loop. | Not new: the in-process runs never read a mission's steps (Phase 4B; campaign B's recorded routes were that drive: 17.8 s on `v2_through_building_mission`). The review's premise that campaign B's bags held the legs does not hold. The corpus was silent about it, which is the defect: each mission cell now carries `f2_b5_drive: final_goal`, the description says what that means, and a test requires the field or a goal script. Whether F2 and B5 alone should drive a mission's legs by a goal script is the user's (checkpoint 3). |
| Minor: the comparability log said no upright cell's run changes. | The row states what was checked: the reference logs at every task, 5C's 24 perceived control runs (no tilt seed in a seed row, every medium plan equal), and the 40 control runs on two of E3's cells (no tilt seed named; the 40 runs of Task 7 on the tilted cells name one in every run). The other upright cells are not checked: the final run reports the admissions per cell. |
| Minor: B5 alone was expected `blocked` where the worker stays, which it cannot report. | `not_reached` for B5 alone there; a test keeps `blocked` to F2. |
| Minor: the expected-outcome rule was applied two ways. | One rule, in the corpus's description: `not_reached` where the scenario rules the method out by construction; how a method behaves around a worker where a way exists is a result (B5's deadlock at the late crossing, named in that scenario's description from site V1, stays expected `reached`). |
| Minor: one median of the sweep table differed from the report. | 17.9 mm (`tilt_gap_nav`, ideal, 0.02 m). |
| Minor: a CP1 report on chosen obstacles listed the whole cache's counts as the rows kept. | The report lists the rows kept by obstacle and, apart, the cache's counts; both reports regenerated (one line each). |
| Minor: checkpoint 1's answers were not in the records. | The section above; the roadmap's decision entry. |
| Task 11's ruling that the statistics tools stay keyed by cell understated its cost. | `perception_stats.summaries` (also 5C's statistics) refuses a directory with F2's and B5 alone's runs of one cell. |

Not judged by the review, and still open: the tilt seeds at the 5 Hz profile (shipped there, never run on the tilted
cells: a question for the final run's host); B5 alone in a stop-check episode against an obstacle (the tests show
runs without an episode and the perceived pallet's re-plan); that no fixed four-joint posture passes the beam is a
search's result, not a proof.

**The second whole-branch review** (another agent, run by the user, 2026-12-10, on the forty-two commits with the
first review's fixes; its report and the response are in `docs/reviews/campaign-revision/`, not tracked): no critical
finding, seven important, seven minor. It recounted the ensembles, the sweep's sixteen legs and the posture reports
and found the records to hold; it traced B5 alone through a stop-check episode against an obstacle and found the path
sound.

| Finding | Outcome |
|---|---|
| Important: the cut-in and the walk-in are run with movers that do not yield, and B1 and B2 were listed there, although the ROS bridge they run on has yielding movers only. | The two cells carry `movers_no_yield: true`, and B1 and B2 do not run them (user, 2026-12-11): F2 and B5 alone only. |
| Important: the statistics' refusal covered F2 against B5 alone only. The four-joint runs are of kind `f2` too, and the margin sweep's table and the CP1 gather pooled kinds. | `perception_stats.summaries` refuses two conditions of one cell (kind, routes, perception, the medium and the B5 configuration); `margin_sweep.sweep_table` and `margin_cp1.gather` refuse two kinds. |
| Important: the campaign binary took `--b5-only --worker-policy`, recorded the option and ran without the policy. | Refused, as `plant_campaign.py` refuses it; `--no-worker-policy` stays allowed. |
| Important: `tilt_report.py` counted a run without states as reached and clean, and stopped at a broken summary. | Without states a run is not reached; a run with a broken summary is named as unreadable. No reported number changes: every run of the reports had its states. |
| Important: `e3_tilt.sh` recorded the binary of `CONTAINER` and ran in the default container. | The runs take `--container`; the leg is checked before the first record. The sweep ran with the default, so its record is of the binary that ran. |
| Important: the planner computed each pose's room through a passage twice per cycle while a passage lies ahead, inside the solve cap. | Once per cycle and pose. No behavior changes: the medium suite, the reference logs and two tilted runs' fingerprints (below). Graded a performance point, fixed because the 5 Hz profile halves the cap. |
| Important: B1 and B2 were expected `not_reached` at the right-swing gate, which stands free in the yard. | Expected `reached` (around the gate; the plan-only check plans in carry). No run on the plant has shown it; the scenario's description says so. F2's and B5 alone's generated routes go through the gate (B5 alone: 20 of 20). |
| Minor: an obstacle's numbers were not checked to be finite numbers; a box on the ground turned by pi was "below the ground". | Refused with the obstacle's name; a tilted box's lowest corner is compared to the nanometre. |
| Minor: a tilted box that only touches the route band counted as an addition without marking a cell; a bad box above the band was not refused. | It adds nothing; every box is checked. |
| Minor: a seed offset of `nan` or `inf` was accepted. | Refused. |
| Minor: a short or null `rpy` in a Hello (Unity, `view_run.py`). | Drawn by the yaw in both. |
| Minor: tool nits (a tag read as a pattern, obstacle names with spaces, a margin whose runs all died, an unknown kind). | Fixed. |
| Minor: the 0.03 m leg's savings named one of two ranges; a clearance rounded down; no test of B5 alone in a stop-check episode. | Both ranges; 0.185 m; `Session.B5AloneHoldsAndReplansWhenAKnownBoxIsInTheChecksMargin` (the door's frame at a 0.13 m margin: refused, held, one re-plan after 1 s, no contact; it passes on the code as it was). |

Decided by the user after the second review (2026-12-11):

- **F2 and B5 alone do not run the three mission cells.** Both reviews found the comparison unsound: the in-process
  runs do not read a mission's steps. On `v2_door_105_mission` and `v2_scaffold_tunnel_mission` B3's and B4's missions
  stand beside F2's and B5 alone's runs of the navigate cells with the same start and goal; `v2_through_building_mission`
  is B3's and B4's alone. This sets aside the design's "both on every cell" for these three.
- **B1 and B2 do not run the cut-in and the walk-in.** The bridge they run on has yielding movers only; a run of
  theirs there would be another condition than the cell's. The two cells are F2's and B5 alone's.
- **The tilt-seed rule stays as it is.** The second review constructed an upright passage (a beam at 1.30 m with a
  shelf beside the route) where the upright poses pass with 0.060 m and a tilt seed would still be admitted with
  0.224 m and raise the passage clearance's target. No cell of V2 has that geometry and the case was not run. It is a
  known limit of the rule: a guard on the best room (`best < arm margin`) is future work, and the final run reports
  the tilt seeds admitted per cell.
- **The corpus's rulings of Task 12 stand**: one set per cell (core sixteen, workers eight), B3 and B4 on the
  missions only, the forty map-error variants not in the final corpus.
- **Task 11 closes without the recorded half** (above).
- **The perception review's two open minors stay as they are**: M2 (the self-filter's sphere trims the corners of
  its grown box: a corner point counts as an obstacle, the safe side) and M10 (fields and helpers without a reader).
  A clean-up of the repository is the user's later plan, outside the thesis.
- **Phase 6 decides** the default of `parallel_seeds` and F2's rate on the final host (2.5 or 5 Hz); both are
  ablations over switches that exist. The tilt seeds have not run at 5 Hz on the tilted cells.

Not changed, with the reason: with one tilt seed admitted the six seeds' rotation at 2.5 Hz takes 2.4 s, longer than
the 2.0 s an interrupted seed's iterate is kept (a planner behavior the ensembles ran with; the 5 Hz profile does not
have it); `plant_campaign.py` still takes a medium configuration or an iteration budget with the b5 kind; its resume
check compares the known additions by name; the bench's posture tools' small checks; further tests of three combined
angles.

Checked after the second review's fixes (campaign binary `20dbbf4f…`): the suites of the seven rebuilt packages
(navigation 224, manipulation 52, mpc 593 with 6 skipped, perception 107 with 1 skipped, medium 365, campaign 439
with 18 skipped, the ROS bridge 67), the Python tools' tests (559 passed, 3 skipped), Unity EditMode 484 of 484; the
nine reference logs equal in three repetitions; and seed 1 of `tilt_beam_nav` and of `tilt_gap_nav` rerun as in
Task 7's ensemble (perceived, tilt seeds admitted) with fingerprints equal to that ensemble's logs: the planner's
change does not alter a run.

## Problems and decisions

| Problem | Cause | Resolution |
|---|---|---|
| The session tests of Tasks 2 to 4 need a scenario with a tilted box before the tilted cells exist (Task 5). | A session loads its scenario by name from the installed scenario file. | The fixture `tilt_fixture_nav` was added to the file. Its name is outside `v2_*`, so the cell-set guard (`ScenarioSet.InstalledV2ScenariosResolve`, 28 scenarios) and tools that list the `v2_*` cells do not see it. The probe ran on it instead of a temporary scenario. |
| A tall box that leans has a floor projection wider than its top and bottom faces together. | The two faces project apart; the side faces cover the span between them. | `box_points` samples all six faces of a tilted box. |
| The perception audit's bounds of a hidden box cannot be read from a session. | The audit keeps them private, and a 0.13 m wider extent does not change the audit's summary on the fixture. | The extent is a free function, `true_obstacle`, with its own unit tests; the session calls it. |
| MuJoCo's compiler normalizes a geom's quaternion. | `cos^2 + sin^2` is not exactly 1 in floating point. | The test of an upright scenario box's quaternion compares to 1e-15; that upright boxes keep their numbers bit for bit is what the reference logs check. |
| The bench saw a tilted beam upright. | `medium_bench` links the mpc library statically and was last linked before Task 2's world change. | Rebuild every package above a changed library (`colcon build --packages-above`) before a bench or a run uses it. |
| A posture search first "showed" that four joints pass under the sloping beam. | The search admitted postures with the panel inside the arm's own links: F2's problem has no panel-against-arm rows, B5 has. | The search scores with B5's collision settings and leaves out a posture whose panel is within 0.05 m of a self link; every reported posture was checked in the plant's model. |
| The first record of the cells' validity gave the four-joint mask less search than the six-joint one, and misread the synthetic bench (review of Tasks 5 and 6). | The six-joint result came from a hand-given start, the four-joint one from `carry` alone; the four-joint `+pass` plans 3.0 m before the beam were left out of the count. | Every start was run for both masks (the table above): the four-joint best is -0.012 m on the beam cell, not -0.039 m. The bench records the search's settings; `--joints 4` is refused where the config plans six joints (it had silently planned six since 2026-10-30; the runs here used `--config`). |
| F2 can plan a posture B5 will not execute (the panel in an arm link). | F2's problem is built with `CollisionConfig{}` (the panel against the base and the floor only). | Recorded; whether F2 needs those rows on the tilted cells was judged with Task 6's ensembles and reported at checkpoint 1: F2 gets no panel-against-arm rows (user, 2026-12-10); the tilt seeds are chosen by the panel-to-arm distance in the plant's model instead. |
| With the first tilt-seed rule the reference logs differed on all nine runs. | Seeds were admitted inside passages on their last half metre: there `passage_room` is of the passage's rest, and a panel held forward is already beyond the obstacle, so it beats every pose over the base. The seed was rarely solved, but its place in the list changed the seeds' turn order. | A seed is offered only while the passage begins ahead of the robot (`NoTiltSeedIsOfferedInsideAPassage`). Reference logs EQUAL x3; the controls' plans equal 5C's. |
| `level_extension` with wrist_1 alone does not pass the lanes; F2's best rolled posture is not executable. | The panel is not on the forearm's axis: rolled, it sits 0.11 m beside the route. F2's best posture has the panel 0.006 m inside the upper arm (no panel-against-arm rows in F2). | The seeds carry offsets on the pan, the lift, the elbow and wrist_2 too, chosen by the room in F2's model and the panel-to-arm distance in the plant's. A test pins that distance (0.05 m with B5's self links). |
| An admitted tilt seed also changes F2's cost (review of Task 7). | The passage clearance's target takes the best room of the poses offered this cycle; the tilt tests ran with that term off. | Kept: it is the target's rule as written, and the rolled plan pays nothing. Recorded here and pinned by a test. Raised at checkpoint 1: kept (user, 2026-12-10). |
| The showcase's worker stood still between the yard rows, and the route skipped the low beam (first layout). | The worker crossed a yard row; the detour around the pallet came within its trigger distance early, and it then stood where it had walked to. | The worker crosses walkway W2 on the east spine, on a leg of its own. A test keeps every earlier leg out of the trigger's reach. |
| The route passed the low beam at its end (second layout). | The pallet stood on the beam's row. The route around the pallet runs up to 1.5 m beside the row and stayed there to the beam. A stop between them (third layout) kept them apart in the tour alone (review of Tasks 8 and 9). | The pallet has a row of its own, 3 m or more from every other obstacle; the beam and the braces stand 3.7 m apart along their rows. Tests hold the distances. |
| The tour showed no re-plan at the pallet (review of Tasks 8 and 9). | The pallet stood fourth in the tour. The lidar had confirmed its box 100 s before its leg, so the leg's first route already avoided it. | The pallet stands on the tour's first leg, 5 m ahead of the start, as in `v2_unknown_pallet_nav`. The route is re-planned at 2.3 s. |
| 2 of 9 exits from a tilted cell's bay held under the beam (the tour over five seeds). | The bays are dead ends. Leaving from the cell's goal pose the robot faces the lane 0.3 m before the passage begins; tilt seeds are offered only before a passage. | The tour turns the robot on the spot in the bay first: 10 of 10 exits. Free drive stays exposed; the planner's part (no way back to the rolled plan inside a passage) is future work (user, checkpoint 2). |
| The showcase is not named `v2_showcase`. | `v2_*` is the set B1 to B4's tools walk, and they refuse turned obstacles. | `showcase_nav`, with the tilted cells outside `v2_*`. A test refuses a turned or yawed obstacle in any `v2_*` scenario. |
| The CP1 tool would have pooled a tilted cell's rows with the lane's walls (review of Task 10, before the sweep). | E3's cells hold one obstacle, so "the rows against the world" were the rows against it; the cache dropped the obstacle's name. In a tilted cell the walls give three quarters of the rows. | The cache keeps each row's obstacle, and the report takes the obstacles to report (`--obstacles`); its header and last line say which rows it holds. The tilted boxes are the primary table, every obstacle the check. |
| E3's numbers could not be set beside the tilted cells' (review of Task 10). | They date from 2026-11-18, before 5B, 5C and the tilt seeds. | A control stage reran two of E3's cells on the day's build. The error there is about half of E3's: the stack's change, not the tilt. |
| Four session tests failed since Task 7 (found by Task 11's suite run). | Their helpers write a copy of the installed `medium.yaml` with the passage commitment off; since Task 7 the file holds tilt seeds, which need the commitment. Task 7 ran the medium suite and the generated-session tests only. | The helpers drop the tilt seeds with the commitment. The whole campaign suite runs before a task that changes an installed config closes. |
| B5 alone held for good at the 1.05 m door in a first test of the stop check (Task 11's review tests). | The test widened the check's margin to 0.15 m, as F2's test does; B5 alone carries the panel 0.1498 m from wrist_1 there, so the check refused a pair of the robot with itself, which no re-plan avoids. | An artifact of the test's margin, not of the pipeline: the test for B5 alone uses the shipped margin (every cycle checked, none refused). |
| The mission cells of the final corpus did not say that F2 and B5 alone drive to the goal only (whole-branch review). | A lattice run without a goal script submits the scenario's goal; the in-process runs never read a mission's steps, and campaign B's cells carried that drive in a bag the final corpus drops. | First each mission cell carried `f2_b5_drive: final_goal`; then, on the user's ruling after the second review (2026-12-11), F2 and B5 alone do not run the mission cells. |
| F2's and B5 alone's runs of one cell in one directory would be pooled by the statistics (whole-branch review). | The perception and 5C statistics key a directory's runs by cell; before Task 11 a generated-route directory held one kind. | `perception_stats.summaries` refuses such a directory. |
| The recorded half of Task 11's comparison could not run. | The bags of campaign B's corpus went to the backup drive with the dated runs on 2026-12-03. | Closed on the generated half (user, 2026-12-11); the recorded-route runs were not made. |

## The freeze (2026-12-11)

On the user's word the pipeline is frozen at the tag `pipeline-frozen-2026-12-11` and merged into main. The shipped
defaults at the tag: `parallel_seeds: 1`, `workers.policy: true`, F2 at the 2.5 Hz profile, the tilt seeds on; the
final runs take the stop check (`--stop-check`). The reference logs of the tag are
[`reference_logs.json`](reference_logs.json): phase 5B's three runs, whose fingerprints have not changed since that
phase's close, and one perceived run per tilted cell (seed 1, as in Task 7's ensemble); `check_reference_logs.py`
reads this file by default and found the five runs equal in three repetitions. The final corpus is
[`corpus_final.json`](corpus_final.json). Phase 6 starts from the tag and decides `parallel_seeds`' default and F2's
rate on its host.
