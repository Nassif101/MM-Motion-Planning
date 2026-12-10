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
reached its goal in 40.9 s without contact (0 contact ticks, 0 substep contacts; minimum clearance 0.184 m). The
perception found the unknown crate 2.1 s after its first return and built nothing on the known tilted beam (0 phantom
boxes). The log's Hello carries `rpy` for the beam and the crate and none for the pallet; `view_run.py`'s scene built
from that Hello has the three geoms with the expected quaternions, and the replay check applied all 2,563 frames.

## Problems and decisions

| Problem | Cause | Resolution |
|---|---|---|
| The session tests of Tasks 2 to 4 need a scenario with a tilted box before the tilted cells exist (Task 5). | A session loads its scenario by name from the installed scenario file. | The fixture `tilt_fixture_nav` was added to the file. Its name is outside `v2_*`, so the cell-set guard (`ScenarioSet.InstalledV2ScenariosResolve`, 28 scenarios) and tools that list the `v2_*` cells do not see it. The probe ran on it instead of a temporary scenario. |
| A tall box that leans has a floor projection wider than its top and bottom faces together. | The two faces project apart; the side faces cover the span between them. | `box_points` samples all six faces of a tilted box. |
| The perception audit's bounds of a hidden box cannot be read from a session. | The audit keeps them private, and a 0.13 m wider extent does not change the audit's summary on the fixture. | The extent is a free function, `true_obstacle`, with its own unit tests; the session calls it. |
| MuJoCo's compiler normalizes a geom's quaternion. | `cos^2 + sin^2` is not exactly 1 in floating point. | The test of an upright scenario box's quaternion compares to 1e-15; that upright boxes keep their numbers bit for bit is what the reference logs check. |
