# Campaign revision: tilted passages, the showcase, the final cell list (design)

Date: 2026-12-09. Status: approved by the user 2026-12-09. Branch: `campaign-revision` (rebased onto main c65e52fa on
2026-12-10, after spec 3's merge; Section 10 lists what that changed here).
Context: [roadmap](../../roadmap.md) step 7 (user decision 2026-11-03), "Phase 6 scope" (2026-12-05) and "From Phase
5A" (2026-10-30); the decision-log entries of 2026-11-18 (E3: the rerun owed on irregular passages) and 2026-11-22
(E5's B5 re-freeze moves here); [the spec 3 design](2026-12-09-mujoco-ros2-bridge-design.md) and
[ADR 0024](../../adr/0024-live-ros-stack-on-the-plant.md) (merged 2026-12-10), which leave B1-B4's routes in the
tables to this phase; the Phase 6 design (`2026-12-10-phase6-final-evaluation-design.md`, branch `phase6`, a draft),
which runs at this phase's freeze tag and reads its `corpus_final.json`.

## 1. Intent

The campaign revision is the last implementation phase. After it the pipeline and the cell list are frozen: Phase 6
only runs statistics, and the final baseline run produces the thesis tables.

It has three jobs.

1. **Tilted passages.** Obstacle boxes with roll and pitch, and cells that the robot passes only with the panel
   tilted by the wrist joints. They show that the planner fits the panel through irregular openings, and they give
   Phase 6's comparison of six against four arm joints cells that separate the two.
2. **The showcase.** One demo scenario for the Unity viewer that holds the tilted passages and one example of what the
   earlier phases added, so one live session drives through all of it (user, 2026-12-09).
3. **The freeze.** One final cell list, E3's margin measurement rerun on the tilted cells, and the re-freeze of B5 and
   F2 that E5 left here.

Why now: the roadmap places this phase after spec 3 and before Phase 6. Anything the pipeline still needs must land
here, because Phase 6 adds no implementation.

## 2. Goals, non-goals, anti-goals

**Goals**
- A scenario obstacle can carry roll, pitch and yaw. The plant, its lidar, B5, F2, the stop check, the route map,
  perception's map subtraction and the viewer all use the same tilted box.
- Two or three tilted cells in `scenarios_site_v2.yaml` that need the wrist joints (5.2), one tightness each.
- F2 passes them. Tilt seeds are built only if F2 as it is does not.
- `v2_showcase`: one scenario for the live demo, with the viewer drawing tilted boxes.
- E3's fixed-margin measurement rerun on the tilted cells.
- B5 alone runs on generated routes, so the final run compares it with F2 on the same route in every cell (5.7).
- One final corpus file, a frozen tag, and the records.

**Non-goals**
- No further additions to site V2. The user judged V2 rich enough with the cells added since 2026-10-30 (2026-12-09).
  This closes the "richer V2" item of the roadmap.
- No tilted geometry in the site itself: the Unity kit, the site builder, both exporters, the Nav2 map and the plant's
  site model stay as they are. Tilted boxes are scenario obstacles only (approach B, Section 4).
- B1-B4 do not run on the tilted cells (user, 2026-12-09). They are capability cells, like the low passes that B1-B4
  left on 2026-10-22: the baselines plan through an overhead member they cannot see, and B3 and B4 have no qualified
  tilted pose to reconfigure to. So MoveIt's planning scene and the baseline runner's clearance figure get no tilted
  boxes.
- No tilted obstacles in Unity's ROS simulation (the old Unity runs of B1-B5). That path stays in the repository
  unchanged and unmaintained (AGENTS.md, ADR 0024).
- No change to the baselines' door missions: the scenario-side fix for B3's and B4's stall at door B is Phase 6's
  (user, 2026-12-10).
- No tightness ladder on the tilted cells and no learned margin, whatever the E3 rerun shows.
- No seed counts, statistics or ablations: those are the final run's plan and Phase 6.
- No art for the showcase obstacles beyond a material.
- E5's Unity check stays undecided until the results chapter is planned (decision 2026-11-22).

**Anti-goals (a failure even if it works)**
- A change in any existing cell's results that nobody intended. With no tilted obstacle and no tilt seed offered, the
  reference logs stay EQUAL (`tools/plant/check_reference_logs.py`).
- A tilted cell that the robot also passes in a qualified pose, or with four arm joints. Then the cell shows nothing.
- Demo geometry that differs from the measured cells. A tilted passage stands in the showcase exactly as in its cell.
- ROS, physics, sensors or controllers in the `PlantViewer` scene (AGENTS.md, ADR 0020).

## 3. Constraints

- **Order.** Spec 3 is merged and this branch is rebased onto it (2026-12-10). Nothing here needs the bridge. The
  bridge builds its plant through the same `scenario_setup` as the in-process session, so the ROS path gets tilted
  boxes with no further work; `mobile_manipulator_plant_ros` is rebuilt and its suite run wherever the plant's types
  or the session change. The fanless Mac runs one timed workload at a time.
- AGENTS.md: ROS-free framework code stays ROS-free; runtime code in C++, tools and launch files in Python; no host
  paths in tracked files.
- The collision model, the plant's physics and B5's and F2's formulations do not change. Only the data that reaches
  them does, and F2's seed list if the tilt seeds are needed.
- The panel is a 1.2 m square, 0.04 m thick (`qualified_payload.json`). The qualified poses are `carry`,
  `vertical_carry` on either side, `fold`, `fold_back` and `level_extension`.
- Tuning and acceptance use ensembles of perturbed runs, never single runs. Tests and ensembles cover what a change
  can affect, not the full set.
- Process: TDD on the branch, one commit per fix, one Opus review per task, a review before any long run, merge and
  push on the user's word.

## 4. Approaches considered

**Where the showcase obstacles live (user chose B, 2026-12-09).**
- A. Cells only. Each tilted passage is a cell; the demo picks one cell per session with the viewer's scenario picker.
  Rejected: no continuous demo.
- **B. Cells plus one showcase scenario.** The cells carry the numbers. `v2_showcase` places the same obstacles for
  one free-drive session. The site is untouched, so no recorded route or reference log changes.
- C. Built into the site. Real kit art, present in every session. Rejected: it changes the Unity kit, the builder,
  both exporters, the Nav2 map and the plant's site model, and re-freezes every existing cell for a demo's sake.

**What a tilted cell must need (user chose A, 2026-12-09).**
- **A. The wrist joints.** The cell passes only with a tilt that the 4-joint mask cannot make (5.2). The 4-joint mask
  is expected to fail.
- B. Any oblique panel. Rejected: both masks and B5 alone already pitch the panel and roll it beside the robot, so
  such a cell separates nothing.

**When F2 offers a tilt seed, if tilt seeds are built (my call).**
- **Only where a tilt helps.** The planner already computes the room each pose leaves in a passage
  (`passage_room`, for the passage clearance target). A tilt seed joins the cycle's pose seeds only in front of a
  passage where its room beats the best room of the other poses. Ordinary doors and gates then see no new seed, and
  their plans and solve times stay as they are.
- In the default seed list. Rejected: Phase 5A measured about 8 % of plans won and a p99 near 100 ms against 70 ms,
  on every cycle of every cell.
- In front of every passage, as the edge-on seed is. Rejected: with one pose seed per cycle, more seeds in the turn
  order delay every other seed at every door.

**The size of the tilted set (my call).** Two or three cells, one tightness each. A ladder like E3's sixteen cells
would multiply the runs to answer a question the thesis does not ask.

## 5. Design

### 5.1 Orientation through the data path

A box gets a full orientation from the scenario file to every consumer. The collision model (`ObstacleBox` holds an
`Isometry3d`; support functions, SAT and FCL are general) and the plant's lidar (its BVH reads MuJoCo's geom
rotation) already take one. The narrowing is in the path that feeds them. Places found at main 8ca7932d:

| Stage | Where | Today | Change |
|---|---|---|---|
| Scenario format | `scenario_spec.cpp`: `kObstacleKeys`, `obstacle_problems`, `box_points` | exact key set, axis-aligned outline | optional `roll`, `pitch`, `yaw`; the outline is the tilted box's floor projection |
| Shared box | `known_world.hpp` `Box`; `known_world.cpp` `scenario_box` | centre, size, yaw | carry the orientation |
| Planner world | `World::set_static` (`world.cpp`) | rotation built from yaw | build it from the full orientation |
| Plant | `SceneBox` (`types.hpp`), `model_builder.cpp` `set_box` and `same_box`, `scenario_setup.cpp` | yaw quaternion | full quaternion, written and compared |
| Route map | `routing_inputs.cpp` `in_route_band`, `rasterize`; the Python copy in `plant_campaign.py` | upright box, yaw rectangle | the part of the tilted box inside the 0.02-0.60 m band |
| Perception | `MapSubtraction` (`Known`: centre, half, cos and sin of yaw); the hidden-obstacle audit in `session.cpp` | yaw only | full rotation; otherwise a tilted known box leaves its own lidar returns unexplained and appears as perceived boxes |
| Viewer stream | the Hello's `boxes` in `session.cpp`; `stream-protocol.md` | centre, size, yaw | the orientation, see below |
| Viewer | `PlantEnvironmentView.cs`; `tools/plant/view_run.py` | draws with yaw | draws the orientation |

Fixed here:
- **The format.** `roll`, `pitch`, `yaw` in radians, each optional and 0 by default, as fixed-axis RPY
  (R = Rz(yaw) Ry(pitch) Rx(roll)). The box turns about its own centre; the centre's height is `z + height / 2` as
  today. `size_x`, `size_y`, `height` are the box's own axes.
- **Unchanged numbers for upright boxes.** A box with no roll and no pitch goes through the same arithmetic as
  today, so the reference logs stay EQUAL. The Hello gains the new field only for a box that has roll or pitch, so
  other logs keep their Hello.
- **The route map may be conservative**, but each tilted cell and the showcase must keep a route through the passage.
- **The baseline runner refuses** a scenario with a tilted or yawed obstacle with a clear message
  (`tools/run_nav_scenario.py`: `check_plant_spec` for the plant backend, and the Unity path before it places
  obstacles). Not built: MoveIt's scene (`scene_diff.cpp`, the Octomap box), the runner's clearance outline
  (`navigate_run.cpp`), the site exporters, `ScenarioCommands.cs`, the draggable obstacles.

Evidence: unit tests per stage; one tilted box checked end to end (the plant's geometry, the lidar's returns, B5's
distance and the map subtraction agree; the existing distance-agreement test is the pattern); the reference logs.

### 5.2 The tilted cells

**What the arm can do (checked against the URDF's joint axes, 2026-12-09).** The roadmap names wrist_1 for pitch and
wrist_3 for roll. The axes say otherwise:
- Pitch with the arm forward comes from lift, elbow and wrist_2. Both arm masks have it, and B5 alone uses it.
- Roll with the arm swung to the side (pan near 90°) comes from the same three joints. Both masks have it; the low
  passes showed it needs about 1.3 m beside the robot.
- Roll with the arm forward comes from wrist_1 alone, which turns about the forearm's axis. Only the 6-joint mask
  has it.
- wrist_3 turns about the panel's normal. It spins the square panel in its own plane and does not tilt it.

The roadmap's wording is corrected with this phase's records.

**Cells.** Scenarios with their own scenario obstacles, all known, on free ground of site V2 (names may change):
- `v2_tilt_beam_nav`: a beam across the route that slopes sideways, in a confined lane. The panel passes rolled under
  it, and the lane leaves no room to swing the arm to the side, so the roll must come from wrist_1.
- `v2_tilt_gap_nav`: a gap whose sides lean, in a confined lane. The panel passes rolled between them, again by
  wrist_1.
- `v2_tilt_compound_nav`: an opening that needs roll and pitch together. Dropped if it cannot be built; two cells are
  enough for the claim.

The lane's sides are scenario obstacles of the cell (or site walls, where a place fits) and belong to the passage.

**Validity, found with the F2 bench before any closed-loop run.** A cell is valid when every qualified pose violates
the collision margin somewhere on the route through the passage, the bench finds a plan with six joints that keeps
it, and it finds none with four. The positions are chosen with the showcase in mind (5.3).

**Tilt seeds, only if needed.** F2 is measured first as it is: six joints and today's seeds. Its optimizer may reach
the tilted posture from a qualified seed, because the panel has no tilt bound. If F2 as it is meets the bar below,
no seed is added, and the roadmap's wrist-seed item closes with that result. If not: a configured list of tilt seeds
in the existing form `pose+joint:offset` (`MediumPlanner::seed_pose`, since Phase 5A), on the joints that tilt
(wrist_1 for roll, wrist_2 for pitch, both signs), offered under the rule of Section 4, with offsets tuned on the
tilted cells.

**The posture label.** F2 labels a plan left, right, lowered or comfort (`homotopy_label`); a tilted plan gets one of
those. A tilt label is added only if the ensembles show the plan flipping between a tilted and an untilted
candidate, and then so that plans in existing cells keep their labels.

**Acceptance (ensembles of 20 seeds, in one condition: realistic plant, perceived, lidar and stop check on, each
cell on its own `route:` as E3's cells are).** A generated route could go around a free-standing lane, and B5 alone
has no generated-route mode; one given route also makes the three runs like for like (amended with the plan,
2026-12-09).
- F2 passes each tilted cell in at least 18 of 20 runs with no contact, and the panel's measured orientation at the
  passage shows the tilt.
- F2 with the 4-joint mask (`medium_4joint.yaml`), same cells and seeds: expected not to pass. A cell it passes in
  more than 2 of 20 runs goes back to the bench; if it cannot be closed, it is dropped at checkpoint 1.
- B5 alone, same cells and seeds: recorded, whatever the outcome.
- No tilt seed is offered on the existing cells of the reference logs (they stay EQUAL).

### 5.3 The showcase and the viewer

- **`v2_showcase`.** One scenario with the tilted passages at their cells' positions (lane sides included), plus one
  tight gap, one low beam, the unknown pallet and one worker (workers set off by distance to the robot, so they work
  in free drive). Those four are copies placed where they fit; only the tilted passages must match their cells. The
  passages must not interfere: each keeps its approach and exit clear of the others. It is a demo scenario: no
  corpus lists it and no number comes from it.
- **Drawing.** The viewer draws each scenario box with its orientation and gives scenario boxes one distinct
  material. Display only, no colliders, as today.
- **Evidence.** A scripted tour (the viewer's `-scenario` and `-goal` options, or goals sent in sequence) drives
  through every showcase passage once on the realistic plant with lidar, in the perceived condition (the pallet is
  unknown), and its log is kept. The user looks at the rebuilt player at checkpoint 2.

### 5.4 E3's measurement on the tilted cells

The fixed-margin sweep of E3 (0.05, 0.04, 0.03, 0.02 m; realistic and ideal plant; seeds 1-20) with its analysis
(`margin_sweep.py`, `margin_analysis.py`, `margin_cp1.py`) on the tilted cells. The result is a short section in the
results file: whether the no-go of 2026-11-18 holds where the panel tilts. The margin stays 0.05 m either way; a
result that speaks for reopening the learned margin is recorded as future work.

### 5.5 The final cell list and the freeze

- **One corpus file**, `docs/experiments/campaign-revision/corpus_final.json`, with the sets: core (campaign B's
  nineteen V2 cells), low passes, tightness (E3's sixteen), workers (eight), unknown obstacles, tilted. Every existing
  V2 cell stays; none is dropped. Each cell names the methods that run on it, each method's expected outcome and its
  route source (generated, or the cell's own `route:`), and keeps the fields its source corpus carried (`goals`,
  `map_error`, `synthetic`). An expected outcome is the scenario's property, as in spec 3's results table: a known
  baseline fault on the plant (B1's abort at the chicane's goal, B2's overshoot, B3's and B4's stall at door B) is a
  result, not an expectation.
- **Methods per set.** B1-B4 run where they run today: not on the low passes, not on the synthetic E3 cells, not on
  the tilted cells. The tilted set runs F2, F2 with four joints, and B5 alone.
- **Routes.** F2 takes generated routes on the core, low-pass, worker and unknown-obstacle sets, and the cell's own
  route on the tightness and tilted sets. Recorded routes stay available for reproduction. Each baseline plans with
  its own footprint and map layers: that is the method, and the answer to the question spec 3 left here. B5 alone
  takes the same route source as F2 in every cell (5.7).
- **The freeze.** After the whole-branch review: a tag for the frozen pipeline (B5, F2, perception, worker policy,
  stop check and their configuration files), the reference logs regenerated at the tag, a row in the comparability
  log. This is E5's B5 re-freeze. The tag is set on the user's word. The freeze record states what Phase 6 reads
  from the tag and what no configuration file holds: `parallel_seeds`, `workers.policy` (true since 5C), F2's rate
  profile (2.5 Hz), and that the stop check is on (`--stop-check`, a command-line flag).
- Seeds per cell, the rate profile on the user's PC and the choice of table rows belong to the final run's plan.

### 5.6 Records

`docs/experiments/campaign-revision/results.md` with the problems and decisions table; the roadmap (step 7, the
decision log, "richer V2" closed, the wrist joints' roles corrected, the E3 follow-up closed); the scenario format's
documentation; the stream protocol; the runbook's demo section. An ADR only if a slice changes an ownership rule.

### 5.7 B5 alone on generated routes (user, 2026-12-10)

Today the session refuses generated routes without the medium layer (`Session`'s constructor: "generated routes
require the full medium/B5 hierarchy", from spec 2 Task 7), and `plant_campaign.py` refuses the b5 kind with
`--routes lattice`. The Phase 6 draft runs B5 alone on every set, and the thesis compares it with F2 (RQ2), so both
must drive the same route. Recorded routes are no substitute: the 5C worker cells and the unknown pallet have none,
and recorded routes differ slightly from generated ones (comparability log, 2026-11-19).

The restriction is a guard, not a missing mechanism: the closed-loop stepper already runs without the medium layer
(`ClosedLoopOptions::medium`, checked at every use, `adopt_route` included). The work:
- lift the guard in the session and in the campaign tool; the test that pins it
  (`RefusesRecordedInputsAndTheReducedHierarchy`) keeps the recorded-input half;
- B5 alone through the generated-goal path: a goal reached, a route update while driving, a goal behind the robot,
  cancel, the planning hold;
- B5 alone stays what it is: no worker policy (it needs the medium layer), the stop check and the perceived
  condition as for F2;
- the demo server takes `--b5-only` with `--routes lattice` as a consequence; the runbook says so.

Evidence: the tests; the reference logs EQUAL (no existing run changes); B5 alone on three core cells with known
B5-alone results (`v2_door_105_nav`, `v2_gate_right_swing_nav`, `v2_store_room_nav`), 20 seeds, generated against
recorded routes at the same commit. There is no bar: the comparison is reported at checkpoint 3, and a new kind of
failure on generated routes is a finding to fix before the freeze.

## 6. Slices and checkpoints

1. **Orientation through the data path** (5.1), with its tests and the reference logs.
2. **The tilted cells** (5.2): the bench, F2 as it is, tilt seeds if needed, the ensembles. **Checkpoint 1:** the
   cells, the results with the 4-joint mask and B5 alone, any dropped cell, whether seeds were needed, the label
   question.
3. **The showcase and the viewer** (5.3). **Checkpoint 2:** the user looks at the demo.
4. **E3's measurement, B5 alone on generated routes, the final corpus, the records** (5.4 to 5.7), then the
   whole-branch review.
   **Checkpoint 3:** the freeze and the merge, on the user's word.

## 7. Left to the builder

- How `Box` carries the orientation, and the Hello field's name and form, within "unchanged numbers for upright
  boxes".
- The route-band rasterization of a tilted box (exact slice or conservative).
- The passages' dimensions and positions, the lanes' widths, and, if seeds are built, their offsets and the margin by
  which a tilt seed's room must beat the others.
- The showcase's layout and its start pose.
- The scenario boxes' material.

## 8. Decisions

**The user's (2026-12-09).**
- V2 gets no further additions.
- The showcase: cells plus `v2_showcase` (approach B).
- The tilted cells must need the wrist joints.
- B1-B4 do not run on the tilted cells.
- B5 alone runs on generated routes; this phase lifts the restriction (2026-12-10).

**My calls, for the user to check.**
- Tilt seeds are built only if F2 as it is misses the bar, and are then offered only where their room in the passage
  beats every other pose's.
- Two or three tilted cells at one tightness; a cell that cannot be made valid is dropped.
- The tilted obstacles are known obstacles, not perceived ones.
- The bar: 18 of 20 without contact; the 4-joint mask at most 2 of 20; B5 alone recorded.
- One ensemble condition, Phase 5C's.
- Unity's ROS simulation and the site itself get no tilted obstacles.
- The final corpus keeps every existing V2 cell; baselines plan with their own footprint and map layers.
- Implementation waits for spec 3's merge.
- No tilt label in F2 unless the ensembles call for one.

## 9. Open

**At the freeze (the user's word at checkpoint 3).**
- The default of `parallel_seeds` (1 today). Phase 6 reads it from the tag.
- The two items the perception review left to the user (M10, M2).

## 10. What spec 3's merge changed here (2026-12-10)

- The branch is rebased onto main c65e52fa. The places of 5.1 are unchanged in kind; their lines moved (the Hello's
  boxes and the hidden-obstacle audit in `session.cpp`).
- The session now runs behind a plant interface (`SessionPlant`), in process or through the bridge (`RosPlant`).
  Both build the plant from `scenario_setup`, so one change serves both.
- The baseline runner has a plant backend (`run_nav_scenario.py --sim plant`); the refusal of 5.1 goes into its
  scenario check.
- AGENTS.md now gives the plant the physics, sensors and arm hardware of the ROS stack and leaves Unity's ROS
  simulator unmaintained: the non-goal above cites it.
- Spec 3's results give the baselines' outcomes on the plant; the final corpus's expected outcomes follow its table's
  rule (5.5).
- From the Phase 6 draft: it runs at this phase's tag, reads `corpus_final.json`, reruns the tilted cells' four-joint
  and B5-alone runs on the PC, fixes the door missions itself, and decides F2's rate on the PC. Its assumption that
  B5 alone runs on every set met a restriction of the session; the user ruled that this phase lifts it (5.7).
