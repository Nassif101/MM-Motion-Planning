"""The campaign revision's corpora (plan Tasks 5 and 12): every cell names a scenario of scenarios_site_v2.yaml."""
import json
import math
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
SCENARIOS = ROOT / "ros2_ws/src/mobile_manipulator_navigation/config/scenarios_site_v2.yaml"
TILT = "docs/experiments/campaign-revision/corpus_tilt.json"
SHOWCASE = "docs/experiments/campaign-revision/corpus_showcase.json"
SHOWCASE_SCENARIO = "showcase_nav"
FINAL = "docs/experiments/campaign-revision/corpus_final.json"
CORPORA = [TILT, SHOWCASE, FINAL]


def scenarios():
    return yaml.safe_load(SCENARIOS.read_text())["scenarios"]


def cells(corpus):
    return json.loads((ROOT / corpus).read_text())["cells"]


@pytest.mark.parametrize("corpus", CORPORA)
def test_every_cell_names_a_scenario_of_the_file(corpus):
    known = scenarios()
    listed = cells(corpus)
    assert listed
    names = [cell["cell"] for cell in listed]
    assert len(set(names)) == len(names)
    for cell in listed:
        assert cell["scenario"] in known, cell


def test_a_tilted_cell_runs_on_its_own_route_through_a_turned_obstacle():
    known = scenarios()
    for cell in cells(TILT):
        assert cell.get("synthetic") is True and not cell.get("bag"), cell  # the scenario's route, no recorded bag
        scenario = known[cell["scenario"]]
        assert len(scenario["route"]) >= 2, cell
        assert any(o.get("roll", 0.0) != 0.0 or o.get("pitch", 0.0) != 0.0 for o in scenario["obstacles"]), cell
        assert all(o.get("known", True) for o in scenario["obstacles"]), cell  # design 5.2: all known


def turned(obstacle):
    return obstacle.get("roll", 0.0) != 0.0 or obstacle.get("pitch", 0.0) != 0.0


def test_no_v2_scenario_holds_a_turned_obstacle():
    # the v2_ names are the set the B1-B4 tooling walks (check_site_plans, the plan expectations, the scenario-set
    # guard), and those tools take upright boxes along the axes only (run_nav_scenario.check_upright_obstacles refuses
    # a yaw as well, design 5.1): the tilted cells and the showcase are named outside it
    for name, scenario in scenarios().items():
        if name.startswith("v2_"):
            for o in scenario.get("obstacles", []):
                assert not turned(o) and o.get("yaw", 0.0) == 0.0, (name, o["name"])


def test_the_showcase_holds_each_tilted_cell_exactly():
    # design 5.3: a tilted passage stands in the showcase exactly as in its cell. Every obstacle of each tilted cell is
    # in the showcase with the same fields; its name carries the cell's prefix (two cells share obstacle names)
    known = scenarios()
    showcase = {o["name"]: o for o in known[SHOWCASE_SCENARIO]["obstacles"]}
    assert len(showcase) == len(known[SHOWCASE_SCENARIO]["obstacles"]), "obstacle names are unique"
    for cell in cells(TILT):
        prefix = cell["scenario"].removesuffix("_nav")
        for obstacle in known[cell["scenario"]]["obstacles"]:
            placed = showcase.get(prefix + "_" + obstacle["name"])
            assert placed is not None, (cell["scenario"], obstacle["name"])
            assert {k: v for k, v in placed.items() if k != "name"} == {k: v for k, v in obstacle.items() if k != "name"}, placed


def test_the_showcase_adds_a_gap_a_low_beam_an_unknown_pallet_and_a_worker():
    # design 5.3: plus one tight gap, one low beam, the unknown pallet and one worker; copies of existing cells' objects
    known = scenarios()
    scenario = known[SHOWCASE_SCENARIO]
    by_name = {o["name"]: o for o in scenario["obstacles"]}
    size = lambda o: {k: o[k] for k in ("size_x", "size_y", "height") } | {"z": o.get("z"), "known": o.get("known", True)}
    source = lambda cell, name: next(o for o in known[cell]["obstacles"] if o["name"] == name)
    assert size(by_name["low_beam"]) == size(source("v2_low_beam_123_nav", "low_beam"))
    assert size(by_name["pallet"]) == size(source("v2_unknown_pallet_nav", "pallet"))
    for brace in ("brace_left", "brace_right"):
        assert size(by_name[brace]) == size(source("e3_gap_straight_1", brace))
    gap = abs(by_name["brace_left"]["y"] - by_name["brace_right"]["y"]) - by_name["brace_left"]["size_y"]
    assert gap == pytest.approx(0.60)
    assert len(scenario["movers"]) == 1
    assert scenario["arm_pose"] == "carry" and scenario["footprint_profile"] == "carry"


def tour():
    known = scenarios()
    (cell,) = cells(SHOWCASE)
    script = json.loads((ROOT / cell["goals"]).read_text())
    targets = [goal["target"] for goal in script["goals"]]
    return known, cell, script, targets, list(zip([known[SHOWCASE_SCENARIO]["start"]] + targets[:-1], targets))


def row_leg(legs, x, y, margin=1.5):
    """The index of the leg along the row y (both ends on it) with x between its ends, `margin` from each; None."""
    for index, (a, b) in enumerate(legs):
        if a[1] == b[1] == y and min(a[0], b[0]) + margin < x < max(a[0], b[0]) - margin:
            return index
    return None


def distance_to_leg(point, leg):
    (ax, ay, _), (bx, by, _) = leg
    dx, dy = bx - ax, by - ay
    u = max(0.0, min(1.0, ((point[0] - ax) * dx + (point[1] - ay) * dy) / (dx * dx + dy * dy))) if dx or dy else 0.0
    return ((ax + u * dx - point[0]) ** 2 + (ay + u * dy - point[1]) ** 2) ** 0.5


def test_the_tour_visits_a_point_behind_every_passage():
    # the goal script (the form a lattice cell's goals take): the two tilted cells' own goals, in their bays, and a
    # leg through each other passage (a goal on each side of it, the passage between them on the straight line)
    known, cell, script, targets, legs = tour()
    assert cell["scenario"] == SHOWCASE_SCENARIO
    assert len({goal["id"] for goal in script["goals"]}) == len(targets)
    assert all(goal.get("after") == "previous" for goal in script["goals"])
    for tilted in cells(TILT):
        assert known[tilted["scenario"]]["goal"] in targets, tilted["scenario"]
    by_name = {o["name"]: o for o in known[SHOWCASE_SCENARIO]["obstacles"]}
    assert by_name["brace_left"]["x"] == by_name["brace_right"]["x"]
    assert row_leg(legs, by_name["low_beam"]["x"], by_name["low_beam"]["y"]) is not None
    assert row_leg(legs, by_name["pallet"]["x"], by_name["pallet"]["y"]) is not None
    gap_y = 0.5 * (by_name["brace_left"]["y"] + by_name["brace_right"]["y"])
    assert row_leg(legs, by_name["brace_left"]["x"], gap_y) is not None
    mover = known[SHOWCASE_SCENARIO]["movers"][0]
    midpoint = (0.5 * (mover["start"][0] + mover["end"][0]), 0.5 * (mover["start"][1] + mover["end"][1]))
    assert row_leg(legs, *midpoint) is not None


def test_the_tour_turns_around_in_each_bay_before_it_leaves():
    # the bays are dead ends: the robot leaves through the lane it came by. Leaving straight from the cell's goal it
    # turns around while it drives, is facing the lane 0.3 m before the passage begins, and rarely gains the rolled
    # posture there (the tour over five seeds: 2 of 9 exits held under the beam). A stop that turns it on the spot
    # starts the exit as the cell starts its crossing: at rest, facing the lane.
    known, _, script, targets, _ = tour()
    for tilted in cells(TILT):
        goal = known[tilted["scenario"]]["goal"]
        turn = targets[targets.index(goal) + 1]
        assert turn[:2] == goal[:2], tilted["scenario"]
        assert abs(abs(turn[2] - goal[2]) - math.pi) < 1e-5, tilted["scenario"]


def test_the_pallet_is_met_on_the_tours_first_leg():
    # review of Tasks 8 and 9 (I1): the pallet is unknown until the lidar has confirmed it, and the lidar confirms it
    # from wherever it is seen (the first layout's tour had its box 100 s before its leg: the route was never
    # re-planned). On the first leg the first route runs through it, as in v2_unknown_pallet_nav.
    known, _, _, _, legs = tour()
    pallet = next(o for o in known[SHOWCASE_SCENARIO]["obstacles"] if o["name"] == "pallet")
    assert row_leg(legs, pallet["x"], pallet["y"]) == 0


def test_the_showcase_passages_keep_clear_of_one_another():
    # design 5.3: each passage keeps its approach and exit clear of the others, in the layout and not by the tour
    # alone (review I2: the pallet shared the low beam's row; the route around the pallet runs up to 1.5 m beside the
    # row and passed the beam at its end). The route planner sees the pallet (and, once walking, the worker), not the
    # raised beam and braces, so: nothing else within 3 m of the pallet, and the worker's trigger out of reach of
    # every leg before its own (the first layout's worker was set off by the detour around the pallet).
    known, _, _, _, legs = tour()
    scenario = known[SHOWCASE_SCENARIO]
    by_name = {o["name"]: o for o in scenario["obstacles"]}

    def box_gap(a, b):  # between two upright boxes' footprints (m; 0: they overlap)
        dx = abs(a["x"] - b["x"]) - 0.5 * (a["size_x"] + b["size_x"])
        dy = abs(a["y"] - b["y"]) - 0.5 * (a["size_y"] + b["size_y"])
        return (max(dx, 0.0) ** 2 + max(dy, 0.0) ** 2) ** 0.5

    copies = ["pallet", "low_beam", "brace_left", "brace_right"]
    for name in copies:
        assert not turned(by_name[name]) and by_name[name].get("yaw", 0.0) == 0.0, name
    for name, other in by_name.items():
        if name != "pallet":
            assert box_gap(by_name["pallet"], other) >= 3.0, name
    for name in ("brace_left", "brace_right"):
        assert box_gap(by_name["low_beam"], by_name[name]) >= 2.0, name
    for name, other in by_name.items():
        if name.startswith("tilt_"):
            for copy in copies:
                assert box_gap(by_name[copy], other) >= 0.75, (copy, name)
    mover = scenario["movers"][0]
    midpoint = (0.5 * (mover["start"][0] + mover["end"][0]), 0.5 * (mover["start"][1] + mover["end"][1]))
    own = row_leg(legs, *midpoint)
    for index, leg in enumerate(legs[:own]):  # the worker walks once: the legs after its own meet it standing
        assert distance_to_leg(midpoint, leg) > mover["trigger_distance_m"] + 1.5, index


# Task 12: the final corpus (design 5.5), the file the final run's matrix is derived from.
SETS = {"core": 16, "low_passes": 3, "tightness": 16, "workers": 8, "unknown": 1, "tilted": 2}
METHODS = ("b1", "b2", "b3", "b4", "b5", "f2", "f2_4joint")
OUTCOMES = ("reached", "no_plan", "not_reached", "blocked")
NOT_CELLS = (SHOWCASE_SCENARIO, "tilt_fixture_nav")  # the viewer's showcase and a test fixture
PLAN_EXPECTATIONS = ROOT / "docs/experiments/site-v2/plan-expectations.yaml"


def final():
    return cells(FINAL)


def test_every_v2_scenario_but_the_showcase_is_in_exactly_one_set():
    listed = final()
    assert sorted(cell["cell"] for cell in listed) == sorted(name for name in scenarios() if name not in NOT_CELLS)
    assert all(cell["cell"] == cell["scenario"] for cell in listed)
    sizes = {}
    for cell in listed:
        sizes[cell["set"]] = sizes.get(cell["set"], 0) + 1
    assert sizes == SETS
    known = scenarios()
    for cell in listed:  # a set is a property of the scenario
        scenario = known[cell["scenario"]]
        assert (cell["set"] == "workers") == bool(scenario.get("movers")), cell["cell"]
        assert (cell["set"] == "tightness") == cell["cell"].startswith("e3_"), cell["cell"]
        assert (cell["set"] == "tilted") == cell["cell"].startswith("tilt_"), cell["cell"]


def test_the_tilted_and_low_pass_and_tightness_sets_run_no_b1_to_b4():
    for cell in final():
        if cell["set"] in ("tilted", "low_passes", "tightness"):
            assert not set(cell["methods"]) & {"b1", "b2", "b3", "b4"}, cell["cell"]


def test_the_tilted_set_runs_f2_f2_4joint_and_b5():
    for cell in final():
        if cell["set"] == "tilted":
            assert sorted(cell["methods"]) == ["b5", "f2", "f2_4joint"], cell["cell"]
        else:
            assert "f2_4joint" not in cell["methods"], cell["cell"]
        # design 5.7: both on every cell they run, on the same route; they do not run the missions (below)
        mission = scenarios()[cell["scenario"]]["task"] == "mission"
        assert ({"b5", "f2"} <= set(cell["methods"])) == (not mission), cell["cell"]


def test_the_nav2_baselines_run_by_the_cells_task():
    # B1 and B2 drive with the arm fixed: the navigate cells. B3 and B4 reconfigure by a mission's script: the missions.
    # None of them on the two cells whose movers do not yield (the bridge's movers yield).
    known = scenarios()
    for cell in final():
        if cell["set"] in ("core", "workers", "unknown"):
            mission = known[cell["scenario"]]["task"] == "mission"
            nav2 = set() if cell.get("movers_no_yield") else {"b3", "b4"} if mission else {"b1", "b2"}
            assert set(cell["methods"]) - {"b5", "f2"} == nav2, cell["cell"]


def test_every_method_has_an_expected_outcome():
    for cell in final():
        assert cell["methods"] and set(cell["methods"]) <= set(METHODS), cell["cell"]
        assert len(set(cell["methods"])) == len(cell["methods"]), cell["cell"]
        assert sorted(cell["expected"]) == sorted(cell["methods"]), cell["cell"]
        assert set(cell["expected"].values()) <= set(OUTCOMES), cell["cell"]


def test_a_fixed_arm_baseline_expects_no_plan_where_the_carry_footprint_plans_none():
    # the scenario's property (design 5.5): docs/experiments/site-v2/plan-expectations.yaml, the plan-only outcome
    # per footprint; B1 and B2 drive in carry
    carry = {}
    for line in PLAN_EXPECTATIONS.read_text().splitlines():
        if line.startswith("v2_"):
            name, flags = line.split(":", 1)
            carry[name] = yaml.safe_load(flags)["carry"]
    for cell in final():
        for method in ("b1", "b2"):
            if method in cell["methods"]:
                assert (cell["expected"][method] == "no_plan") == (not carry[cell["cell"]]), (cell["cell"], method)


def test_an_own_route_cell_has_a_route_in_the_scenario_file():
    # "own": the cell's own route, not a generated one: the scenario's `route:`, or for a straight approach the line
    # from its start to its goal (make_case; the E3 straight cells carry no `route:`). The tightness and tilted sets
    known = scenarios()
    for cell in final():
        own = cell["set"] in ("tightness", "tilted")
        assert cell["routes"] == ("own" if own else "lattice"), cell["cell"]
        assert bool(cell.get("synthetic")) == own, cell["cell"]
        assert not cell.get("bag"), cell["cell"]  # recorded routes are not the final run's
        if own and "_straight_" not in cell["cell"]:
            assert len(known[cell["scenario"]]["route"]) >= 2, cell["cell"]
        if "_straight_" in cell["cell"]:
            assert "route" not in known[cell["scenario"]], cell["cell"]


def test_f2_and_b5_alone_do_not_run_the_mission_cells():
    # both whole-branch reviews, the user's ruling of 2026-12-11: the in-process runs never read a mission's steps, so
    # F2 and B5 alone would drive to the scenario's goal only: their navigate cell's drive on two missions, 3 m without
    # the loop on the third. A mission cell runs B3 and B4 alone; F2 and B5 alone are judged on the navigate cells
    known = scenarios()
    missions = [cell for cell in final() if known[cell["scenario"]]["task"] == "mission"]
    assert sorted(cell["cell"] for cell in missions) == [
        "v2_door_105_mission", "v2_scaffold_tunnel_mission", "v2_through_building_mission"]
    for cell in missions:
        assert sorted(cell["methods"]) == ["b3", "b4"], cell["cell"]
    assert all("f2_b5_drive" not in cell for cell in final())
    # the navigate twins that F2 and B5 alone run: the same start and goal
    for twin in ("v2_door_105", "v2_scaffold_tunnel"):
        nav, mission = known[twin + "_nav"], known[twin + "_mission"]
        assert (nav["start"], nav["goal"]) == (mission["start"], mission["goal"]), twin
        assert {"b5", "f2"} <= set(next(c for c in final() if c["cell"] == twin + "_nav")["methods"])


def test_blocked_is_expected_only_of_a_method_that_can_report_it():
    # the whole-branch review's M2: "blocked" is the worker policy's report and the policy needs the medium layer; B5
    # alone holds for the standing worker until its time is up: not reached
    stays = [cell for cell in final() if "blocked" in cell["expected"].values()]
    assert [cell["cell"] for cell in stays] == ["v2_worker_hallway_stays_nav"]
    for cell in stays:
        assert [m for m, outcome in cell["expected"].items() if outcome == "blocked"] == ["f2"], cell["cell"]
        assert cell["expected"]["b5"] == "not_reached", cell["cell"]


def test_a_cell_run_with_movers_that_do_not_yield_says_so():
    # the second whole-branch review's I1: the cut-in and the walk-in are run with movers that do not yield
    # (plant_campaign --movers-no-yield), which the ROS bridge of B1 and B2 does not have (its movers yield): the cell
    # carries the condition, so the final run's matrix cannot set the two side by side without seeing it
    known = scenarios()
    for cell in final():
        stress = "movers that do not yield" in known[cell["scenario"]]["description"]
        assert bool(cell.get("movers_no_yield")) == stress, cell["cell"]
    assert sorted(cell["cell"] for cell in final() if cell.get("movers_no_yield")) == [
        "v2_worker_cuts_in_nav", "v2_worker_walks_in_nav"]


def test_the_bridges_methods_do_not_run_the_cells_whose_movers_do_not_yield():
    # user, 2026-12-11: B1 and B2 leave the cut-in and the walk-in (B3 and B4 run missions only): a run of theirs
    # there would be with yielding movers, another condition than the cell's
    for cell in final():
        if cell.get("movers_no_yield"):
            assert not {"b1", "b2", "b3", "b4"} & set(cell["methods"]), cell["cell"]
            assert not {"b1", "b2", "b3", "b4"} & set(cell["expected"]), cell["cell"]


def test_a_fixed_footprint_is_not_reached_only_where_no_way_around_exists():
    # the second whole-branch review's I7: the right-swing gate stands free in the yard (two posts and a shelf), so
    # a method with a footprint wider than the gate can go around it; the scaffold tunnel's ledger spans its lane
    for cell in final():
        for method in ("b1", "b2", "b3", "b4"):
            if method in cell["methods"]:
                assert (cell["expected"][method] == "not_reached") == cell["cell"].startswith("v2_scaffold_tunnel_"), (
                    cell["cell"], method)


def test_the_four_joint_mask_is_expected_not_to_pass_and_the_file_ends_with_a_newline():
    for cell in final():
        if "f2_4joint" in cell["methods"]:
            assert cell["expected"]["f2_4joint"] == "not_reached", cell["cell"]
    assert (ROOT / FINAL).read_text().endswith("\n")
