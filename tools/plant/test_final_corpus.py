"""The campaign revision's corpora (plan Tasks 5 and 12): every cell names a scenario of scenarios_site_v2.yaml."""
import json
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
SCENARIOS = ROOT / "ros2_ws/src/mobile_manipulator_navigation/config/scenarios_site_v2.yaml"
TILT = "docs/experiments/campaign-revision/corpus_tilt.json"
SHOWCASE = "docs/experiments/campaign-revision/corpus_showcase.json"
SHOWCASE_SCENARIO = "showcase_nav"
CORPORA = [TILT, SHOWCASE]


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
    # guard), and those tools do not take turned obstacles: the tilted cells and the showcase are named outside it
    for name, scenario in scenarios().items():
        if name.startswith("v2_"):
            assert not any(turned(o) for o in scenario.get("obstacles", [])), name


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


def test_the_tour_visits_a_point_behind_every_passage():
    # the goal script (the form a lattice cell's goals take): the two tilted cells' own goals, in their bays, and a
    # leg through each other passage (a goal on each side of it, the passage between them on the straight line)
    known = scenarios()
    (cell,) = cells(SHOWCASE)
    assert cell["scenario"] == SHOWCASE_SCENARIO
    script = json.loads((ROOT / cell["goals"]).read_text())
    targets = [goal["target"] for goal in script["goals"]]
    assert len({goal["id"] for goal in script["goals"]}) == len(targets)
    assert all(goal.get("after") == "previous" for goal in script["goals"])
    for tilted in cells(TILT):
        assert known[tilted["scenario"]]["goal"] in targets, tilted["scenario"]
    by_name = {o["name"]: o for o in known[SHOWCASE_SCENARIO]["obstacles"]}
    legs = list(zip([known[SHOWCASE_SCENARIO]["start"]] + targets[:-1], targets))

    def crossed(x, y):  # a leg along a row (constant y) with the point strictly between its ends
        return any(a[1] == b[1] == y and min(a[0], b[0]) + 1.5 < x < max(a[0], b[0]) - 1.5 for a, b in legs)

    assert crossed(by_name["low_beam"]["x"], by_name["low_beam"]["y"])
    assert crossed(by_name["pallet"]["x"], by_name["pallet"]["y"])
    assert crossed(by_name["brace_left"]["x"], 0.5 * (by_name["brace_left"]["y"] + by_name["brace_right"]["y"]))
    mover = known[SHOWCASE_SCENARIO]["movers"][0]
    assert crossed(0.5 * (mover["start"][0] + mover["end"][0]), 0.5 * (mover["start"][1] + mover["end"][1]))
