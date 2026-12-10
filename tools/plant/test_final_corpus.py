"""The campaign revision's corpora (plan Tasks 5 and 12): every cell names a scenario of scenarios_site_v2.yaml."""
import json
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
SCENARIOS = ROOT / "ros2_ws/src/mobile_manipulator_navigation/config/scenarios_site_v2.yaml"
TILT = "docs/experiments/campaign-revision/corpus_tilt.json"
CORPORA = [TILT]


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
