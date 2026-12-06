"""The perception corpus against the scenarios it names (perception plan Task 0; Task 0-1 review I2)."""
import json
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
CORPUS = ROOT / "docs/experiments/perception/corpus_perception.json"
SCENARIOS = ROOT / "ros2_ws/src/mobile_manipulator_navigation/config/scenarios_site_v2.yaml"


def cells():
    return json.loads(CORPUS.read_text())["cells"]


def scenarios():
    return yaml.safe_load(SCENARIOS.read_text())["scenarios"]


def test_every_cell_names_a_scenario_and_a_set():
    known = scenarios()
    for cell in cells():
        assert cell["scenario"] in known, cell["cell"]
        assert cell["set"] in ("statics", "beams", "gaps", "workers", "stress", "maperror"), cell["cell"]
    assert len({c["cell"] for c in cells()}) == len(cells())


def test_a_map_error_narrows_the_gap_by_its_size():
    """Each map-error cell moves one brace straight towards the other: the gap between them shrinks by the offset (a
    brace moved along the route would measure nothing)."""
    known = scenarios()
    shifted = [c for c in cells() if c["set"] == "maperror"]
    assert len(shifted) == 40
    for cell in shifted:
        braces = {o["name"]: o for o in known[cell["scenario"]]["obstacles"]}
        assert len(cell["map_error"]) == 1
        offset = cell["map_error"][0]
        moved, other = braces[offset["box"]], next(o for n, o in braces.items() if n != offset["box"])
        assert moved.get("known", True) and other.get("known", True)
        axis = "x" if abs(moved["x"] - other["x"]) > abs(moved["y"] - other["y"]) else "y"
        across = offset["dx"] if axis == "x" else offset["dy"]
        along = offset["dy"] if axis == "x" else offset["dx"]
        assert along == 0.0, cell["cell"]
        before = abs(moved[axis] - other[axis])
        after = abs(moved[axis] + across - other[axis])
        size = abs(across)
        assert size in (0.01, 0.03, 0.05, 0.08, 0.12), cell["cell"]
        assert abs((before - after) - size) < 1e-12, f"{cell['cell']}: the gap must shrink by {size} m"
        assert cell["cell"].endswith(f"_me{round(size * 100):02d}")


def test_the_unknown_obstacles_are_flagged_in_the_scenarios():
    known = scenarios()
    for cell in cells():
        if cell["set"] in ("statics", "beams"):
            assert any(o.get("known") is False for o in known[cell["scenario"]]["obstacles"]), cell["cell"]
        if cell["set"] in ("gaps", "maperror"):
            assert all(o.get("known", True) for o in known[cell["scenario"]]["obstacles"]), cell["cell"]
