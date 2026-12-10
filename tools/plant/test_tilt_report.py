"""Tests of tilt_report.py (campaign revision Task 6)."""
import json
import math

import pytest

import tilt_report as rep

CARRY = [0.0, 0.968, -1.735, 0.0, 0.767, 0.0]
VERTICAL_CARRY = [1.571, 0.0, 0.0, 0.0, 1.571, 0.0]


def state(x, y, q, t=0.0, yaw=0.0):
    return {"t": t, "x": x, "y": y, "yaw": yaw, "q": q}


def test_carry_is_level():
    roll, pitch = rep.panel_tilt(CARRY)
    assert abs(roll) < 1e-6 and abs(pitch) < 1e-6


def test_vertical_carry_is_a_quarter_roll():
    roll, pitch = rep.panel_tilt(VERTICAL_CARRY)
    assert abs(roll) == pytest.approx(math.pi / 2, abs=1e-3)  # the pose is rounded to 1.571
    assert abs(pitch) < 1e-3


def test_a_forearm_roll_tilts_the_panel_sideways():
    q = list(CARRY)
    q[3] += 0.5
    row = rep.posture(q)
    assert abs(row["roll"]) > 0.3
    assert row["pan"] == 0.0 and row["wrist_1"] == 0.5 and row["wrist_2"] == 0.767


def test_the_tilt_of_a_normal_has_an_obstacles_signs():
    # an obstacle's box: R = Ry(pitch) Rx(roll); +roll lowers its -y side, +pitch lowers its +x end
    assert rep.tilt_of_normal([0.0, -math.sin(0.3), math.cos(0.3)]) == (pytest.approx(0.3), pytest.approx(0.0))
    assert rep.tilt_of_normal([math.sin(0.2), 0.0, math.cos(0.2)]) == (pytest.approx(0.0), pytest.approx(0.2))
    assert rep.tilt_of_normal([0.0, 2.0 * math.sin(0.3), -2.0 * math.cos(0.3)]) == (pytest.approx(0.3), pytest.approx(0.0))
    # on edge beside the base: a quarter roll, no pitch
    assert rep.tilt_of_normal([0.0, -1.0, 0.0]) == (pytest.approx(math.pi / 2), pytest.approx(0.0))


def test_the_arm_rolls_and_pitches_the_panel_by_its_forearm_and_its_lift():
    # level_extension holds the panel level in front (the pose is rounded to 1.571, so within 1e-4): more lift tips
    # the front edge down (+pitch), the forearm rolled by +0.5 lowers the panel's right side (+roll)
    level = [0.0, 1.571, 0.0, 0.0, -1.571, 0.0]
    assert rep.panel_tilt(level) == (pytest.approx(0.0, abs=1e-4), pytest.approx(0.0, abs=1e-4))
    assert rep.panel_tilt([0.0, 1.771, 0.0, 0.0, -1.571, 0.0]) == (pytest.approx(0.0, abs=1e-4), pytest.approx(0.2, abs=1e-4))
    assert rep.panel_tilt([0.0, 1.571, 0.0, 0.5, -1.571, 0.0]) == (pytest.approx(0.5, abs=1e-4), pytest.approx(0.0, abs=1e-4))


def test_the_passage_is_the_routes_point_beside_the_turned_obstacles():
    spec = {"start": [-10.0, -1.7, 0.0], "goal": [-3.2, -1.7, 0.0], "route": [[-10.0, -1.7], [-3.2, -1.7]],
            "obstacles": [{"name": "wall", "x": -6.0, "y": -2.5, "size_x": 3.0, "size_y": 0.2, "height": 1.6},
                          {"name": "beam", "x": -6.0, "y": -1.7, "size_x": 0.2, "size_y": 1.78, "height": 0.2, "roll": -0.45},
                          {"name": "board", "x": -6.2, "y": -2.3, "size_x": 0.4, "size_y": 0.4, "height": 0.05, "pitch": 0.1}]}
    assert rep.passage_centre(spec) == (pytest.approx(-6.1), pytest.approx(-1.7))  # the two turned ones' mean, on the route
    del spec["route"]  # the line from the start to the goal then
    assert rep.passage_centre(spec) == (pytest.approx(-6.1), pytest.approx(-1.7))


def test_a_scenario_without_a_turned_obstacle_has_no_passage():
    spec = {"start": [0.0, 0.0, 0.0], "goal": [5.0, 0.0, 0.0],
            "obstacles": [{"name": "wall", "x": 2.0, "y": 1.0, "size_x": 3.0, "size_y": 0.2, "height": 1.6, "yaw": 0.3}]}
    with pytest.raises(ValueError, match="no turned obstacle"):
        rep.passage_centre(spec)


def test_the_row_is_of_the_state_nearest_the_passage():
    rolled = list(CARRY)
    rolled[3] += 0.5
    states = [state(-7.0, 1.3, CARRY, t=1.0), state(-6.1, 1.4, rolled, t=2.0), state(-5.0, 1.3, CARRY, t=3.0)]
    row = rep.at_passage(states, (-6.0, 1.3))
    assert row["t"] == 2.0 and row["distance_m"] == pytest.approx(math.hypot(0.1, 0.1))
    assert abs(row["roll"]) > 0.3 and row["pan"] == 0.0
    assert rep.at_passage([], (-6.0, 1.3)) is None


def write_run(directory, scenario, reached=True, contacts=0):
    directory.mkdir(parents=True)
    (directory / "run.mmlog").write_bytes(b"")
    (directory / "summary.json").write_text(json.dumps(
        {"args": ["--scenario", scenario, "--seed", "1"], "reached": reached, "plant_contacts": contacts}))


def test_a_set_directory_gives_its_runs_of_the_scenario(tmp_path):
    write_run(tmp_path / "set" / "tilt_beam_nav-f2-realistic-s2", "tilt_beam_nav")
    write_run(tmp_path / "set" / "tilt_beam_nav-f2-realistic-s1", "tilt_beam_nav")
    write_run(tmp_path / "set" / "tilt_gap_nav-f2-realistic-s1", "tilt_gap_nav")
    (tmp_path / "set" / "notes").mkdir()
    runs = rep.runs_of([tmp_path / "set"], "tilt_beam_nav")
    assert [r.name for r in runs] == ["tilt_beam_nav-f2-realistic-s1", "tilt_beam_nav-f2-realistic-s2"]
    # a run directory named itself is taken as it is, when it is of the scenario
    assert rep.runs_of([tmp_path / "set" / "tilt_gap_nav-f2-realistic-s1"], "tilt_gap_nav") == [
        tmp_path / "set" / "tilt_gap_nav-f2-realistic-s1"]
    with pytest.raises(ValueError, match="tilt_gap_nav-f2-realistic-s1 ran tilt_gap_nav"):
        rep.runs_of([tmp_path / "set" / "tilt_gap_nav-f2-realistic-s1"], "tilt_beam_nav")


def test_the_summary_counts_the_clean_passes_and_takes_their_postures():
    rows = [{"reached": True, "contacts": 0, "pan": 0.05, "roll": 0.5, "pitch": 0.1},
            {"reached": True, "contacts": 0, "pan": -0.2, "roll": 0.4, "pitch": 0.1},
            {"reached": True, "contacts": 2, "pan": 1.5, "roll": 0.0, "pitch": 0.0},
            {"reached": False, "contacts": 0, "pan": 0.0, "roll": 0.0, "pitch": 0.0}]
    assert rep.summarize(rows) == {"runs": 4, "reached": 3, "clean": 2, "roll_median": pytest.approx(0.45),
                                   "pitch_median": pytest.approx(0.1), "pan_abs_max": pytest.approx(0.2)}
    assert rep.summarize(rows[2:]) == {"runs": 2, "reached": 1, "clean": 0, "roll_median": None, "pitch_median": None,
                                       "pan_abs_max": None}
