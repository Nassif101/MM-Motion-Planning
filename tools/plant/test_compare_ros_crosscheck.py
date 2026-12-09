"""Spec 3 Task 6: the cross-check table (tools/plant/compare_ros_crosscheck.py).

Run in the container: python3 -m pytest tools/plant/test_compare_ros_crosscheck.py
"""
import json

import compare_ros_crosscheck as crc


def write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data))


def test_a_row_puts_the_two_paths_side_by_side(tmp_path):
    run = tmp_path / "v2_open_yard_nav-given"
    write(run / "inprocess" / "summary.json", {"reached": True, "end_status": "goal_reached", "time_s": 46.26,
                                               "plant_min_clearance_m": 0.9, "plant_contacts": 0})
    write(run / "ros" / "summary.json", {"reached": True, "end_status": "goal_reached", "time_s": 47.0})
    write(run / "ros" / "plant_truth.json", {"plant_min_clearance_m": 0.85, "plant_contacts": 0, "finished": True})
    write(run / "ros" / "ros_timing.json", {"steps": 2350, "late_steps": 3, "max_late_s": 0.004,
                                            "max_entry_lag_s": 0.014, "mean_entry_lag_s": 0.002})
    row = crc.row(run)
    assert row == {"cell": "v2_open_yard_nav", "condition": "given", "reached": "yes / yes",
                   "end": "goal_reached / goal_reached", "time_s": "46.26 / 47.0", "clearance_m": "0.9 / 0.85",
                   "contacts": "0 / 0", "late_steps": "3 of 2350", "max_late_s": 0.004, "entry_lag_s": "0.014 / 0.002",
                   "same_outcome": "yes"}


def test_the_same_outcome_needs_the_same_end(tmp_path):
    run = tmp_path / "v2_worker_crossing_nav-given"
    write(run / "inprocess" / "summary.json", {"reached": False, "end_status": "stalled"})
    write(run / "ros" / "summary.json", {"reached": False, "end_status": "timeout"})
    assert crc.row(run)["same_outcome"] == "no"


def test_a_missing_ros_run_is_shown_not_dropped(tmp_path):
    run = tmp_path / "v2_door_105_nav-given"
    write(run / "inprocess" / "summary.json", {"reached": True, "end_status": "goal_reached", "time_s": 43.0,
                                               "plant_min_clearance_m": 0.1, "plant_contacts": 0})
    row = crc.row(run)
    assert row["reached"] == "yes / -" and row["same_outcome"] == "no"


def test_the_table_is_markdown_in_run_order(tmp_path):
    for name in ("b-given", "a-perceived"):
        write(tmp_path / name / "inprocess" / "summary.json", {"reached": False, "end_status": "timeout"})
    lines = crc.table(tmp_path).splitlines()
    assert lines[0].startswith("| Cell | Condition |") and len(lines) == 4
    assert "| a | perceived |" in lines[2]


def test_the_same_outcome_needs_the_bridges_finished_truth(tmp_path):
    run = tmp_path / "v2_open_yard_nav-given"
    write(run / "inprocess" / "summary.json", {"reached": True, "end_status": "goal_reached"})
    write(run / "ros" / "summary.json", {"reached": True, "end_status": "goal_reached"})
    assert crc.row(run)["same_outcome"] == "no"  # no plant_truth.json: contacts not known
    write(run / "ros" / "plant_truth.json", {"finished": False})
    assert crc.row(run)["same_outcome"] == "no"
    write(run / "ros" / "plant_truth.json", {"finished": True, "plant_contacts": 0})
    assert crc.row(run)["same_outcome"] == "yes"
