#!/usr/bin/env python3
"""Spec 3 Task 6 (design 5.4): F2 + B5 through ROS beside the same cell and seed in process, one row per run.

  python3 tools/plant/compare_ros_crosscheck.py ROOT

ROOT holds one directory per run, CELL-CONDITION, each with inprocess/ (plant_campaign's summary.json) and ros/ (the
framework node's summary.json and ros_timing.json, the bridge's plant_truth.json). Clearance and contacts come from
ground truth: the in-process summary's plant keys, the bridge's truth file. Runs are not expected to be identical;
the pass is the same outcome and no contact.
"""
import json
import sys
from pathlib import Path

COLUMNS = [("cell", "Cell"), ("condition", "Condition"), ("reached", "Reached (in process / ROS)"),
           ("end", "End"), ("time_s", "Time (s)"), ("clearance_m", "Smallest clearance (m)"), ("contacts", "Contact ticks"),
           ("late_steps", "Late steps (ROS)"), ("max_late_s", "Largest lateness (s)"),
           ("entry_lag_s", "Step-entry lag, max / mean (s, ROS)"), ("same_outcome", "Same outcome")]


def load(path):
    return json.loads(path.read_text()) if path.exists() else {}


def pair(a, b):
    show = lambda v: "-" if v is None else ("yes" if v is True else "no" if v is False else v)
    return f"{show(a)} / {show(b)}"


def row(run):
    cell, _, condition = run.name.rpartition("-")
    inproc, ros = load(run / "inprocess" / "summary.json"), load(run / "ros" / "summary.json")
    truth, timing = load(run / "ros" / "plant_truth.json"), load(run / "ros" / "ros_timing.json")
    return {"cell": cell, "condition": condition, "reached": pair(inproc.get("reached"), ros.get("reached")),
            "end": pair(inproc.get("end_status"), ros.get("end_status")),
            "time_s": pair(inproc.get("time_s"), ros.get("time_s")),
            "clearance_m": pair(inproc.get("plant_min_clearance_m"), truth.get("plant_min_clearance_m")),
            "contacts": pair(inproc.get("plant_contacts"), truth.get("plant_contacts")),
            "late_steps": f"{timing.get('late_steps', '-')} of {timing.get('steps', '-')}",
            "max_late_s": timing.get("max_late_s"),
            "entry_lag_s": pair(timing.get("max_entry_lag_s"), timing.get("mean_entry_lag_s")),
            # the same outcome: both runs there, the bridge's ground truth finished, reached or not alike, ended the same
            # way (stalled is not timeout)
            "same_outcome": "yes" if inproc and ros and truth.get("finished") is True
            and inproc.get("reached") == ros.get("reached") and inproc.get("end_status") == ros.get("end_status")
            else "no"}


def table(root):
    rows = [row(run) for run in sorted(Path(root).iterdir()) if (run / "inprocess").is_dir()]
    lines = ["| " + " | ".join(title for _, title in COLUMNS) + " |", "|" + "---|" * len(COLUMNS)]
    lines += ["| " + " | ".join(str(r[key]) for key, _ in COLUMNS) + " |" for r in rows]
    return "\n".join(lines)


if __name__ == "__main__":
    print(table(sys.argv[1]))
