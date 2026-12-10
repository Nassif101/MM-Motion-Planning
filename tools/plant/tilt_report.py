"""Campaign revision Task 6: the arm's posture where a run passes a tilted passage: the pan, the forearm's roll
(wrist_1), wrist_2 and the panel's tilt (the roll and the pitch of its normal in the base's frame), at two true states:
where the base is nearest the passage's centre, and where the panel's centre is (the panel's crossing: with the arm
forward the panel is under a beam about 0.9 m before the base is). It tells a pass with the panel rolled by the forearm
(the pan near 0) from one with the arm swung aside.

The passage's centre is the point of the scenario's route (its `route`, else the line from the start to the goal)
nearest the mean centre of its turned obstacles (roll or pitch set). The panel comes from forward kinematics of the
plant's robot model (panel_clearance's reader of robot.xml). Roll and pitch have an obstacle's signs for a base heading
along +x: +roll lowers the panel's right (-y) side, +pitch lowers its front (+x) edge. The normal is read as
Rx(roll) Ry(pitch) z, the roll about the base's x axis first, so a panel on edge beside the base reads a quarter turn of
roll and no pitch; with both angles large this is not an obstacle's roll and pitch (Ry Rx) read back. A panel turned
upside down reads as the same plane.

A run counts as clean when it reached its goal without a contact (plant_campaign.contact: at a 50 Hz sample or at a
substep between two). A run without a summary or without states counts as not reached; a set's run directory without
a readable summary is named and not counted (its scenario is unknown).

    python3 tools/plant/tilt_report.py RUN_DIR... --scenario NAME

RUN_DIR is a run's directory (run.mmlog, summary.json) or a set's directory, whose runs of the scenario are taken.
"""
import argparse
import json
import math
import re
import statistics
import sys
from pathlib import Path

import numpy as np
import yaml

import panel_clearance as pc
import plant_campaign

ROOT = Path(__file__).resolve().parents[2]
SCENARIOS = ROOT / "ros2_ws/src/mobile_manipulator_navigation/config/scenarios_site_v2.yaml"
PAN, WRIST_1, WRIST_2 = 0, 3, 4  # places in a State's q (panel_clearance.ARM_JOINTS)

_robot = None


def tilt_of_normal(n):
    """(roll, pitch) of a plane with the normal n in the base's frame: n = Rx(roll) Ry(pitch) z, n or -n."""
    n = np.asarray(n, dtype=float)
    n = n / np.linalg.norm(n)
    if n[2] < 0.0:
        n = -n
    return math.atan2(-n[1], n[2]), math.asin(max(-1.0, min(1.0, n[0])))


def _model(robot):
    global _robot
    if robot is None:
        _robot = _robot if _robot is not None else pc.load_robot()
        robot = _robot
    return robot


def panel_tilt(q, robot=None):
    """(roll, pitch) of the panel in the base's frame with the arm at q."""
    R, _, half = pc._find_geom(_model(robot), dict(zip(pc.ARM_JOINTS, q)), pc.PANEL_GEOM)
    return tilt_of_normal(R[:, int(np.argmin(half))])


def panel_centre(state, robot=None):
    """The panel's centre (x, y) in the world at a true state."""
    values = {"base_x": state["x"], "base_y": state["y"], "base_yaw": state["yaw"], **dict(zip(pc.ARM_JOINTS, state["q"]))}
    _, c, _ = pc._find_geom(_model(robot), values, pc.PANEL_GEOM)
    return float(c[0]), float(c[1])


def posture(q, robot=None):
    roll, pitch = panel_tilt(q, robot)
    return {"pan": q[PAN], "wrist_1": q[WRIST_1], "wrist_2": q[WRIST_2], "roll": roll, "pitch": pitch}


def passage_centre(spec):
    """The point of the scenario's route nearest the mean centre of its turned obstacles."""
    turned = [o for o in spec.get("obstacles", []) if o.get("roll", 0.0) != 0.0 or o.get("pitch", 0.0) != 0.0]
    if not turned:
        raise ValueError("the scenario has no turned obstacle (roll or pitch set)")
    c = np.mean([[o["x"], o["y"]] for o in turned], axis=0)
    route = np.array(spec.get("route") or [spec["start"][:2], spec["goal"][:2]], dtype=float)
    best = None
    for a, b in zip(route[:-1], route[1:]):
        ab = b - a
        u = 0.0 if not ab.any() else min(1.0, max(0.0, float((c - a) @ ab / (ab @ ab))))
        p = a + u * ab
        if best is None or np.linalg.norm(c - p) < np.linalg.norm(c - best):
            best = p
    return float(best[0]), float(best[1])


def at_passage(states, centre, robot=None, of="base"):
    """The posture at the state whose base (of="base") or panel centre (of="panel") is nearest `centre`, with its t,
    x, y, yaw and that distance (distance_m); None without states."""
    if not states:
        return None
    if of not in ("base", "panel"):
        raise ValueError(f"of {of!r}: base|panel")

    def distance(s):
        x, y = (s["x"], s["y"]) if of == "base" else panel_centre(s, robot)
        return math.hypot(x - centre[0], y - centre[1])

    s = min(states, key=distance)
    return {"t": s["t"], "x": s["x"], "y": s["y"], "yaw": s["yaw"], "distance_m": distance(s),
            **posture(list(s["q"]), robot)}


def run_row(summary, states, centre, robot=None):
    """A run's row: reached, contact (the campaign's definition), and the postures at the passage by the base and by
    the panel (None without states). A run without states is not reached, whatever its summary says: it has no
    posture to show for the passage."""
    base = at_passage(states, centre, robot)
    return {"reached": bool(summary.get("reached")) and base is not None, "contact": plant_campaign.contact(summary),
            "base": base, "panel": at_passage(states, centre, robot, of="panel")}


def _summary(run):
    """A run's summary; {} without a readable one (none, or one cut short by a run that died writing it)."""
    try:
        data = json.loads((run / "summary.json").read_text())
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def _scenario(run):
    args = _summary(run).get("args", [])
    if not isinstance(args, list):
        return None
    return args[args.index("--scenario") + 1] if "--scenario" in args[:-1] else None


def _natural(p):
    return [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", p.name)]


def _is_run(path):
    return (path / "run.mmlog").exists() or (path / "summary.json").exists()


def runs_of(paths, scenario):
    """The run directories of `paths`: a run's directory as it is (ValueError when it ran another scenario), a set's
    directory as its runs of the scenario, in the order of their names (seed 2 before seed 10)."""
    out = []
    for path in map(Path, paths):
        if _is_run(path):
            ran = _scenario(path)
            if ran is not None and ran != scenario:
                raise ValueError(f"{path.name} ran {ran}, not {scenario}")
            out.append(path)
        else:
            out += sorted((p for p in path.iterdir() if p.is_dir() and _scenario(p) == scenario), key=_natural)
    return out


def unreadable_of(paths):
    """The run directories of the sets in `paths` whose summary names no scenario (a run that died): they are of no
    known scenario and runs_of leaves them out."""
    out = []
    for path in map(Path, paths):
        if not _is_run(path):
            out += sorted((p for p in path.iterdir() if p.is_dir() and _is_run(p) and _scenario(p) is None), key=_natural)
    return out


def summarize(rows, at="base"):
    """Over the runs' rows (run_row): how many reached, how many of them without a contact (clean), and the clean ones'
    postures at the passage by `at` (base|panel): the median roll and pitch and the largest |pan| (None without one)."""
    clean = [r[at] for r in rows if r["reached"] and not r["contact"] and r[at] is not None]
    return {"runs": len(rows), "reached": sum(1 for r in rows if r["reached"]),
            "clean": sum(1 for r in rows if r["reached"] and not r["contact"]),
            "roll_median": statistics.median(p["roll"] for p in clean) if clean else None,
            "pitch_median": statistics.median(p["pitch"] for p in clean) if clean else None,
            "pan_abs_max": max(abs(p["pan"]) for p in clean) if clean else None}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+", help="run directories or set directories")
    ap.add_argument("--scenario", required=True)
    args = ap.parse_args(argv)
    import medium_diag as md
    centre = passage_centre(yaml.safe_load(SCENARIOS.read_text())["scenarios"][args.scenario])
    runs = runs_of(args.runs, args.scenario)
    print(f"{args.scenario}: the passage at ({centre[0]:.2f}, {centre[1]:.2f}), {len(runs)} runs")
    print(f"{'':44s} {'':7s} {'':7s} | at the base's nearest state {'':14s} | at the panel's crossing")
    print(f"{'run':44s} {'reached':>7s} {'contact':>7s} | {'off m':>5s} {'pan':>6s} {'wrist_1':>7s} {'wrist_2':>7s} "
          f"{'roll':>6s} {'pitch':>6s} | {'off m':>5s} {'pan':>6s} {'wrist_1':>7s} {'roll':>6s} {'pitch':>6s}")
    rows = []
    for run in runs:
        log = run / "run.mmlog"
        try:
            states = md.states(md.frames_of(log)) if log.exists() else []
        except ValueError:  # no readable Hello
            states = []
        row = run_row(_summary(run), states, centre)
        rows.append(row)
        line = f"{run.name:44s} {str(row['reached']):>7s} {str(row['contact']):>7s} | "
        if row["base"] is None:
            print(line + "no states")
            continue
        b, p = row["base"], row["panel"]
        print(line + f"{b['distance_m']:5.2f} {b['pan']:6.2f} {b['wrist_1']:7.2f} {b['wrist_2']:7.2f} {b['roll']:6.2f} "
              f"{b['pitch']:6.2f} | {p['distance_m']:5.2f} {p['pan']:6.2f} {p['wrist_1']:7.2f} {p['roll']:6.2f} "
              f"{p['pitch']:6.2f}")
    for run in unreadable_of(args.runs):
        print(f"{run.name}: no summary, its scenario is unknown: NOT COUNTED")
    s = summarize(rows)
    print(f"reached {s['reached']}/{s['runs']}, without contact {s['clean']}/{s['runs']}")
    for at, label in (("base", "the base's nearest state"), ("panel", "the panel's crossing")):
        s = summarize(rows, at)
        if s["roll_median"] is not None:
            print(f"  the clean runs at {label}: roll median {s['roll_median']:.2f}, pitch median {s['pitch_median']:.2f}, "
                  f"largest |pan| {s['pan_abs_max']:.2f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
