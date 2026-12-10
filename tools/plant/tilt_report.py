"""Campaign revision Task 6: the arm's posture where a run passes a tilted passage: the pan, the forearm's roll
(wrist_1), wrist_2 and the panel's tilt (the roll and the pitch of its normal in the base's frame), at the true state
whose base is nearest the passage's centre. It tells a pass with the panel rolled by the forearm (the pan near 0) from
one with the arm swung aside.

The passage's centre is the point of the scenario's route (its `route`, else the line from the start to the goal)
nearest the mean centre of its turned obstacles (roll or pitch set). The panel's normal comes from forward kinematics
of the plant's robot model (panel_clearance's reader of robot.xml). Roll and pitch have an obstacle's signs for a base
heading along +x: +roll lowers the panel's right (-y) side, +pitch lowers its front (+x) edge; the roll is taken about
the base's x axis first, so a panel on edge beside the base reads a quarter turn of roll and no pitch. A panel turned
upside down reads as the same plane.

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

ROOT = Path(__file__).resolve().parents[2]
SCENARIOS = ROOT / "ros2_ws/src/mobile_manipulator_navigation/config/scenarios_site_v2.yaml"
PAN, WRIST_1, WRIST_2 = 0, 3, 4  # places in a State's q (panel_clearance.ARM_JOINTS)
NEAR_M = 0.3  # a run whose base came this near the passage's centre passed through it (or stands in it)

_robot = None


def tilt_of_normal(n):
    """(roll, pitch) of a plane with the normal n in the base's frame: n = Rx(roll) Ry(pitch) z, n or -n."""
    n = np.asarray(n, dtype=float)
    n = n / np.linalg.norm(n)
    if n[2] < 0.0:
        n = -n
    return math.atan2(-n[1], n[2]), math.asin(max(-1.0, min(1.0, n[0])))


def panel_tilt(q, robot=None):
    """(roll, pitch) of the panel in the base's frame with the arm at q."""
    global _robot
    if robot is None:
        _robot = _robot if _robot is not None else pc.load_robot()
        robot = _robot
    R, _, half = pc._find_geom(robot, dict(zip(pc.ARM_JOINTS, q)), pc.PANEL_GEOM)
    return tilt_of_normal(R[:, int(np.argmin(half))])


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


def at_passage(states, centre, robot=None):
    """The posture at the state nearest `centre`, with its t, x, y, yaw and distance_m; None without states."""
    if not states:
        return None
    s = min(states, key=lambda s: math.hypot(s["x"] - centre[0], s["y"] - centre[1]))
    return {"t": s["t"], "x": s["x"], "y": s["y"], "yaw": s["yaw"],
            "distance_m": math.hypot(s["x"] - centre[0], s["y"] - centre[1]), **posture(list(s["q"]), robot)}


def _summary(run):
    path = run / "summary.json"
    return json.loads(path.read_text()) if path.exists() else {}


def _scenario(run):
    args = _summary(run).get("args", [])
    return args[args.index("--scenario") + 1] if "--scenario" in args[:-1] else None


def runs_of(paths, scenario):
    """The run directories of `paths`: a run's directory as it is (ValueError when it ran another scenario), a set's
    directory as its runs of the scenario, in the order of their names (seed 2 before seed 10)."""
    def natural(p):
        return [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", p.name)]

    out = []
    for path in map(Path, paths):
        if (path / "run.mmlog").exists():
            ran = _scenario(path)
            if ran is not None and ran != scenario:
                raise ValueError(f"{path.name} ran {ran}, not {scenario}")
            out.append(path)
        else:
            out += sorted((p for p in path.iterdir() if (p / "run.mmlog").exists() and _scenario(p) == scenario),
                          key=natural)
    return out


def summarize(rows):
    """Over the runs' rows (reached, contacts, pan, roll, pitch): how many reached, how many of them without a contact
    (clean), and the clean ones' postures at the passage: the median roll and pitch and the largest |pan| (None
    without a clean run)."""
    clean = [r for r in rows if r["reached"] and not r["contacts"]]
    return {"runs": len(rows), "reached": sum(1 for r in rows if r["reached"]), "clean": len(clean),
            "roll_median": statistics.median(r["roll"] for r in clean) if clean else None,
            "pitch_median": statistics.median(r["pitch"] for r in clean) if clean else None,
            "pan_abs_max": max(abs(r["pan"]) for r in clean) if clean else None}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+", help="run directories or set directories")
    ap.add_argument("--scenario", required=True)
    args = ap.parse_args(argv)
    import medium_diag as md
    centre = passage_centre(yaml.safe_load(SCENARIOS.read_text())["scenarios"][args.scenario])
    runs = runs_of(args.runs, args.scenario)
    print(f"{args.scenario}: the passage at ({centre[0]:.2f}, {centre[1]:.2f}), {len(runs)} runs")
    print(f"{'run':44s} {'reached':>7s} {'contacts':>8s} {'off m':>6s} {'pan':>6s} {'wrist_1':>7s} {'wrist_2':>7s} "
          f"{'roll':>6s} {'pitch':>6s}")
    rows = []
    for run in runs:
        summary = _summary(run)
        row = at_passage(md.states(md.frames_of(run / "run.mmlog")), centre)
        if row is None:
            print(f"{run.name:44s} no states")
            continue
        row.update(reached=bool(summary.get("reached")), contacts=int(summary.get("plant_contacts") or 0))
        rows.append(row)
        print(f"{run.name:44s} {str(row['reached']):>7s} {row['contacts']:8d} {row['distance_m']:6.2f} {row['pan']:6.2f} "
              f"{row['wrist_1']:7.2f} {row['wrist_2']:7.2f} {row['roll']:6.2f} {row['pitch']:6.2f}")
    s = summarize(rows)
    print(f"reached {s['reached']}/{s['runs']}, without contact {s['clean']}/{s['runs']}" + (
        f"; those at the passage: roll median {s['roll_median']:.2f}, pitch median {s['pitch_median']:.2f}, "
        f"largest |pan| {s['pan_abs_max']:.2f}" if s["clean"] else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
