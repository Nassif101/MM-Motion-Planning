#!/usr/bin/env python3
"""A closed-loop door set run by run: did it reach R4, which route led it in, how did the base pass the door (passage approach
slice 1, Task 6: docs/superpowers/plans/2026-12-03-passage-approach-slice1.md).

  python3 tools/plant/door_crossing_report.py SET_DIR [--against BASELINE_DIR] [--gate | --gate-r4] [--failures]

The set is corpus_door.json's: goal 1 in the hallway, goal 2 in R4. The base's true pose is read where it first passes the
door's mouth (y = 13.15, the base's front at the jambs) and its plane (y = 13.75), northwards, after goal 2 was accepted.
Script success needs goal 1 as well, which no route into R4 changes: --gate counts it (Task 6's gate as it was set), --gate-r4
the R4 goal.
"""
import argparse
import collections
import json
import math
import sys
from pathlib import Path

import medium_diag as md
import plant_campaign as pc
import plant_stream as ps

AXIS_X, AXIS_YAW = 7.825, math.pi / 2.0
MOUTH_Y, PLANE_Y = 13.15, 13.75
DOOR_HALF_WIDTH_M = 0.6  # a crossing this near the axis is at the door
GATE_OK, GATE_EAST, GATE_CELL, GATE_RUNS = 58, 19, 19, 60


def quantile(values, p):
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(p * len(ordered)))] if ordered else float("nan")


def spread(values):
    """(median, p90, maximum) of the magnitudes"""
    v = [abs(x) for x in values]
    return (quantile(v, 0.5), quantile(v, 0.9), max(v)) if v else (float("nan"),) * 3


def yaw_error(yaw):
    return math.remainder(yaw - AXIS_YAW, 2.0 * math.pi)


def crossing(states, y, after=-math.inf):
    """(sideways offset from the axis, yaw error, time) where the base first passes y northwards at the door; None."""
    for a, b in zip(states, states[1:]):
        if a["t"] < after or not a["y"] < y <= b["y"]:
            continue
        f = (y - a["y"]) / (b["y"] - a["y"])
        x = a["x"] + f * (b["x"] - a["x"]) - AXIS_X
        if abs(x) > DOOR_HALF_WIDTH_M:
            continue
        ea, eb = yaw_error(a["yaw"]), yaw_error(b["yaw"])
        return x, ea + f * math.remainder(eb - ea, 2.0 * math.pi), a["t"] + f * (b["t"] - a["t"])
    return None


def run_row(summary, states, routes):
    """One run: `states` as medium_diag.states gives them, `routes` the Route frames' headers."""
    goals = summary.get("goals", [])
    failed = next((i + 1 for i, g in enumerate(goals) if g["end_status"] != "goal_reached"), None)
    second = goals[1] if len(goals) > 1 else {}
    into = [r for r in routes if r.get("goal_id") == 2]
    passages = [p for p in (into[-1].get("approach") or [])] if into else []
    applied = passages[0] if passages and passages[0]["applied"] else None
    if not into:
        note = "no route"
    elif "approach" not in into[-1]:
        note = "off"
    else:
        note = passages[0]["reason"] if passages else "no passage"
    after = second.get("accepted_at", math.inf)
    r4 = second.get("end_status") == "goal_reached"
    stopped = md.stop_state(states) if not r4 and states else None
    return {"cell": summary["cell"], "seed": summary.get("seed"), "ok": bool(summary["script_success"]), "r4": r4,
            "contacts": summary.get("plant_contacts", 0), "clearance_m": summary.get("plant_min_clearance_m"),
            "contact": pc.contact(summary),  # the whole-branch review's I8: a contact between the samples counts too
            "failed_goal": failed, "end": goals[failed - 1]["end_status"] if failed else None,
            "time_s": second.get("duration_s"), "holds": sum(second.get("fallbacks", {}).values()),
            "hold_kinds": dict(second.get("fallbacks", {})), "cycles": second.get("following_cycles"),
            "run_in": applied["run_in_m"] if applied else None, "run_out": applied["run_out_m"] if applied else None,
            "note": note, "replans": len(into) - 1 if into else None,
            "applied_routes": sum(1 for r in into if any(p["applied"] for p in r.get("approach") or [])),
            "mouth": crossing(states, MOUTH_Y, after), "plane": crossing(states, PLANE_Y, after),
            "stop": (stopped["x"] - AXIS_X, stopped["y"], yaw_error(stopped["yaw"])) if stopped else None}


def load(root):
    rows = []
    for path in sorted(Path(root).glob("*/summary.json")):
        log = path.parent / "run.mmlog"
        frames = md.frames_of(log) if log.exists() else []
        rows.append(dict(run_row(json.loads(path.read_text()), md.states(frames) if frames else [],
                                 [h for kind, h, _ in frames if kind == ps.ROUTE]), name=path.parent.name))
    return rows


def table(rows):
    """Per cell, and "all"."""
    out = {}
    for cell in [*dict.fromkeys(r["cell"] for r in rows), "all"]:
        part = [r for r in rows if cell in (r["cell"], "all")]
        r4 = [r for r in part if r["r4"]]
        out[cell] = {
            "runs": len(part), "ok": sum(1 for r in part if r["ok"]), "r4": len(r4), "contact_runs": sum(1 for r in part if r["contact"]),
            "time_s": quantile([r["time_s"] for r in r4], 0.5), "holds": quantile([r["holds"] for r in part], 0.5),
            "holds_sum": sum(r["holds"] for r in part), "replans": sum(r["replans"] or 0 for r in part),
            "run_ins": dict(collections.Counter(r["run_in"] for r in part)),
            "run_outs": dict(collections.Counter(r["run_out"] for r in part)),
            "notes": dict(collections.Counter(r["note"] for r in part if r["note"])),
            "clearance_m": min((r["clearance_m"] for r in part if r["clearance_m"] is not None), default=float("nan")),
            **{f"{where}_{what}": spread([r[where][i] for r in part if r[where]])
               for where in ("mouth", "plane") for i, what in enumerate(("x", "yaw"))},
            **{f"{where}_n": sum(1 for r in part if r[where]) for where in ("mouth", "plane")}}
    return out


def gate(rows):
    problems = []
    if len(rows) != GATE_RUNS:
        problems.append(f"{len(rows)} runs, not {GATE_RUNS}")
    ok = sum(1 for r in rows if r["ok"])
    if ok < GATE_OK:
        problems.append(f"{ok} by script success, under {GATE_OK}")
    east = sum(1 for r in rows if r["ok"] and r["cell"] == "r4_from_east")
    if east < GATE_EAST:
        problems.append(f"{east} by script success from the east, under {GATE_EAST}")
    contacts = sum(1 for r in rows if r["contact"])
    if contacts:
        problems.append(f"{contacts} contact runs")
    return problems


def gate_r4(rows):
    problems = []
    if len(rows) != GATE_RUNS:
        problems.append(f"{len(rows)} runs, not {GATE_RUNS}")
    cells = table(rows)
    if cells["all"]["r4"] < GATE_OK:
        problems.append(f"{cells['all']['r4']} reached R4, under {GATE_OK}")
    problems += [f"{cell}: {t['r4']} reached R4, under {GATE_CELL}" for cell, t in cells.items()
                 if cell != "all" and t["r4"] < GATE_CELL]
    if cells["all"]["contact_runs"]:
        problems.append(f"{cells['all']['contact_runs']} contact runs")
    return problems


def _print(name, rows):
    print(f"== {name}")
    for cell, t in table(rows).items():
        triple = lambda v: " / ".join(f"{x:.3f}" for x in v)
        print(f"{cell}: R4 reached {t['r4']} of {t['runs']} (script success {t['ok']}), contact runs {t['contact_runs']}, time to R4 {t['time_s']:.1f} s (median), "
              f"holds {t['holds']} (median) {t['holds_sum']} (sum), re-plans {t['replans']}, "
              f"smallest clearance {1000 * t['clearance_m']:.0f} mm")
        print(f"  run-ins {t['run_ins']}, run-outs {t['run_outs']}, notes {t['notes']}")
        for where in ("mouth", "plane"):
            print(f"  at the {where} ({t[where + '_n']} runs; median / p90 / max): sideways {triple(t[where + '_x'])} m, "
                  f"heading {triple(t[where + '_yaw'])} rad")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("set")
    parser.add_argument("--against")
    parser.add_argument("--gate", action="store_true")
    parser.add_argument("--gate-r4", action="store_true")
    parser.add_argument("--failures", action="store_true")
    args = parser.parse_args(argv)
    rows = load(args.set)
    if args.against:
        _print(args.against, load(args.against))
    _print(args.set, rows)
    if args.failures:
        for r in rows:
            if not r["ok"] or r["contact"]:
                print(f"{r['name']}: R4 {'reached' if r['r4'] else 'not reached'}, goal {r['failed_goal']} {r['end']}, contacts {r['contacts']}, note {r['note']!r}, run-in "
                      f"{r['run_in']}, run-out {r['run_out']}, re-plans {r['replans']}, stopped at (sideways m, y, heading rad) "
                      f"{r['stop'] and tuple(round(v, 3) for v in r['stop'])}, mouth {r['mouth'] and tuple(round(v, 3) for v in r['mouth'])}, "
                      f"plane {r['plane'] and tuple(round(v, 3) for v in r['plane'])}, holds {r['hold_kinds']}")
    if not args.gate and not args.gate_r4:
        return 0
    problems = (gate(rows) if args.gate else []) + (gate_r4(rows) if args.gate_r4 else [])
    for problem in problems:
        print(f"GATE: {problem}")
    print("gate passed" if not problems else "gate failed")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
