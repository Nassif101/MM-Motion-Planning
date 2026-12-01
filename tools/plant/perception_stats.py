#!/usr/bin/env python3
"""The perception phase's comparison of the given and the perceived condition on the same cells (perception plan
Task 5, docs/superpowers/plans/2026-12-01-perception.md).

  python3 tools/plant/perception_stats.py table --given DIR --perceived DIR [--gate]

DIR: one set of an ensemble (experiment_runs/perception/<NAME>/<set>), its runs' summary.json. Per cell: goals reached
in each condition (a goal script's success where a cell has one), Fisher's exact one-sided p that the perceived
condition reaches less often, the perceived runs with a contact, why runs did not reach, and from the perceived runs'
summaries the perception's counts: the worst run's time per scan (p99, ms; the budget is 30), the most boxes exported,
routes found blocked, and the validation audit's phantom boxes and detection delay where the run recorded them.
--gate prints what fails the phase's anti-goals (a contact run; a significant loss, p < 0.05; a phantom box) and exits
1 when anything does.
"""
import argparse
import json
import statistics
import sys
from collections import Counter
from pathlib import Path

import compare_variants
import plant_campaign

ROOT = Path(__file__).resolve().parents[2]
BUDGET_MS = 30.0


def summaries(directory):
    """{cell: [summary, ...]} of the runs under a set's directory."""
    cells = {}
    for path in sorted(Path(directory).glob("*/summary.json")):
        try:
            summary = json.loads(path.read_text())
        except (OSError, ValueError):
            continue
        cells.setdefault(summary.get("cell", path.parent.name), []).append(summary)
    return cells


def why(summary):
    if summary.get("stalled"):
        return "stalled"
    if summary.get("timed_out"):
        return "timeout"
    if "script_success" in summary and summary.get("reached"):
        return "script"  # the last goal reached, the script not fulfilled
    return summary.get("end_status", "?")


def rows(given_dir, perceived_dir):
    given, perceived = summaries(given_dir), summaries(perceived_dir)
    out = []
    for cell in sorted(set(given) | set(perceived)):
        g, p = given.get(cell, []), perceived.get(cell, [])
        g_ok, p_ok = sum(plant_campaign.succeeded(r) for r in g), sum(plant_campaign.succeeded(r) for r in p)
        stats = [r["perception_stats"] for r in p if "perception_stats" in r]
        audits = [r["perception_audit"] for r in p if "perception_audit" in r]
        delays = [d for a in audits for d in (a.get("detection_delay_s") or {}).values() if d is not None]
        out.append({
            "cell": cell, "given": (g_ok, len(g)), "perceived": (p_ok, len(p)),
            "p": compare_variants.fisher_greater(g_ok, len(g), p_ok, len(p)) if g and p else None,
            "contact_runs": sum((r.get("plant_contacts") or 0) > 0 for r in p),
            "given_contact_runs": sum((r.get("plant_contacts") or 0) > 0 for r in g),
            "not_reached": dict(Counter(why(r) for r in p if not plant_campaign.succeeded(r))),
            "time_given": statistics.median(r["time_s"] for r in g if plant_campaign.succeeded(r)) if g_ok else None,
            "time_perceived": statistics.median(r["time_s"] for r in p if plant_campaign.succeeded(r)) if p_ok else None,
            "min_clearance": min((r["plant_min_clearance_m"] for r in p if r.get("plant_min_clearance_m") is not None),
                                 default=None),
            "ms_p99": max((s["ms_p99"] for s in stats), default=None),
            "boxes_max": max((s.get("boxes_max", 0) for s in stats), default=None),
            "routes_invalidated": sum(s.get("routes_invalidated", 0) for s in stats) if stats else None,
            "phantom_boxes": sum(a.get("phantom_boxes", 0) for a in audits) if audits else None,
            "detection_delay_s": statistics.median(delays) if delays else None,
        })
    return out


def gate(table):
    """What fails the anti-goals: a perceived contact run, a significant loss against given, a phantom box."""
    problems = []
    for r in table:
        if r["contact_runs"]:
            problems.append(f"{r['cell']}: {r['contact_runs']} contact run(s) in the perceived condition")
        if r["p"] is not None and r["p"] < 0.05:
            problems.append(f"{r['cell']}: reached {r['perceived'][0]}/{r['perceived'][1]} against "
                            f"{r['given'][0]}/{r['given'][1]} given (p = {r['p']:.4f})")
        if r["phantom_boxes"]:
            problems.append(f"{r['cell']}: {r['phantom_boxes']} phantom box(es) on known geometry or the robot")
    return problems


def timing(perceived_dir):
    """The timing gate's numbers over a set's perceived runs: the worst run's p99 and the runs over the budget."""
    stats = [r["perception_stats"] for runs in summaries(perceived_dir).values() for r in runs if "perception_stats" in r]
    return {"runs": len(stats), "ms_p99_worst": max((s["ms_p99"] for s in stats), default=None),
            "over_budget_runs": sum(s["ms_p99"] > BUDGET_MS for s in stats)}


def markdown(table):
    fmt = lambda x, d=1: "-" if x is None else f"{x:.{d}f}"
    lines = ["| Cell | Given | Perceived | p | Contact runs | Not reached | Time given / perceived (s) | Min clearance (m) | "
             "Boxes | Routes blocked | Phantoms | Detection (s) | Perception p99 (ms) |",
             "|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|"]
    for r in table:
        reasons = ", ".join(f"{k} {v}" for k, v in sorted(r["not_reached"].items()))
        count = lambda x: "-" if x is None else str(x)
        lines.append(f"| {r['cell']} | {r['given'][0]}/{r['given'][1]} | {r['perceived'][0]}/{r['perceived'][1]} | "
                     f"{fmt(r['p'], 3)} | {r['contact_runs']} | {reasons} | {fmt(r['time_given'])} / {fmt(r['time_perceived'])} | "
                     f"{fmt(r['min_clearance'], 3)} | {count(r['boxes_max'])} | {count(r['routes_invalidated'])} | "
                     f"{count(r['phantom_boxes'])} | {fmt(r['detection_delay_s'], 2)} | {fmt(r['ms_p99'], 2)} |")
    g = (sum(r["given"][0] for r in table), sum(r["given"][1] for r in table))
    p = (sum(r["perceived"][0] for r in table), sum(r["perceived"][1] for r in table))
    lines.append(f"| **all** | {g[0]}/{g[1]} | {p[0]}/{p[1]} | | {sum(r['contact_runs'] for r in table)} | | | | | | | | |")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="step", required=True)
    t = sub.add_parser("table")
    t.add_argument("--given", required=True)
    t.add_argument("--perceived", required=True)
    t.add_argument("--gate", action="store_true")
    args = ap.parse_args(argv)
    table = rows(ROOT / args.given, ROOT / args.perceived)
    print(markdown(table))
    print(f"\ntiming: {timing(ROOT / args.perceived)} (budget {BUDGET_MS} ms a scan)")
    if args.gate:
        problems = gate(table)
        for problem in problems:
            print("GATE:", problem)
        return 1 if problems else 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
