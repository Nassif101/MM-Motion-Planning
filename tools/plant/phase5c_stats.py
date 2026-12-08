#!/usr/bin/env python3
"""Phase 5C's comparison of a set of runs against a baseline set on the same cells (phase 5C plan Task 1,
docs/superpowers/plans/2026-12-07-phase5c-workers.md).

  python3 tools/plant/phase5c_stats.py table --base DIR --new DIR [--gate]

DIR: one set of an ensemble (experiment_runs/<phase>/<NAME>/<set>), its runs' summary.json. Per cell, for each side:
goals reached, the runs with a robot contact and, from the summary's worker_stats (phase 5C runs), those with a contact
while the robot moved and those whose contacts all came while it stood still ("into a stopped robot": base speed under
0.02 m/s and yaw rate under 0.05 rad/s); the runs in which a worker was held over 20 s (a deadlock); the workers' held
time per run (the most held worker's, median and max); the smallest robot and panel distance to a worker over the runs
and the median of the runs' median distance (ticks with the worker within 3 m); the median time of the reached runs;
from the summary's worker_policy (runs with the policy on), the runs that took a route beside a standing worker, the
runs that took the long way round, the runs with a "blocked" report and the reports in all.
Fisher's exact one-sided p that the new set reaches less often. Runs from before phase 5C (perception's kept sets) have
no worker_stats: their contact split and distances are None.

--gate prints what fails (a significant loss, p < 0.05; on the new side a contact run while the robot moved, or a
contact run whose contact no 50 Hz sample saw: a touch between two samples is in the run's substep count only and
cannot be split) and exits 1 when anything does. --report-contacts (the perceived stress and walk-in sets, whose
contacts in the blind window are the documented limit): contacts are reported, not gated.
"""
import argparse
import statistics
import sys

import compare_variants
import perception_stats

DEADLOCK_S = 20.0  # a worker held longer than this is a deadlock in the tables (plan: Global Constraints)
P_FLAG = 0.05


def held_s(summary):
    """The most held worker's held time in a run (s); 0 without movers."""
    return max((m.get("blocked_s", 0.0) for m in summary.get("mover_status", [])), default=0.0)


def _side(runs):
    """The per-side numbers of one cell's runs (None entries: runs without a readable summary)."""
    read = [r for r in runs if r is not None]
    reached = [r for r in read if perception_stats.ok(r)]
    split = [r for r in read if "worker_stats" in r]
    whole = len(split) == len(read) and read
    stats = [w for r in split for w in r["worker_stats"]]

    def smallest(key):
        values = [w[key] for w in stats if w.get(key) is not None]
        return min(values) if values else None

    medians = [w["median_robot_m"] for w in stats if w.get("median_robot_m") is not None]
    held = [held_s(r) for r in read]
    policy = [r["worker_policy"] for r in read if "worker_policy" in r]
    on = len(policy) == len(read) and read
    moving = [any(w.get("contact_ticks_moving", 0) > 0 for w in r["worker_stats"]) for r in split]
    stopped = [not m and any(w.get("contact_ticks_stopped", 0) > 0 for w in r["worker_stats"])
               for r, m in zip(split, moving)]
    unsplit = [perception_stats.contact(r) and not m and not s for r, m, s in zip(split, moving, stopped)]
    return {
        "ok": (len(reached), len(runs)),
        "contact_runs": sum(perception_stats.contact(r) for r in read),
        "contact_moving_runs": sum(moving) if whole else None,
        "contact_stopped_runs": sum(stopped) if whole else None,
        "contact_unsplit_runs": sum(unsplit) if whole else None,
        "deadlock_runs": sum(h > DEADLOCK_S for h in held),
        "held_median_s": statistics.median(held) if held else None,
        "held_max_s": max(held) if held else None,
        "min_robot_m": smallest("min_robot_m") if whole else None,
        "min_panel_m": smallest("min_panel_m") if whole else None,
        "median_robot_m": statistics.median(medians) if whole and medians else None,
        "time": statistics.median(r["time_s"] for r in reached) if reached else None,
        "pass_beside_runs": sum(p.get("passes_beside", 0) > 0 for p in policy) if on else None,
        "detour_runs": sum(p.get("detours", 0) > 0 for p in policy) if on else None,
        "blocked_runs": sum(p.get("blocked_events", 0) > 0 for p in policy) if on else None,
        "blocked_events": sum(p.get("blocked_events", 0) for p in policy) if on else None,
    }


def rows(base_dir, new_dir):
    base, new = perception_stats.summaries(base_dir), perception_stats.summaries(new_dir)
    out = []
    for cell in sorted(set(base) | set(new)):
        b, n = _side(base.get(cell, [])), _side(new.get(cell, []))
        row = {"cell": cell, "base": b["ok"], "new": n["ok"],
               "p": compare_variants.fisher_greater(*b["ok"], *n["ok"]) if b["ok"][1] and n["ok"][1] else None,
               "time_base": b["time"], "time_new": n["time"]}
        for key in ("contact_runs", "contact_moving_runs", "contact_stopped_runs", "contact_unsplit_runs", "deadlock_runs",
                    "held_median_s",
                    "held_max_s", "min_robot_m", "min_panel_m", "median_robot_m", "pass_beside_runs", "detour_runs",
                    "blocked_runs", "blocked_events"):
            row[key] = n[key]
            row["base_" + key] = b[key]
        out.append(row)
    return out


def gate(table, contacts=True):
    failures = []
    for r in table:
        if r["p"] is not None and r["p"] < P_FLAG:
            failures.append(f"{r['cell']}: reached {r['new'][0]}/{r['new'][1]} against {r['base'][0]}/{r['base'][1]}, "
                            f"p = {r['p']:.3f}")
        if contacts and r["contact_moving_runs"]:
            failures.append(f"{r['cell']}: {r['contact_moving_runs']} run(s) with a contact while the robot moved")
        if contacts and r["contact_unsplit_runs"]:
            failures.append(f"{r['cell']}: {r['contact_unsplit_runs']} run(s) with a contact between samples (not split)")
    return failures


def _f(value, digits=2):
    return "-" if value is None else f"{value:.{digits}f}"


def _n(value):
    return "?" if value is None else str(value)


def markdown(table):
    lines = ["| cell | reached base / new | p | contact runs (moving / stopped) base / new | deadlocks base / new | "
             "held median / max (s) new | min robot / panel (m) new | median robot (m) new | time base / new (s) | "
             "runs beside / long way / blocked (new) |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for r in table:
        lines.append(
            f"| {r['cell']} | {r['base'][0]}/{r['base'][1]} / {r['new'][0]}/{r['new'][1]} | {_f(r['p'], 3)} | "
            f"{r['base_contact_runs']} ({_n(r['base_contact_moving_runs'])} / {_n(r['base_contact_stopped_runs'])}) / "
            f"{r['contact_runs']} ({_n(r['contact_moving_runs'])} / {_n(r['contact_stopped_runs'])}) | "
            f"{r['base_deadlock_runs']} / {r['deadlock_runs']} | {_f(r['held_median_s'], 1)} / {_f(r['held_max_s'], 1)} | "
            f"{_f(r['min_robot_m'], 3)} / {_f(r['min_panel_m'], 3)} | {_f(r['median_robot_m'])} | "
            f"{_f(r['time_base'], 1)} / {_f(r['time_new'], 1)} | "
            f"{_n(r['pass_beside_runs'])} / {_n(r['detour_runs'])} / {_n(r['blocked_runs'])} |")
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    t = sub.add_parser("table")
    t.add_argument("--base", required=True)
    t.add_argument("--new", required=True)
    t.add_argument("--gate", action="store_true")
    t.add_argument("--report-contacts", action="store_true", help="contacts are reported, not gated")
    args = parser.parse_args(argv)
    table = rows(args.base, args.new)
    print(markdown(table))
    if args.gate:
        failures = gate(table, contacts=not args.report_contacts)
        for f in failures:
            print("FAIL " + f)
        return 1 if failures else 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
