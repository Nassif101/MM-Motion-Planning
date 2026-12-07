#!/usr/bin/env python3
"""The perception phase's comparison of the given and the perceived condition on the same cells (perception plan
Task 5, docs/superpowers/plans/2026-12-01-perception.md).

  python3 tools/plant/perception_stats.py table --given DIR --perceived DIR [--gate]

DIR: one set of an ensemble (experiment_runs/perception/<NAME>/<set>), its runs' summary.json. Per cell: goals reached
in each condition (a goal script's success where a cell has one), Fisher's exact one-sided p that the perceived
condition reaches less often, the perceived runs with a contact, why runs did not reach, and from the perceived runs'
summaries the perception's counts: the worst run's time per scan (p99, ms; the budget is 30), the most boxes exported,
routes found blocked, and the validation audit's phantom boxes and detection delay where the run recorded them; with
the stop check on (Task 7), its refusal episodes and those with an incident (no room to stop, or an intrusion).
--gate prints what fails the phase's anti-goals (a contact run; a significant loss, p < 0.05; a phantom box) and exits
1 when anything does. A contact run has a robot contact at a 50 Hz sample (plant_contacts) or at a physics substep
between them (plant_substep_contacts, Task 6b); a run that did not record the substep count fails the gate.
"""
import argparse
import json
import re
import statistics
import sys
from collections import Counter
from pathlib import Path

import compare_variants
import plant_campaign
import plant_stream as ps

ROOT = Path(__file__).resolve().parents[2]
BUDGET_MS = 30.0


RUN_CELL = re.compile(r"^(?P<cell>.+?)-(?:f2|b5)-(?:ideal|realistic)(?:-|$)")


def summaries(directory):
    """{cell: [summary, ...]} of the runs under a set's directory. A run directory without a readable summary (the run
    died) is a None entry under the cell its name gives (Task 4-5 review I3: it counts, as a run not reached)."""
    cells = {}
    root = Path(directory)
    if not root.is_dir():
        return cells
    for run_dir in sorted(p for p in root.iterdir() if p.is_dir()):
        try:
            summary = json.loads((run_dir / "summary.json").read_text())
        except (OSError, ValueError):
            m = RUN_CELL.match(run_dir.name)
            cells.setdefault(m.group("cell") if m else re.sub(r"-s\d+(-n)?$", "", run_dir.name), []).append(None)
            continue
        check = summary.get("stop_check")
        if check is not None and "incident_episodes" not in check:  # a run from before the split (Task 7)
            check["incident_cycles"] = check.pop("incidents", 0)
            check["incident_episodes"] = incident_episodes(run_dir / "run.mmlog") if check.get("episodes") else 0
        cells.setdefault(summary.get("cell", run_dir.name), []).append(summary)
    return cells


def incident_episodes(log_path):
    """The stop check's episodes with an incident, from a run log: the session records one stop_check event with
    incident true per such episode (at its start, or when it becomes one). For runs whose summary counted only the
    incident cycles (its legacy "incidents")."""
    return sum(1 for kind, header, _ in ps.RunLog(log_path).frames()
               if kind == ps.EVENT and header.get("event") == "stop_check" and header.get("incident"))


def ok(summary):
    return summary is not None and plant_campaign.succeeded(summary)


contact = plant_campaign.contact  # a contact at a 50 Hz sample or at a physics substep (perception plan Task 6b)


def why(summary):
    if summary is None:
        return "no summary"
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
        g_ok, p_ok = sum(ok(r) for r in g), sum(ok(r) for r in p)
        p_read, g_read = [r for r in p if r is not None], [r for r in g if r is not None]
        stats = [r["perception_stats"] for r in p_read if "perception_stats" in r]
        audits = [r["perception_audit"] for r in p_read if "perception_audit" in r]
        checks = [r["stop_check"] for r in p_read if "stop_check" in r]  # perception plan Task 7: runs with the check on
        delays = [d for a in audits for d in (a.get("detection_delay_s") or {}).values() if d is not None]
        out.append({
            "cell": cell, "given": (g_ok, len(g)), "perceived": (p_ok, len(p)),
            "p": compare_variants.fisher_greater(g_ok, len(g), p_ok, len(p)) if g and p else None,
            "contact_runs": sum(contact(r) for r in p_read),
            "given_contact_runs": sum(contact(r) for r in g_read),
            "no_summary": (len(g) - len(g_read), len(p) - len(p_read)),
            "no_substep_count": tuple(sum("plant_substep_contacts" not in r for r in side) for side in (g_read, p_read)),
            "not_reached": dict(Counter(why(r) for r in p if not ok(r))),
            "time_given": statistics.median(r["time_s"] for r in g_read if ok(r)) if g_ok else None,
            "time_perceived": statistics.median(r["time_s"] for r in p_read if ok(r)) if p_ok else None,
            "min_clearance": min((r["plant_min_clearance_m"] for r in p_read if r.get("plant_min_clearance_m") is not None),
                                 default=None),
            "ms_p99": max((s["ms_p99"] for s in stats), default=None),
            "boxes_max": max((s.get("boxes_max", 0) for s in stats), default=None),
            "routes_invalidated": sum(s.get("routes_invalidated", 0) for s in stats) if stats else None,
            "phantom_boxes": sum(a.get("phantom_boxes", 0) for a in audits) if audits else None,
            "detection_delay_s": statistics.median(delays) if delays else None,
            # Task 7: the stop check's refusal episodes, those with an incident, the refused cycles, the incident cycles
            # and the re-plans over the cell's runs
            "stop": {k: sum(c.get(k, 0) for c in checks)
                     for k in ("episodes", "incident_episodes", "holds", "incident_cycles", "replans")}
                    if checks else None,
            "stop_ms_p99": max((c.get("ms_p99", 0.0) for c in checks), default=None),
            "workers": workers_of(audits),
        })
    return out


def workers_of(audits):
    """Task 9, a cell's runs with movers: the worst run's p95 track position and velocity error, the mean position error
    over the runs, the median detection delay over every worker seen, the workers the lidar saw but no track matched,
    the ghost tracks, ghost boxes and ghost holds over the runs, and the longest untracked time near the robot."""
    with_movers = [a for a in audits if "workers" in a]
    if not with_movers:
        return None
    def values(key, stat):
        return [a[key][stat] for a in with_movers if a.get(key, {}).get(stat) is not None]
    walks = [w for a in with_movers for w in a["workers"].values()]
    delays = [w["detection_delay_s"] for w in walks if w.get("detection_delay_s") is not None]
    means = values("track_position_error_m", "mean")
    return {"pos_err_p95": max(values("track_position_error_m", "p95"), default=None),
            "pos_err_mean": statistics.mean(means) if means else None,
            "vel_err_p95": max(values("track_velocity_error_mps", "p95"), default=None),
            "delay_median": statistics.median(delays) if delays else None,
            "undetected": sum(1 for w in walks if w.get("first_return_s") is not None and w.get("first_track_s") is None),
            "ghost_tracks": sum(a.get("ghost_tracks", 0) for a in with_movers),
            "ghost_boxes": sum(a.get("ghost_boxes", 0) for a in with_movers),
            "ghost_holds": sum(a.get("ghost_holds", 0) for a in with_movers),
            "ghost_box_longest_s": max((a.get("ghost_box_longest_s", 0.0) for a in with_movers), default=None),
            "untracked_near_s": max((a.get("untracked_near_s", 0.0) for a in with_movers), default=None)}


def gate(table, stress=False):
    """What fails the anti-goals: a perceived contact run, a significant loss against given, a phantom box; and what
    makes the comparison unsound (review I3): runs without a summary or without the substep contact count, unequal run
    counts, a cell on one side only, a contact run in the given condition (the baseline itself is broken). `stress`
    (the stress set, checkpoint 3 ruling, the user 2026-12-06): the perceived condition's contact runs and its loss
    against given are the measured limit of perception's latency, reported, not gated; the given condition's are."""
    problems = []
    for r in table:
        if r["given"][1] == 0 or r["perceived"][1] == 0:
            problems.append(f"{r['cell']}: no {'perceived' if r['perceived'][1] == 0 else 'given'} runs")
            continue
        if r["perceived"][1] != r["given"][1]:
            problems.append(f"{r['cell']}: {r['perceived'][1]} perceived runs against {r['given'][1]} given")
        for side, missing in zip(("given", "perceived"), r["no_summary"]):
            if missing:
                problems.append(f"{r['cell']}: {missing} run(s) without a summary ({side})")
        for side, missing in zip(("given", "perceived"), r["no_substep_count"]):
            if missing:  # Task 6b: its "no contact" is blind between the 50 Hz samples
                problems.append(f"{r['cell']}: {missing} run(s) without the substep contact count ({side})")
        if r["given_contact_runs"]:
            problems.append(f"{r['cell']}: {r['given_contact_runs']} contact run(s) in the given condition")
        if r["contact_runs"] and not stress:
            problems.append(f"{r['cell']}: {r['contact_runs']} contact run(s) in the perceived condition")
        if r["p"] is not None and r["p"] < 0.05 and not stress:
            problems.append(f"{r['cell']}: reached {r['perceived'][0]}/{r['perceived'][1]} against "
                            f"{r['given'][0]}/{r['given'][1]} given (p = {r['p']:.4f})")
        if r["phantom_boxes"]:
            problems.append(f"{r['cell']}: {r['phantom_boxes']} phantom box(es) on known geometry or the robot")
        w = r.get("workers")
        # Task 9 (anti-goals 2, 4, 5; checkpoint 3, the user 2026-12-06): no hold by a box a worker left behind; the boxes
        # a standing worker leaves when it walks off are reported with their lifetime, not gated
        if w and w["ghost_holds"]:
            problems.append(f"{r['cell']}: {w['ghost_holds']} ghost hold(s)")
    return problems


def timing(perceived_dir):
    """The timing gate's numbers over a set's perceived runs: the worst run's p99 and the runs over the budget."""
    stats = [r["perception_stats"] for runs in summaries(perceived_dir).values() for r in runs if "perception_stats" in r]
    return {"runs": len(stats), "ms_p99_worst": max((s["ms_p99"] for s in stats), default=None),
            "over_budget_runs": sum(s["ms_p99"] > BUDGET_MS for s in stats)}


def markdown(table):
    fmt = lambda x, d=1: "-" if x is None else f"{x:.{d}f}"
    lines = ["| Cell | Given | Perceived | p | Contact runs | Not reached | Time given / perceived (s) | Min clearance (m) | "
             "Boxes | Routes blocked | Phantoms | Detection (s) | Perception p99 (ms) | Stop episodes / with an incident |",
             "|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    # Task 6b (run-evidence review M-1): a side without the substep count cannot show a contact between the samples
    contacts = lambda r: "n/a" if any(r["no_substep_count"]) else str(r["contact_runs"])
    stop = lambda r: "-" if r.get("stop") is None else f"{r['stop']['episodes']} / {r['stop']['incident_episodes']}"
    for r in table:
        reasons = ", ".join(f"{k} {v}" for k, v in sorted(r["not_reached"].items()))
        count = lambda x: "-" if x is None else str(x)
        lines.append(f"| {r['cell']} | {r['given'][0]}/{r['given'][1]} | {r['perceived'][0]}/{r['perceived'][1]} | "
                     f"{fmt(r['p'], 3)} | {contacts(r)} | {reasons} | {fmt(r['time_given'])} / {fmt(r['time_perceived'])} | "
                     f"{fmt(r['min_clearance'], 3)} | {count(r['boxes_max'])} | {count(r['routes_invalidated'])} | "
                     f"{count(r['phantom_boxes'])} | {fmt(r['detection_delay_s'], 2)} | {fmt(r['ms_p99'], 2)} | "
                     f"{stop(r)} |")
    g = (sum(r["given"][0] for r in table), sum(r["given"][1] for r in table))
    p = (sum(r["perceived"][0] for r in table), sum(r["perceived"][1] for r in table))
    stops = [r["stop"] for r in table if r.get("stop") is not None]
    stop_all = f"{sum(x['episodes'] for x in stops)} / {sum(x['incident_episodes'] for x in stops)}" if stops else ""
    contacts_all = "n/a" if any(any(r["no_substep_count"]) for r in table) else sum(r["contact_runs"] for r in table)
    lines.append(f"| **all** | {g[0]}/{g[1]} | {p[0]}/{p[1]} | | {contacts_all} | | | | | | | | | {stop_all} |")
    worker_rows = [r for r in table if r.get("workers")]
    if worker_rows:  # Task 9: the workers through the lidar
        lines += ["", "| Cell | Track error mean / p95 (m) | Velocity error p95 (m/s) | Detection (s) | Seen, never tracked | "
                  "Ghost tracks | Ghost boxes, longest (s) | Ghost holds | Untracked near the robot, most in a run (s) |",
                  "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
        for r in worker_rows:
            w = r["workers"]
            lines.append(f"| {r['cell']} | {fmt(w['pos_err_mean'], 3)} / {fmt(w['pos_err_p95'], 3)} | {fmt(w['vel_err_p95'], 2)} | "
                         f"{fmt(w['delay_median'], 2)} | {w['undetected']} | {w['ghost_tracks']} | {w['ghost_boxes']}, {fmt(w['ghost_box_longest_s'], 2)} | "
                         f"{w['ghost_holds']} | {fmt(w['untracked_near_s'], 2)} |")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="step", required=True)
    t = sub.add_parser("table")
    t.add_argument("--given", required=True)
    t.add_argument("--perceived", required=True)
    t.add_argument("--gate", action="store_true")
    t.add_argument("--stress", action="store_true",
                   help="the stress set: the perceived condition's contacts and losses are reported, not gated")
    args = ap.parse_args(argv)
    table = rows(ROOT / args.given, ROOT / args.perceived)
    print(markdown(table))
    print(f"\ntiming: {timing(ROOT / args.perceived)} (budget {BUDGET_MS} ms a scan)")
    if args.gate:
        problems = gate(table, stress=args.stress)
        if args.stress:
            for r in table:
                if r["contact_runs"]:
                    print(f"REPORTED (stress): {r['cell']}: {r['contact_runs']} contact run(s) in the perceived condition")
        for problem in problems:
            print("GATE:", problem)
        return 1 if problems else 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
