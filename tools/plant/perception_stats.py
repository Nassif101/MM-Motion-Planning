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
between them (plant_substep_contacts, Task 6b); a run that did not record the substep count fails the gate. --stress
(the stress set): the perceived condition's contacts and losses are reported, not gated.

Task 10:
  python3 tools/plant/perception_stats.py maperror --condition LABEL=DIR ... [--zero LABEL=DIR ...]
  python3 tools/plant/perception_stats.py occlusion --set LABEL=DIR ...
  python3 tools/plant/perception_stats.py timing --set LABEL=DIR ...

maperror: the map-error curve per offset (the maperror cells' _me<cm> suffix) and condition; --zero gives a
condition's runs at 0 cm (the gap set). occlusion: per set, the object-scans with any corner and with every corner and
the centre in the panel's shadow (the audit's occlusion counts) and the objects hidden whole. timing: per set, the
worst and median run p99 and the slowest single scan, against the budget.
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


RUN_CELL = re.compile(r"^(?P<cell>.+?)-(?P<kind>f2|b5)-(?:ideal|realistic)(?P<lattice>-lattice)?(?:-|$)")
# What the runs of one cell in one directory must share (the campaign revision's whole-branch reviews): the statistics
# are by cell. A summary without a configuration's hash ran the installed file; one without `routes`, recorded routes.
CONDITIONS = (("kind", "kind", None), ("routes", "routes", "recorded"), ("perception", "perception", None),
              ("medium configuration", "medium_config_sha256", "the installed file"),
              ("B5 configuration", "b5_config_sha256", "the installed file"))


def summaries(directory):
    """{cell: [summary, ...]} of the runs under a set's directory. A run directory without a readable summary (the run
    died) is a None entry under the cell its name gives (Task 4-5 review I3: it counts, as a run not reached).
    A directory with runs of one cell under two conditions (CONDITIONS: F2's and B5 alone's, the six- and the
    four-joint mask's, recorded and generated routes) is refused: the final run holds them all, and the statistics
    here are by cell."""
    cells = {}
    found = {}
    root = Path(directory)
    if not root.is_dir():
        return cells
    for run_dir in sorted(p for p in root.iterdir() if p.is_dir()):
        m = RUN_CELL.match(run_dir.name)
        try:
            summary = json.loads((run_dir / "summary.json").read_text())
        except (OSError, ValueError):
            cell = m.group("cell") if m else re.sub(r"-s\d+(-n)?$", "", run_dir.name)
            cells.setdefault(cell, []).append(None)
            if m:  # a dead run: its name gives the kind and the routes
                found.setdefault(cell, {}).setdefault("kind", set()).add(m.group("kind"))
                found[cell].setdefault("routes", set()).add("lattice" if m.group("lattice") else "recorded")
            continue
        named = {"kind": m.group("kind")} if m else {}
        for label, key, default in CONDITIONS:
            value = summary.get(key) or named.get(key) or (default if "kind" in summary else None)
            if value is not None:
                found.setdefault(summary.get("cell", run_dir.name), {}).setdefault(label, set()).add(value)
        check = summary.get("stop_check")
        if check is not None and "incident_episodes" not in check:  # a run from before the split (Task 7)
            check["incident_cycles"] = check.pop("incidents", 0)
            try:
                check["incident_episodes"] = incident_episodes(run_dir / "run.mmlog") if check.get("episodes") else 0
            except (OSError, ValueError):  # the whole-branch review's I8: its log gone, the count unknown (not fatal)
                check["incident_episodes"] = 0
                check["incident_episodes_unknown"] = True
        cells.setdefault(summary.get("cell", run_dir.name), []).append(summary)
    mixed = [f"{cell}: {label} {' and '.join(sorted(values))}" for cell, labels in sorted(found.items())
             for label, values in labels.items() if len(values) > 1]
    if mixed:
        raise ValueError(f"{root}: runs under more than one condition in one cell (" + "; ".join(mixed)
                         + "): the statistics are by cell, give each condition its own directory")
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
    """The timing gate's numbers over a set's perceived runs: the worst run's p99, the runs over the budget, the median
    of the runs' p99, and (Task 10 review M7) the slowest single scan and the runs with any scan over the budget."""
    stats = [r["perception_stats"] for runs in summaries(perceived_dir).values() for r in runs if r and "perception_stats" in r]
    return {"runs": len(stats), "ms_p99_worst": max((s["ms_p99"] for s in stats), default=None),
            "over_budget_runs": sum(s["ms_p99"] > BUDGET_MS for s in stats),
            "ms_p99_median": statistics.median(s["ms_p99"] for s in stats) if stats else None,
            "ms_max_worst": max((s.get("ms_max", 0.0) for s in stats), default=None),
            "slow_scan_runs": sum(s.get("ms_max", 0.0) > BUDGET_MS for s in stats)}


MAP_ERROR_CELL = re.compile(r"_me(?P<cm>\d+)$")


def map_error_rows(conditions, zero=None):
    """Perception plan Task 10, the map-error curve. `conditions`: {label: a maperror set's directory}, whose cells end in
    _me<cm> (the known box moved that many centimetres); `zero`: {label: directory} at 0 cm (the gap set). Per offset and
    condition, in the labels' order: runs, reached, contact runs (and those in straight cells), the smallest plant
    clearance and its median, the stop episodes, and the runs in which the moved box got a perceived box (None: no audit,
    the given condition). A run without a summary counts, not reached."""
    order = list(conditions) + [label for label in (zero or {}) if label not in conditions]
    groups = {}
    for label, directory in (zero or {}).items():
        groups[(0, label)] = [r for runs in summaries(directory).values() for r in runs]
    for label, directory in conditions.items():
        for cell, runs in summaries(directory).items():
            m = MAP_ERROR_CELL.search(cell)
            if m:
                groups.setdefault((int(m.group("cm")), label), []).extend(runs)
    out = []
    for (cm, label) in sorted(groups, key=lambda k: (k[0], order.index(k[1]))):
        runs = groups[(cm, label)]
        done = [r for r in runs if r]
        touched = [r for r in done if contact(r)]
        clear = [r["plant_min_clearance_m"] for r in done if r.get("plant_min_clearance_m") is not None]
        audits = [r["perception_audit"] for r in done if "perception_audit" in r]
        boxed = None
        if audits:
            boxed = sum(1 for a in audits if any(v is not None for v in (a.get("first_box_s") or {}).values()))
        out.append({"cm": cm, "condition": label, "runs": len(runs), "reached": sum(1 for r in done if ok(r)),
                    "contact_runs": len(touched), "contact_straight": sum(1 for r in touched if "straight" in r["cell"]),
                    "clearance_min": min(clear, default=None),
                    "clearance_median": statistics.median(clear) if clear else None,
                    "stop_episodes": sum((r.get("stop_check") or {}).get("episodes", 0) for r in done), "boxed": boxed})
    return out


def map_error_markdown(rows):
    fmt = lambda x: "-" if x is None else f"{x:.3f}"
    lines = ["| Offset (cm) | Condition | Reached | Contact runs (straight cells) | Smallest clearance, median (m) | "
             "Stop episodes | Moved box perceived (runs) |", "|---:|---|---:|---:|---:|---:|---:|"]
    for r in rows:
        lines.append(f"| {r['cm']} | {r['condition']} | {r['reached']}/{r['runs']} | {r['contact_runs']} "
                     f"({r['contact_straight']}) | {fmt(r['clearance_min'])}, {fmt(r['clearance_median'])} | "
                     f"{r['stop_episodes']} | {'-' if r['boxed'] is None else r['boxed']} |")
    return "\n".join(lines)


def occlusion_rows(sets):
    """Perception plan Task 10, the panel's shadow per set ({label: directory}): runs, objects counted, object-scans in
    range, those with any corner and with every corner and the centre in the shadow (summed over the runs' audits), and
    the objects hidden whole: [(cell, object, runs, object-scans)]."""
    out = []
    for label, directory in sets.items():
        runs = [r for rs in summaries(directory).values() for r in rs if r and "perception_audit" in r]
        row = {"set": label, "runs": len(runs), "objects": 0, "scans": 0, "any": 0, "all": 0, "whole": {}}
        for r in runs:
            for name, o in r["perception_audit"].get("occlusion", {}).items():
                row["objects"] += 1
                row["scans"] += o["scans"]
                row["any"] += o["any_corner"]
                row["all"] += o["all_corners"]
                if o["all_corners"]:
                    runs_scans = row["whole"].setdefault((r["cell"], name), [0, 0])
                    runs_scans[0] += 1
                    runs_scans[1] += o["all_corners"]
        row["whole"] = [(cell, name, n, k) for (cell, name), (n, k) in sorted(row["whole"].items())]
        out.append(row)
    return out


def occlusion_markdown(rows):
    share = lambda k, n: f"{k} ({100.0 * k / n:.1f}%)" if n else str(k)
    lines = ["| Set | Runs | Objects counted | Object-scans in range | Any corner in the shadow | Every corner and the centre |",
             "|---|---:|---:|---:|---:|---:|"]
    for r in rows:
        lines.append(f"| {r['set']} | {r['runs']} | {r['objects']} | {r['scans']} | {share(r['any'], r['scans'])} | {r['all']} |")
    for r in rows:
        for cell, name, n, k in r["whole"]:
            lines.append(f"hidden whole ({r['set']}): {cell} {name}: {n} run(s), {k} object-scans")
    return "\n".join(lines)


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
    pair = lambda text: tuple(text.split("=", 1)) if "=" in text else (text, text)
    m = sub.add_parser("maperror", help="the map-error curve (plan Task 10)")
    m.add_argument("--condition", action="append", type=pair, required=True, metavar="LABEL=DIR")
    m.add_argument("--zero", action="append", type=pair, default=[], metavar="LABEL=DIR",
                   help="a condition's runs at 0 cm (the gap set)")
    o = sub.add_parser("occlusion", help="the panel's shadow per set (plan Task 10)")
    o.add_argument("--set", action="append", type=pair, required=True, metavar="LABEL=DIR")
    tm = sub.add_parser("timing", help="perception time per set (plan Task 10)")
    tm.add_argument("--set", action="append", type=pair, required=True, metavar="LABEL=DIR")
    args = ap.parse_args(argv)
    if args.step == "maperror":
        print(map_error_markdown(map_error_rows({k: ROOT / v for k, v in args.condition},
                                                {k: ROOT / v for k, v in args.zero})))
        return 0
    if args.step == "occlusion":
        print(occlusion_markdown(occlusion_rows({k: ROOT / v for k, v in args.set})))
        return 0
    if args.step == "timing":
        for label, directory in args.set:
            print(f"{label}: {timing(ROOT / directory)}")
        return 0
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
