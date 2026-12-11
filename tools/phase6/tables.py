#!/usr/bin/env python3
"""Phase 6: the tables of the final run, the ablations and Stage 1 (design 5.3, 5.5, 5.8), from run-set directories
(tools/phase6/run_sets.py, baseline_runner.py: one condition each, with its manifest).

    tables.py main --matrix FILE --profile NAME --out DIR [--root DIR]
    tables.py pair --base DIR... --variant DIR... --out FILE.md
    tables.py unpaired --a DIR --b DIR [--out FILE.md]
    tables.py candidates --timing DIR... --out FILE.md [--root DIR]
    tables.py transfer --mac DIR --pc DIR --out FILE.md
    tables.py tilt DIR... --out FILE.md

main: one Markdown and one CSV per set of the corpus, the missions' table and a summary. Per cell and pooled, per
method: the goals reached with the Wilson 95 % interval, the runs that met the cell's expected outcome for the method,
the runs with a contact, the smallest true clearance, the median time of the runs that reached, and how the others
ended. pair: in-process run sets paired by cell and seed (the exact McNemar test per set, Holm-corrected over the
table; medians of time and clearance over the pairs both reached). unpaired: Fisher's exact test per set (B1 to B4
against the others). candidates: Stage 1's timing limits, outcomes and the rule's result. transfer: the probe set on
two hosts, per cell group; exit 1 when a group differs. tilt: per F2 run set and cell, the runs and cycles in which a
tilt seed was solved (the Plans frames' seed rows; the log does not hold the seeds admitted and not solved).

A run directory without a summary whose exit code is on record and is no interrupt is a run that died: not reached,
and it meets no expectation. A directory without a summary and without such a record (running, interrupted) is no
run. A baseline run is its last attempt; one still invalid after its reruns is not reached and meets no expectation;
one with reruns left is no run yet. A table of record needs the matrix's run set (its cells, its seeds), every run of
it, and one host: --allow-incomplete renders what is there and names what is short in the caption. Effects and their
intervals stand before the p-values (design 5.8)."""
import argparse
import collections
import functools
import json
import re
import statistics
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(ROOT / "tools/plant"))
sys.path.insert(0, str(ROOT / "tools"))
import baseline_runner  # noqa: E402
import manifest  # noqa: E402
import medium_diag  # noqa: E402
import perception_stats  # noqa: E402
import plant_campaign  # noqa: E402
import run_matrix  # noqa: E402
import run_sets  # noqa: E402
import stats  # noqa: E402
import summarize_nav_runs  # noqa: E402
import timing  # noqa: E402

IN_PROCESS = ("f2", "b5", "f2_4joint")
RECORD_SEEDS = 20           # a table of record: this many run directories in every cell
P_FLAG = 0.05               # design 5.3: "worse" and "better"; the transfer check's difference
# nav2_msgs ComputePathToPose's error codes that say "no route for this footprint": GOAL_OCCUPIED, TIMEOUT (the lattice
# search ran out: the door runs of spec 3), NO_VALID_PATH. The others (unknown, no such planner, TF, off the map, the
# start occupied) are faults of the stack, not refusals of the scenario's plan.
PLANNER_ERRORS = (206, 207, 208)
NO_PLAN_PATH_M = 0.1        # a refused plan: the planner's error before the robot drove this far
SETS = ("core", "low_passes", "tightness", "workers", "unknown", "tilted")
TITLES = {"core": "Core (the navigate cells)", "low_passes": "Low passes", "tightness": "Tightness",
          "workers": "Workers", "unknown": "Unknown obstacle", "tilted": "Tilted passages", "missions": "Missions"}
METHODS = {"f2": "F2", "b5": "B5 alone", "f2_4joint": "F2 with four joints", "b1": "B1", "b2": "B2", "b3": "B3",
           "b4": "B4"}
TWINS = {"v2_door_105_mission": "v2_door_105_nav", "v2_scaffold_tunnel_mission": "v2_scaffold_tunnel_nav"}
NOTES = {
    "workers": " B5 alone has no worker policy (the policy needs the medium layer): on this set the difference between "
               "F2 and B5 alone holds the medium layer and the policy together; ablation A12 separates the policy.",
    "tilted": " The four-joint profile also has 8 segments and no tilt seeds; it is expected not to pass.",
    "missions": " B3 and B4 run the missions. F2's and B5 alone's rows are their runs of the navigate cell with the same "
                "start and goal (" + ", ".join(TWINS.values()) + "): the in-process runs do not read a mission's steps. "
                "v2_through_building_mission is B3's and B4's alone.",
}
CSV_HEADER = ("set,cell,method,condition,rows_of,n,reached,wilson_low,wilson_high,expected,met,contact_runs,"
              "contact_wilson_low,contact_wilson_high,min_clearance_m,median_time_s,median_time_low_s,"
              "median_time_high_s,end_states")

Run = collections.namedtuple("Run", "cell seed outcome reached contact clearance_m time_s end_state tilt_seed_cycles "
                                    "valid clearance_late", defaults=(False,))


# ---- the corpus

@functools.lru_cache(maxsize=None)
def _cells():
    return {entry["cell"]: entry for entry in run_sets.corpus()["cells"]}


def expected(cell, method):
    """The cell's expected outcome for the method (the corpus: the scenario's property)."""
    return _cells()[cell]["expected"][method]


def set_of(cell):
    return "missions" if cell.endswith("_mission") else _cells()[cell]["set"]


def group_of(cell):
    """The transfer check's cell groups (design 5.2; run_matrix.PROBE_GROUPS); another cell: its set."""
    for group, cells in run_matrix.PROBE_GROUPS.items():
        if cell in cells:
            return group
    return set_of(cell)


def matrix_run_set(name):
    """The committed matrix's run set of that name (KeyError otherwise): what a table of record must hold."""
    return run_sets.run_set_of(name)


# ---- one run

def outcome(summary, method):
    """reached | no_plan | blocked | not_reached. In process: the goal (a scripted run: its script), else the worker
    policy's "blocked" report, else not reached. A baseline: the task succeeded; a refused plan (the planner's error
    before the robot drove) is no_plan; anything else is not reached. No summary: not reached."""
    if summary is None:
        return "not_reached"
    if method in IN_PROCESS:
        if "reached" in summary and plant_campaign.succeeded(summary):
            return "reached"
        return "blocked" if ((summary.get("worker_policy") or {}).get("blocked_events") or 0) > 0 else "not_reached"
    task = summary.get("task") or {}
    if task.get("status") == "succeeded":
        return "reached"
    drives = [s for s in task["steps"] if s.get("type") == "navigate"] if "steps" in task else [task]
    refused = any(d.get("status") == "aborted" and (d.get("error_code") or 0) in PLANNER_ERRORS for d in drives)
    driven = sum(d.get("path_length_m") or 0.0 for d in drives)
    return "no_plan" if refused and driven < NO_PLAN_PATH_M else "not_reached"


def end_state(summary, method):
    """How a run that did not reach its goal ended."""
    if summary is None:
        return "died"
    result = outcome(summary, method)
    if result in ("blocked", "no_plan"):
        return result.replace("_", " ")
    if method in IN_PROCESS:
        return perception_stats.why(summary)
    task = summary.get("task") or {}
    if "steps" in task and task.get("failed_step"):
        steps = task["steps"]
        step = steps[task["failed_step"] - 1] if 0 < task["failed_step"] <= len(steps) else {}
        return f"failed at step {task['failed_step']} ({step.get('type', '?')})"
    return "timeout" if task.get("timed_out") else str(task.get("status", "?")).replace("_", " ")


def task_end(summary):
    """The sim time at which a baseline's task ended (a mission: its last step's end); None when it is not on record
    (a mission that ended in a reconfiguration: only a drive's times are kept)."""
    task = summary.get("task") or {}
    if "steps" not in task:
        return task.get("finished_s")
    steps, failed = task["steps"], task.get("failed_step")
    if failed:
        last = steps[failed - 1] if 0 < failed <= len(steps) else {}
    else:
        last = steps[-1] if steps else {}
    return last.get("finished_s")


def baseline_contact(summary):
    """A baseline run's contact, up to its task's end as an in-process run's is up to its goal: the stack runs on
    (some 20 s) until the runner has stopped it, and a contact that began then (a worker walking into the parked
    robot) is not the run's. The plant's record gives the first contact's time at a 50 Hz sample; the contacts
    between the samples have no time and are taken with it. Without a finished ground truth, the task's end or the
    contact's time the run keeps its contact."""
    contact = summarize_nav_runs.contact(summary)
    finished = (summary.get("contacts") or {}).get("plant_truth_finished") is True
    end, first = task_end(summary), summary.get("first_contact_t")
    return contact and not (finished and end is not None and first is not None and first > end)


def clearance_late(summary):
    """Whether a baseline run's smallest clearance fell after its task's end: the number is then a lower bound of the
    run's own (the plant's record holds the smallest value over the stack's whole life, and its time)."""
    end, t = task_end(summary), summary.get("plant_min_clearance_t")
    return end is not None and t is not None and t > end


def _run(cell, seed, summary, method, invalid=None, tilt=None):
    if invalid is not None:  # the stack spoiled every attempt: not reached, and nothing about the scenario
        return Run(cell, seed, "not_reached", False, False, None, None, f"invalid ({invalid})", tilt, False)
    if summary is None:  # it died: not reached, and a crash shows nothing about the scenario
        return Run(cell, seed, "not_reached", False, False, None, None, "died", tilt, False)
    result = outcome(summary, method)
    contact = plant_campaign.contact(summary) if method in IN_PROCESS else baseline_contact(summary)
    time_s = summary.get("time_s")
    if time_s is None:
        time_s = (summary.get("task") or {}).get("total_time_s")
    return Run(cell, seed, result, result == "reached", bool(contact), summary.get("plant_min_clearance_m"), time_s,
               None if result == "reached" else end_state(summary, method), tilt, True,
               method not in IN_PROCESS and clearance_late(summary))


def _summary(run_dir):
    try:
        return json.loads((run_dir / "summary.json").read_text())
    except (OSError, ValueError):
        return None


# ---- the tilt seeds

def tilt_seed_names(run_set):
    """The tilt seeds of the run set's medium configuration (`passage.tilt_seeds`; none: [])."""
    config = yaml.safe_load((ROOT / (run_set.get("medium_config") or manifest.SHIPPED["medium"])).read_text())
    return list((config.get("passage") or {}).get("tilt_seeds") or [])


def tilt_cycles(run_dir, names):
    """The planning cycles of a run in which a tilt seed was offered (a seed row of the Plans frame; the F2 run sets
    record --seed-detail): the cycles in which one was solved. With `seeds_per_cycle: 1` the admitted pose seeds are
    solved in turn, one a cycle, so a seed is admitted in more cycles than it has rows; the log does not hold the
    admissions. 0 for a configuration without tilt seeds; None without a readable log."""
    if not names:
        return 0
    try:
        cycles = medium_diag.cycles(medium_diag.frames_of(Path(run_dir) / "run.mmlog"))
    except (OSError, ValueError, StopIteration):  # no log, a cut one, one of the magic bytes alone
        return None
    return sum(any(row.get("name") in names for row in cycle["seeds"]) for cycle in cycles)


# ---- a run set

def load(run_set_dir, tilt=False):
    """{cell: [Run]} of a run set's directory, in the order of its manifest's cells and by seed. The runs are the run
    set's own (the names its manifest gives). In process: a run without a directory is missing; one without a summary
    is a run that died if its exit code is on record and is no interrupt (plant_campaign.dead), else no run (it runs,
    or it was interrupted and will be run again). A baseline: the last attempt; a run whose last attempt is invalid
    with reruns left is no run yet. `tilt`: the F2 runs' logs are read for the tilt seeds."""
    run_set_dir = Path(run_set_dir)
    run_set = manifest.read(run_set_dir)["run_set"]
    method = run_set["method"]
    by_cell = {cell: [] for cell in run_set["cells"]}
    if method in IN_PROCESS:
        perception_stats.summaries(run_set_dir)  # refuses a cell with runs under two conditions
        names = tilt_seed_names(run_set) if tilt and method != "b5" else None
        for name, run in run_sets.expected_runs(run_set, run_sets.corpus()).items():
            run_dir = run_set_dir / name
            summary = _summary(run_dir)
            if summary is not None or plant_campaign.dead(run_dir):
                cycles = tilt_cycles(run_dir, names) if names is not None else None
                by_cell[run["cell"]].append(_run(run["cell"], run["seed"], summary, method, tilt=cycles))
    else:
        attempts = baseline_runner.attempts(run_set_dir)
        for run in run_matrix.baseline_runs(run_set):
            summaries = attempts.get(baseline_runner.run_name(run))
            if summaries and baseline_runner.stands(summaries):  # else a rerun is still owed: no run yet
                by_cell[run["cell"]].append(_run(run["cell"], run["seed"], summaries[-1], method,
                                                 invalid=baseline_runner.validity(summaries[-1])))
    return {cell: sorted(runs, key=lambda r: r.seed) for cell, runs in by_cell.items()}


def read_set(run_set_dir, tilt=False):
    record = manifest.read(run_set_dir)
    run_set = record["run_set"]
    label = METHODS[run_set["method"]] + ("" if run_set["condition"] == "ros" else f", {run_set['condition']}")
    return {"dir": Path(run_set_dir), "record": record, "run_set": run_set, "name": run_set["name"], "label": label,
            "method": run_set["method"], "condition": run_set["condition"], "runs": load(run_set_dir, tilt)}


def shortfalls(s):
    """What keeps a run set from a table of record: it is not the matrix's run set (other cells, other seeds, any other
    field), its corpus or configurations are not the files' of now, it was made with uncommitted changes in the
    sources, or a cell holds fewer runs than its seeds (a run missing, running, interrupted or with a rerun owed)."""
    out, run_set = [], s["run_set"]
    try:
        reference = matrix_run_set(s["name"])
    except KeyError:
        return [f"{s['name']}: no run set of the matrix"]
    if run_set["seeds"] != reference["seeds"]:
        out.append(f"{s['name']}: seeds 1-{run_set['seeds']}, the matrix has 1-{reference['seeds']}")
    if list(run_set["cells"]) != list(reference["cells"]):
        out.append(f"{s['name']}: {len(run_set['cells'])} of the matrix's {len(reference['cells'])} cells")
    own = ("seeds", "cells") + (() if run_set["method"] in IN_PROCESS else ("options",))  # a baseline's options are
    # the runner's (its real-time factor: baseline_runner.py), not the matrix's; the caption names the factor
    other = sorted(key for key in set(run_set) | set(reference) if key not in own and run_set.get(key) != reference.get(key))
    if other:
        out.append(f"{s['name']}: {', '.join(other)} not the matrix's")
    kept, now = s["record"].get("sha256") or {}, manifest.checksums(reference)
    stale = sorted(key for key in set(kept) | set(now) if kept.get(key) != now.get(key))
    if stale:
        out.append(f"{s['name']}: another {', '.join(stale)} than the files of now")
    if s["record"]["build"].get("source_dirty"):
        out.append(f"{s['name']}: made with uncommitted changes under {manifest.SOURCES}")
    for cell, runs in s["runs"].items():
        if len(runs) < run_set["seeds"]:
            out.append(f"{s['name']}: {cell} ({len(runs)} of {run_set['seeds']} runs)")
    if "timing_runs" in s and s["timing_runs"] < len(run_set["cells"]) * run_set["seeds"]:
        out.append(f"{s['name']}: {s['timing_runs']} of {len(run_set['cells']) * run_set['seeds']} timing runs")
    return out


def caption(sets, allow_incomplete, one_host=True):
    """The caption every table carries: the host, the tag, the build, the seeds, the run sets. ValueError for two
    hosts, tags or builds in one table (the campaign binary and the tree of the sources; a table over two hosts: the
    tree alone), and for a run set that is short of the matrix's (shortfalls) unless `allow_incomplete`; then the
    caption names what is short."""
    hosts = {tuple(s["record"]["host"].get(key) for key in manifest.COMPARED_HOST):
             f"{s['record']['host'].get('cpu')} ({s['record']['host'].get('os')})" for s in sets}
    tags = sorted({s["record"]["tag"] for s in sets})
    if one_host and len(hosts) > 1:
        raise ValueError(f"two hosts in one table ({'; '.join(sorted(hosts.values()))}): a table is one host's")
    if len(tags) > 1:
        raise ValueError(f"two tags in one table ({', '.join(tags)})")
    compared = ("binary_sha256", "source_tree") if one_host else ("source_tree",)
    builds = {}
    for s in sets:
        builds.setdefault(tuple(s["record"]["build"].get(key) for key in compared), []).append(s["name"])
    if len(builds) > 1:
        raise ValueError("two builds in one table (" + "; ".join(
            f"{', '.join(names)}: {' / '.join(str(v)[:12] for v in build)}" for build, names in builds.items())
            + f"; {' / '.join(compared)}): a table is one build's")
    commits = sorted({str(s["record"]["build"].get("commit"))[:8] for s in sets})
    short = [line for s in sets for line in shortfalls(s)]
    if short and not allow_incomplete:
        raise ValueError(f"no table of record: {'; '.join(short[:8])}{'; ...' if len(short) > 8 else ''} "
                         f"({len(short)} in all; --allow-incomplete shows the table)")
    seeds = sorted({s["run_set"]["seeds"] for s in sets})
    text = (f"Host: {' and '.join(sorted(set(hosts.values())))}; tag {tags[0]}; commit {', '.join(commits)}; "
            f"seeds 1-{seeds[0]}"
            + (f" to 1-{seeds[-1]}" if len(seeds) > 1 else "") + f"; run sets: {', '.join(s['name'] for s in sets)}.")
    if short:
        text += (f" **Incomplete, not a table of record:** {'; '.join(short[:8])}"
                 + (f"; and {len(short) - 8} more" if len(short) > 8 else "") + ".")
    for s in sets:
        if s["method"] not in IN_PROCESS:
            note = baseline_runner.record(s["dir"])
            if note["invalid"]:
                reasons = ", ".join(f"{reason} {count}" for reason, count in sorted(note["invalid"].items()))
                text += (f" {s['label']}: {sum(note['invalid'].values())} invalid attempts ({reasons}), "
                         f"{note['reruns']} reruns, {note['unresolved']} runs still invalid (not reached).")
            options = s["run_set"].get("options") or []
            factor = options[options.index("--real-time-factor") + 1] if "--real-time-factor" in options else "1.0"
            text += (f" {s['label']}: real-time factor {factor}; controller loop-rate misses in "
                     f"{note['runs_with_loop_rate_misses']} of {note['valid']} valid runs ({note['loop_rate_misses']} in all)")
            late = sum(r.clearance_late for runs in s["runs"].values() for r in runs)
            if late:
                text += (f"; in {late} run{'' if late == 1 else 's'} the smallest clearance fell after the task's end "
                         "(the robot stands at its goal until the stack is stopped): a lower bound of the run's own")
            text += "."
    return text


# ---- rows

def met(run, expected_outcome):
    """Whether a run did what the scenario allows the method: its outcome is the expected one; any end short of the
    goal meets "not_reached"; a run the stack spoiled meets nothing."""
    if not run.valid:
        return False
    return not run.reached if expected_outcome == "not_reached" else run.outcome == expected_outcome


def pooled_row(groups):
    """The numbers of a table row over (runs, expected outcome) groups (one cell, or a method's cells pooled)."""
    runs = [r for group, _ in groups for r in group]
    reached = [r for r in runs if r.reached]
    clearances = [r.clearance_m for r in runs if r.clearance_m is not None]
    times = [r.time_s for r in reached if r.time_s is not None]
    expectations = sorted({e for _, e in groups})
    contact = sum(r.contact for r in runs)
    time = stats.median_ci(times) if times else None
    return {"n": len(runs), "cells": len(groups), "reached": len(reached),
            "wilson": stats.wilson(len(reached), len(runs)) if runs else None,
            "contact_wilson": stats.wilson(contact, len(runs)) if runs else None,
            "expected": expectations[0] if len(expectations) == 1 else "per cell",
            "met": sum(met(r, e) for group, e in groups for r in group), "contact": contact,
            "clearance_m": min(clearances) if clearances else None,
            "time_s": time[0] if time else None, "time_ci": time[1:] if time else None,
            "ends": dict(collections.Counter(r.end_state for r in runs if not r.reached))}


def cell_row(runs, expected_outcome):
    return pooled_row([(runs, expected_outcome)])


def _f(value, digits):
    return "-" if value is None else f"{value:.{digits}f}"


def _p(p):
    return f"{p:.4f}" if p < 0.1 else f"{p:.3f}"


def _ends(ends):
    return ", ".join(f"{state} {count}" for state, count in sorted(ends.items())) or "-"


def _time(row):
    if row["time_s"] is None:
        return "-"
    return f"{row['time_s']:.1f} ({row['time_ci'][0]:.1f}-{row['time_ci'][1]:.1f})"


def _markdown(first, label, row):
    low, high = row["wilson"]
    contact_low, contact_high = row["contact_wilson"]
    return (f"| {first} | {label} | {row['reached']}/{row['n']} | {low:.2f}-{high:.2f} | {row['expected']} | {row['met']} | "
            f"{row['contact']} ({contact_low:.2f}-{contact_high:.2f}) | {_f(row['clearance_m'], 3)} | {_time(row)} | "
            f"{_ends(row['ends'])} |")


def _csv(set_name, cell, source, rows_of, row):
    (low, high), (contact_low, contact_high) = row["wilson"], row["contact_wilson"]
    ends = "; ".join(f"{state} {count}" for state, count in sorted(row["ends"].items()))

    def number(value, digits):  # empty for none; a clearance keeps its sign (a contact run's is negative)
        return "" if value is None else f"{value:.{digits}f}"

    return ",".join([set_name, cell, METHODS[source["method"]], source["condition"], rows_of, str(row["n"]),
                     str(row["reached"]), f"{low:.4f}", f"{high:.4f}", row["expected"], str(row["met"]),
                     str(row["contact"]), f"{contact_low:.4f}", f"{contact_high:.4f}", number(row["clearance_m"], 4),
                     number(row["time_s"], 2), number((row["time_ci"] or (None, None))[0], 2),
                     number((row["time_ci"] or (None, None))[1], 2), ends])


HEAD = ["| Cell | Method | Reached | 95 % | Expected | Met | Contact runs (95 %) | Min clearance (m) | Median time (s) (95 %) | "
        "Others ended |", "|---|---|---|---|---|---|---|---|---|---|"]
LEGEND = (" Reached: goals reached of the runs, with the Wilson 95 % interval. Met: the runs with the cell's expected "
          "outcome for the method. Contact runs: the runs with a contact, with the Wilson 95 % interval of their share. "
          "Min clearance: the smallest true clearance over the runs (negative: a contact). Median time: of the runs "
          "that reached, with its bootstrap 95 % interval. A baseline's contact is one up to its task's end (its "
          "stack runs on until it is stopped; an in-process run ends at its goal). A pooled row is over the cells the method runs in the set (their number is given: the "
          "methods do not all run the same cells).")


# ---- the main tables

def main_tables(args):
    matrix = {r["name"]: r for r in json.loads(Path(args.matrix).read_text())["run_sets"]}
    names = [f"f2_{args.profile}_given", f"f2_{args.profile}_perc", "b5_given", "b5_perc", "f2_4joint_given",
             "f2_4joint_perc", "b1", "b2", "b3", "b4"]
    if names[0] not in matrix:
        raise ValueError(f"no candidate {args.profile} in {args.matrix}")
    profile = json.loads(Path(args.matrix).read_text()).get("profile")
    if profile != args.profile and not args.allow_incomplete:
        raise ValueError(f"--profile {args.profile}: the matrix's profile is {profile} (its ablation variants are derived "
                         "from it): write the matrix for the main table's profile first")
    root = Path(args.root)
    sets, missing = [], []
    for name in names:
        run_dir = root / matrix[name]["stage"] / name
        if (run_dir / manifest.NAME).is_file():
            sets.append(read_set(run_dir))
        else:
            missing.append(name)
    if missing and not args.allow_incomplete:
        raise ValueError(f"no run set {', '.join(missing)} under {root}: no table of record (--allow-incomplete)")
    if not sets:
        raise ValueError(f"no run set of the main tables under {root}")
    base = caption(sets, args.allow_incomplete)
    if missing:
        base += f" Run sets not there: {', '.join(missing)}."
    if profile != args.profile:
        base += f" **The matrix's profile is {profile}, not {args.profile}.**"
    files, summary, summary_csv = {}, [], ["set,method,condition,n,reached,wilson_low,wilson_high,met,contact_runs"]
    for set_name in SETS + ("missions",):
        cells = [cell for cell in _cells() if set_of(cell) == set_name]
        lines, csv, pooled = list(HEAD), [CSV_HEADER], collections.OrderedDict()
        for cell in cells:
            sources = [(s, cell, "") for s in sets if s["runs"].get(cell)]
            if cell in TWINS:  # beside B3 and B4: the in-process runs of the navigate cell with the same start and goal
                sources += [(s, TWINS[cell], TWINS[cell]) for s in sets
                            if s["method"] in ("f2", "b5") and s["runs"].get(TWINS[cell])]
            for s, source_cell, rows_of in sources:
                row = cell_row(s["runs"][source_cell], expected(source_cell, s["method"]))
                lines.append(_markdown(cell, s["label"] + (f" ({rows_of})" if rows_of else ""), row))
                csv.append(_csv(set_name, cell, s, rows_of, row))
                if not rows_of:
                    pooled.setdefault(s["name"], (s, []))[1].append((s["runs"][source_cell], expected(source_cell, s["method"])))
        for s, groups in pooled.values():
            row = pooled_row(groups)
            lines.append(_markdown(f"pooled ({row['cells']} cell{'' if row['cells'] == 1 else 's'})", s["label"], row))
            csv.append(_csv(set_name, "pooled", s, "", row))
            low, high = row["wilson"]
            summary.append(f"| {set_name} | {s['label']} | {row['reached']}/{row['n']} | {low:.2f}-{high:.2f} | "
                           f"{row['met']} | {row['contact']} | {row['cells']} |")
            summary_csv.append(",".join([set_name, METHODS[s["method"]], s["condition"], str(row["n"]),
                                         str(row["reached"]), f"{low:.4f}", f"{high:.4f}", str(row["met"]),
                                         str(row["contact"])]))
        if len(lines) == len(HEAD):
            lines = ["No runs of this set's cells."]
        files[f"main_{set_name}"] = (f"### {TITLES[set_name]}\n\n{base}{LEGEND}{NOTES.get(set_name, '')}\n\n"
                                     + "\n".join(lines) + "\n", "\n".join(csv) + "\n")
    files["main_summary"] = (
        f"### Summary over the sets\n\n{base} Pooled over each set's cells; the missions are B3's and B4's (their set in "
        "the corpus is the core). The methods do not all run the same cells of a set (the last column).\n\n"
        "| Set | Method | Reached | 95 % | Met | Contact runs | Cells |\n|---|---|---|---|---|---|---|\n"
        + "\n".join(summary) + "\n", "\n".join(summary_csv) + "\n")
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    for name, (markdown, csv) in files.items():
        (out / f"{name}.md").write_text(markdown)
        (out / f"{name}.csv").write_text(csv)
    print(f"{len(files)} tables into {out}")
    return 0


# ---- pairs

def pairs(base, variant):
    """The pairs by cell and seed over the variant's cells: ([(cell, base run, variant run)], the pairs dropped because
    one side has no run directory)."""
    kept, dropped = [], 0
    for cell, variant_runs in variant.items():
        base_runs = {r.seed: r for r in base.get(cell, [])}
        variant_by_seed = {r.seed: r for r in variant_runs}
        for seed in sorted(set(base_runs) | set(variant_by_seed)):
            if seed in base_runs and seed in variant_by_seed:
                kept.append((cell, base_runs[seed], variant_by_seed[seed]))
            else:
                dropped += 1
    return kept, dropped


def pair_row(kept, medians=True):
    """The numbers of paired runs: reached on both sides, the discordant pairs (b: the base only, c: the variant only),
    the exact McNemar p, the contact runs, and over the pairs both reached the medians of time and clearance with
    their bootstrap 95 % intervals (median, low, high; None without such a pair)."""
    b = sum(1 for _, x, y in kept if x.reached and not y.reached)
    c = sum(1 for _, x, y in kept if y.reached and not x.reached)
    both = [(x, y) for _, x, y in kept if x.reached and y.reached]
    row = {"n": len(kept), "base_reached": sum(x.reached for _, x, _ in kept),
           "variant_reached": sum(y.reached for _, _, y in kept), "b": b, "c": c, "p": stats.mcnemar_exact(b, c),
           "base_contact": sum(x.contact for _, x, _ in kept), "variant_contact": sum(y.contact for _, _, y in kept),
           "both": len(both)}
    if medians:
        for side, index in (("base", 0), ("variant", 1)):
            for key, field in (("time_s", "time_s"), ("clearance_m", "clearance_m")):
                values = [getattr(pair[index], field) for pair in both if getattr(pair[index], field) is not None]
                row[f"{side}_{key}"] = stats.median_ci(values) if values else None
    return row


def _by_set(kept):
    by_set = collections.OrderedDict((name, []) for name in SETS + ("missions",))
    for item in kept:
        by_set[set_of(item[0])].append(item)
    return collections.OrderedDict((name, items) for name, items in by_set.items() if items)


def _difference(value, interval):
    return f"{value:+.2f} [{interval[0]:+.2f}, {interval[1]:+.2f}]"


def _paired_difference(row):
    if not row["n"]:  # no pair (the two run sets ran no cell in common)
        return "-"
    return _difference((row["c"] - row["b"]) / row["n"], stats.paired_difference_ci(row["b"], row["c"], row["n"]))


def _ci(value, digits):
    return "-" if value is None else f"{value[0]:.{digits}f} [{value[1]:.{digits}f}, {value[2]:.{digits}f}]"


def pair_table(args):
    if len(args.base) != len(args.variant):
        raise ValueError("--base and --variant: as many directories on each side (paired in the order given)")
    bases, variants = [read_set(d) for d in args.base], [read_set(d) for d in args.variant]
    ros = [s["name"] for s in bases + variants if s["method"] not in IN_PROCESS]
    if ros:
        raise ValueError(f"{', '.join(ros)}: a ROS stack's runs are not reproducible bit for bit, so they have no pairs: "
                         "tables.py unpaired")
    mixed = [f"{b['name']} ({b['condition']}) / {v['name']} ({v['condition']})" for b, v in zip(bases, variants)
             if b["condition"] != v["condition"]]
    if mixed and not args.across_conditions:
        raise ValueError(f"two conditions in a pair ({'; '.join(mixed)}): a pair changes one thing; --across-conditions "
                         "for the comparison of the conditions themselves (RQ3)")
    text = caption(bases + variants, args.allow_incomplete)
    rows, family = [], []
    for base, variant in zip(bases, variants):
        kept, dropped = pairs(base["runs"], variant["runs"])
        label = f"{base['name']} / {variant['name']}"
        for set_name, items in _by_set(kept).items():
            rows.append((set_name, label, pair_row(items), None))
            family.append(len(rows) - 1)
        rows.append(("all sets", label, pair_row(kept), dropped))
    adjusted = dict(zip(family, stats.holm([rows[i][2]["p"] for i in family])))
    lines = ["| Set | Base / variant | Pairs | Reached, base | Reached, variant | Difference (95 %) | Base only | "
             "Variant only | McNemar p | Holm p | Contact runs | Median time (s), both reached | "
             "Median clearance (m), both reached | Dropped |", "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for index, (set_name, label, row, dropped) in enumerate(rows):
        lines.append(
            f"| {set_name} | {label} | {row['n']} | {row['base_reached']}/{row['n']} | {row['variant_reached']}/{row['n']} | "
            f"{_paired_difference(row)} | "
            f"{row['b']} | {row['c']} | {_p(row['p'])} | {_p(adjusted[index]) if index in adjusted else '-'} | "
            f"{row['base_contact']} / {row['variant_contact']} | {_ci(row['base_time_s'], 1)} / {_ci(row['variant_time_s'], 1)} | "
            f"{_ci(row['base_clearance_m'], 3)} / {_ci(row['variant_clearance_m'], 3)} | {'' if dropped is None else dropped} |")
    text = ("### " + ", ".join(b["name"] for b in bases) + " against " + ", ".join(v["name"] for v in variants) + "\n\n"
            + text + " Paired by cell and seed over the variant's cells. Difference: the variant's share of goals reached "
            "minus the base's, with Bonett and Price's 95 % interval for paired shares. Base only and variant only are the "
            "pairs in which one side alone reached the goal (the exact McNemar test, two-sided; Holm over the rows by set; "
            "the row over all sets is not in that family and its p is uncorrected). Times and "
            "clearances are medians with bootstrap 95 % intervals over the pairs in which both sides reached. Dropped: "
            "pairs with a run directory on one side only.\n\n" + "\n".join(lines) + "\n")
    Path(args.out).write_text(text)
    return 0


# ---- unpaired

def _counts(runs):
    return sum(r.reached for r in runs), len(runs), sum(r.contact for r in runs)


def _unpaired_rows(a_runs, b_runs, key, twins=False):
    """Per group (key of the cell): the two sides' goals reached, Fisher's two-sided p, and the contact runs, over the
    cells both sides ran (`twins`: a mission of the first side stands against its navigate cell of the second)."""
    groups = collections.OrderedDict()
    for cell, runs in a_runs.items():
        other = cell if cell in b_runs else TWINS.get(cell) if twins else None
        if other in b_runs and runs and b_runs[other]:
            a, b = groups.setdefault(key(cell), ([], []))
            a.extend(runs)
            b.extend(b_runs[other])
    rows = []
    for group, (a, b) in groups.items():
        (ka, na, ca), (kb, nb, cb) = _counts(a), _counts(b)
        rows.append({"group": group, "a": (ka, na), "b": (kb, nb), "p": stats.fisher_two_sided(ka, na, kb, nb),
                     "difference": _difference(kb / nb - ka / na, stats.difference_ci(ka, na, kb, nb)),
                     "contact": (ca, cb), "contact_p": stats.fisher_two_sided(ca, na, cb, nb)})
    return rows


def unpaired_table(args):
    a, b = read_set(args.a), read_set(args.b)
    text = caption([a, b], args.allow_incomplete)
    rows = _unpaired_rows(a["runs"], b["runs"], set_of, twins=True)
    if not rows:
        raise ValueError(f"{a['name']} and {b['name']} share no cell")
    adjusted = stats.holm([row["p"] for row in rows])
    lines = [f"| Set | Reached, {a['label']} | Reached, {b['label']} | Difference (95 %) | Fisher p | Holm p | Contact runs |",
             "|---|---|---|---|---|---|---|"]
    for row, holm_p in zip(rows, adjusted):
        lines.append(f"| {row['group']} | {row['a'][0]}/{row['a'][1]} | {row['b'][0]}/{row['b'][1]} | {row['difference']} | "
                     f"{_p(row['p'])} | {_p(holm_p)} | {row['contact'][0]} / {row['contact'][1]} |")
    text = (f"### {a['name']} against {b['name']} (unpaired)\n\n{text} Over the cells both ran (a mission against its "
            "navigate cell), pooled by set. Difference: the second's share of goals reached minus the first's, with "
            "Newcombe's 95 % interval. Fisher's exact test, two-sided, on the goals reached (a ROS stack's run is not "
            "reproducible bit for bit, so no pairs); Holm over the rows.\n\n" + "\n".join(lines) + "\n")
    if args.out:
        Path(args.out).write_text(text)
    else:
        print(text)
    return 0


# ---- the host transfer check

def transfer_table(args):
    mac, pc = read_set(args.mac), read_set(args.pc)
    if mac["run_set"] != pc["run_set"]:
        raise ValueError(f"{mac['name']} and {pc['name']}: the transfer check is one run set on two hosts")
    text = caption([mac, pc], args.allow_incomplete, one_host=False)
    rows = _unpaired_rows(mac["runs"], pc["runs"], group_of)
    if not rows:
        raise ValueError("the two probe sets share no cell")
    lines = ["| Group | Reached, first host | Reached, second host | Difference (95 %) | Fisher p | Contact runs | "
             "Fisher p, contact runs | Verdict |", "|---|---|---|---|---|---|---|---|"]
    differs, notes = False, []
    for row in rows:
        other = row["p"] < P_FLAG or row["contact_p"] < P_FLAG
        differs = differs or other
        if row["contact"][0] != row["contact"][1] and not row["contact_p"] < P_FLAG:
            notes.append(f"{row['group']} ({row['contact'][0]} against {row['contact'][1]}, p {_p(row['contact_p'])})")
        lines.append(f"| {row['group']} | {row['a'][0]}/{row['a'][1]} | {row['b'][0]}/{row['b'][1]} | {row['difference']} | "
                     f"{_p(row['p'])} | {row['contact'][0]} / {row['contact'][1]} | {_p(row['contact_p'])} | "
                     f"{'DIFFERS' if other else 'same'} |")
    text = (f"### The host transfer check\n\nFirst host: {mac['record']['host'].get('cpu')}; second host: "
            f"{pc['record']['host'].get('cpu')}. {text} A group differs when its goals reached or its contact runs "
            f"differ between the hosts (Fisher's exact test, two-sided, p < {P_FLAG}, each on its own).\n\n"
            + "\n".join(lines) + "\n\n"
            + (f"Contact runs differ without a flag in: {'; '.join(notes)}.\n\n" if notes else "")
            + ("**A group differs: stop for a ruling.**" if differs else "No group differs.") + "\n")
    Path(args.out).write_text(text)
    return int(differs)


# ---- Stage 1: the candidates and the rule

def _compared(items, set_name, condition, pooled):
    row = pair_row(items, medians=False)
    contact_b = sum(1 for _, x, y in items if x.contact and not y.contact)
    contact_c = sum(1 for _, x, y in items if y.contact and not x.contact)
    row.update(set=set_name, condition=condition, pooled=pooled, holm=None, contact_b=contact_b, contact_c=contact_c,
               contact_p=stats.mcnemar_exact(contact_b, contact_c))
    return row


def compare(default, changed):
    """The changed candidate against the default one. A row per set and condition: pair_row, and with it `holm` (the
    goals' exact McNemar p, Holm-adjusted over these rows), the contact runs' discordant pairs (`contact_b`: the
    default only, `contact_c`: the changed only) and their exact McNemar p. After a condition's sets one row over all
    its pairs (`pooled`, set "all sets"), outside Holm's family (`holm` None). A condition without a pair has no
    row."""
    rows = []
    for condition, base in default["runs"].items():
        kept, _ = pairs(base, changed["runs"][condition])
        rows += [_compared(items, set_name, condition, False) for set_name, items in _by_set(kept).items()]
        if kept:
            rows.append(_compared(kept, "all sets", condition, True))
    by_set = [row for row in rows if not row["pooled"]]
    for row, adjusted in zip(by_set, stats.holm([row["p"] for row in by_set])):
        row["holm"] = adjusted
    return rows


def taken(default, changed, needs_benefit=True):
    """The rule for one switch (design 5.3 as the user loosened it on 2026-12-11). The changed candidate must pass its
    timing limit and must not be worse. Worse in a set and condition: fewer goals reached (paired by cell and seed,
    exact McNemar, Holm over the sets and conditions, p < 0.05), or more contact runs (exact McNemar on the pairs'
    contacts, p < 0.05 in that set and condition, not adjusted: the stricter reading for contacts). Worse over all
    sets of a condition: the same two tests on all its pairs (p < 0.05, not adjusted), so that a small loss in every
    set counts. A condition without a pair is no evidence and stands against it.
    `needs_benefit` (parallel_seeds: more workers cost threads): it must also be better in at least one set and
    condition (p < 0.05, not adjusted) and reach more goals over all pairs of both conditions than it loses. The rate
    does not need it: 5 Hz is the design rate and is taken when it is not worse. (taken, the reasons: against it, or
    what it is better in and what was seen and is no veto, the rows of compare)."""
    against, better, notes = [], [], []
    if not changed["passes"]:
        against.append("misses its timing limit")
    if changed.get("runs") is None:
        return False, against or ["no runs"], []
    if default.get("runs") is None:
        return False, against + ["no runs of the candidate it is judged against"], []
    rows = compare(default, changed)
    for condition in default["runs"]:
        if not any(row["condition"] == condition for row in rows):
            against.append(f"no pairs, {condition}")
    for row in rows:
        counts = f"{row['variant_reached']}/{row['n']} against {row['base_reached']}/{row['n']}, p {_p(row['p'])}"
        contacts = f"{row['variant_contact']} against {row['base_contact']}, p {_p(row['contact_p'])}"
        more_contacts = row["contact_c"] > row["contact_b"]
        if row["pooled"]:
            if row["b"] > row["c"] and row["p"] < P_FLAG:
                against.append(f"worse over all sets, {row['condition']} ({counts})")
            if more_contacts and row["contact_p"] < P_FLAG:
                against.append(f"more contact runs over all sets, {row['condition']} ({contacts})")
            continue
        where = f"{row['set']}, {row['condition']}"
        counts += f", Holm {_p(row['holm'])}"
        if row["b"] > row["c"] and row["holm"] < P_FLAG:
            against.append(f"worse in {where} ({counts})")
        elif row["b"] > row["c"] and row["p"] < P_FLAG:
            notes.append(f"fewer goals reached in {where} ({counts}): no veto after the correction")
        if row["c"] > row["b"] and row["p"] < P_FLAG:
            better.append(f"better in {where} ({counts})")
        if more_contacts and row["contact_p"] < P_FLAG:
            against.append(f"more contact runs in {where} ({contacts})")
        elif more_contacts:
            notes.append(f"more contact runs in {where} ({contacts}): no veto")
    if needs_benefit:
        gained = sum(row["c"] for row in rows if row["pooled"])
        lost = sum(row["b"] for row in rows if row["pooled"])
        if not better:
            against.append("better in no set")
        elif gained <= lost:
            against.append(f"no net gain over all sets ({gained} gained, {lost} lost)")
    if against:
        return False, against, rows
    return True, (better or ["worse in no set and not over all sets"]) + notes, rows


def rule(candidates):
    """Design 5.3 as loosened (user, 2026-12-11): the rate first, at one seed worker (at four if 5 Hz misses its timing
    limit with one): 5 Hz is taken when it passes its limit and is not worse than 2.5 Hz. Then parallel_seeds at the
    chosen rate: four are taken when they are not worse and better (taken). Whatever differs from the tag in both
    switches (5 Hz with four workers) must also be not worse than the tag: "not worse" does not chain over two
    steps. candidates: {"25_1", "25_4", "50_1", "50_4"} -> {"passes", "runs": {condition: {cell: [Run]}} or None}.
    The result's `comparisons`: (title, the rows of compare) of every comparison made. ValueError when the tag's
    candidate misses its own limit."""
    if not candidates["25_1"]["passes"]:
        raise ValueError("25_1, the tag's candidate, misses its timing limit: nothing to judge the others against")
    if candidates["25_1"].get("runs") is None:
        raise ValueError("25_1, the tag's candidate, has no outcome runs: nothing to judge the others against")
    steps, comparisons, rate, forced = [], [], "25", False
    if candidates["50_1"]["passes"]:
        ok, why, rows = taken(candidates["25_1"], candidates["50_1"], needs_benefit=False)
        comparisons.append(("5 Hz against 2.5 Hz, one seed worker", rows))
        steps.append(f"The rate, 5 Hz against 2.5 Hz at one seed worker: {'taken' if ok else 'not taken'} ({'; '.join(why)}).")
        rate = "50" if ok else "25"
    elif candidates["50_4"]["passes"] and candidates["25_4"]["passes"]:
        # one switch changed: against 2.5 Hz at four; and, since four workers would then stand, against the tag too
        at_four, why_four, rows_four = taken(candidates["25_4"], candidates["50_4"], needs_benefit=False)
        over_tag, why_tag, rows_tag = taken(candidates["25_1"], candidates["50_4"], needs_benefit=False)
        comparisons += [("5 Hz against 2.5 Hz, four seed workers", rows_four),
                        ("5 Hz with four seed workers against the tag (2.5 Hz, one)", rows_tag)]
        ok = at_four and over_tag
        steps.append("The rate: 5 Hz misses its timing limit with one seed worker, so it is judged at four. Against "
                     f"2.5 Hz at four: {'taken' if at_four else 'not taken'} ({'; '.join(why_four)}). Against the tag "
                     f"(2.5 Hz, one worker): {'taken' if over_tag else 'not taken'} ({'; '.join(why_tag)}). "
                     f"{'5 Hz with four workers.' if ok else '2.5 Hz stays.'}")
        rate, forced = ("50", True) if ok else ("25", False)
    else:
        steps.append("The rate: 5 Hz misses its timing limit (or 2.5 Hz at four seed workers does, its reference at "
                     "four): 2.5 Hz stays.")
    if forced:
        workers = 4
        steps.append("parallel_seeds: 4 at 5 Hz (one seed worker misses the timing limit there).")
    else:
        hz = "5" if rate == "50" else "2.5"
        ok, why, rows = taken(candidates[f"{rate}_1"], candidates[f"{rate}_4"])
        if rows:
            comparisons.append((f"four seed workers against one, {hz} Hz", rows))
        step = f"parallel_seeds, 4 against 1 at {hz} Hz: {'taken' if ok else 'not taken'} ({'; '.join(why)})."
        if ok and rate == "50":  # two switches changed against the tag: the result is judged against the tag too
            ok, why, rows = taken(candidates["25_1"], candidates["50_4"], needs_benefit=False)
            comparisons.append(("5 Hz with four seed workers against the tag (2.5 Hz, one)", rows))
            step += (f" Against the tag (2.5 Hz, one worker): {'not worse' if ok else 'worse'} ({'; '.join(why)}): "
                     f"{'four workers stand' if ok else 'one worker stays'}.")
        workers = 4 if ok else 1
        steps.append(step)
    return {"profile": f"{rate}_{workers}", "rate_hz": 5.0 if rate == "50" else 2.5, "parallel_seeds": workers,
            "steps": steps, "comparisons": comparisons}


CANDIDATE = re.compile(r"^t_f2_(?P<profile>\d\d_\d)_(?:given|perc)$")


def candidates_table(args):
    timed, given = collections.defaultdict(list), collections.defaultdict(set)
    records = []
    for run_dir in map(Path, args.timing):
        record = manifest.read(run_dir)
        m = CANDIDATE.match(record["run_set"]["name"])
        if not m:
            raise ValueError(f"{run_dir}: {record['run_set']['name']} is no candidate's timing run set")
        if record["jobs"] != 1 or (record["pinning"] in (None, "none") and not args.allow_unpinned):
            raise ValueError(f"{record['run_set']['name']}: not one at a time and pinned: no timing result "
                             "(--allow-unpinned shows it)")
        runs = timing.runs_of(run_dir)
        timed[m.group("profile")] += runs
        given[m.group("profile")].add(record["run_set"]["name"])
        records.append({"record": record, "name": record["run_set"]["name"], "runs": {}, "run_set": record["run_set"],
                        "method": "f2", "dir": run_dir, "label": "F2", "timing_runs": len(runs)})
    root, sets, candidates, limits, open_items = Path(args.root), [], {}, {}, []
    for profile in run_matrix.PROFILES:
        # the limit is over both conditions' timing runs (design 5.3): one condition alone is no measurement of it
        lacking = sorted({f"t_f2_{profile}_given", f"t_f2_{profile}_perc"} - given[profile])
        if lacking:
            open_items.append(f"no timing run set {', '.join(lacking)}")
        limits[profile] = timing.f2_limit(timed[profile]) if timed.get(profile) and not lacking else None
        runs = {}
        for condition, suffix in (("given", "given"), ("perceived", "perc")):
            run_dir = root / "s1" / f"f2_{profile}_{suffix}"
            if (run_dir / manifest.NAME).is_file():
                sets.append(read_set(run_dir))
                runs[condition] = sets[-1]["runs"]
        candidates[profile] = {"passes": bool(limits[profile] and limits[profile]["passes"]),
                               "runs": runs if len(runs) == 2 else None}
        if candidates[profile]["passes"] and candidates[profile]["runs"] is None:
            open_items.append(f"candidate {profile} passes its timing limit and has no outcome runs of both conditions "
                              f"under {root}/s1")
    if open_items and not args.allow_incomplete:
        raise ValueError("the rule cannot be applied: " + "; ".join(open_items))
    text = caption(records + sets, args.allow_incomplete)
    open_items += [line for s in records + sets for line in shortfalls(s)]
    lines = ["| Candidate | F2 solve p99 (ms) | Limit (ms) | Cap (ms) | Solves over the cap | Timing limit |", "|---|---|---|---|---|---|"]
    for profile, limit in limits.items():
        lines.append(f"| {profile} | - | - | - | - | not measured (both conditions' timing run sets) |" if limit is None else
                     f"| {profile} | {limit['p99_ms']:.1f} | {limit['limit_ms']:.0f} | {limit['cap_ms']:.0f} | "
                     f"{100 * limit['over_cap_share']:.2f} % | {'passes' if limit['passes'] else 'MISSED'} |")
    lines += ["", "| Candidate | Condition | Set | Reached | 95 % | Contact runs |", "|---|---|---|---|---|---|"]
    for profile, candidate in candidates.items():
        for condition, by_cell in (candidate["runs"] or {}).items():
            by_set = collections.OrderedDict()
            for cell, runs in by_cell.items():
                by_set.setdefault(set_of(cell), []).extend(runs)
            for set_name, runs in by_set.items():
                if runs:
                    k, n, contact = _counts(runs)
                    low, high = stats.wilson(k, n)
                    lines.append(f"| {profile} | {condition} | {set_name} | {k}/{n} | {low:.2f}-{high:.2f} | {contact} |")
    if open_items:  # --allow-incomplete: the numbers that are there, and no result (Task 5 review M1, M7)
        verdict = ["**The rule cannot be applied** (" + "; ".join(open_items[:8])
                   + (f"; and {len(open_items) - 8} more" if len(open_items) > 8 else "") + ")."]
    else:
        try:
            result = rule(candidates)
        except ValueError as error:
            raise ValueError(f"the rule cannot be applied: {error}")
        verdict = ["**The rule's result: " + result["profile"] + f"** ({result['rate_hz']:g} Hz, parallel_seeds "
                   f"{result['parallel_seeds']}).", ""] + [f"- {step}" for step in result["steps"]]
        verdict += ["", "| Comparison | Set | Condition | Reached, default | Reached, changed | Difference (95 %) | "
                        "McNemar p | Holm p | Contact runs, default / changed | Contact on one side only, default / "
                        "changed | McNemar p, contact runs |",
                    "|---|---|---|---|---|---|---|---|---|---|---|"]
        for title, rows in result["comparisons"]:
            verdict += [f"| {title} | {row['set']} | {row['condition']} | {row['base_reached']}/{row['n']} | "
                        f"{row['variant_reached']}/{row['n']} | {_paired_difference(row)} | {_p(row['p'])} | "
                        f"{'-' if row['pooled'] else _p(row['holm'])} | {row['base_contact']} / {row['variant_contact']} | "
                        f"{row['contact_b']} / {row['contact_c']} | {_p(row['contact_p'])} |" for row in rows]
    text = ("### Stage 1: F2's rate and parallel_seeds\n\n" + text + " The timing limit: F2's solve p99 at most 75 % of "
            "the candidate's cap, on the timing set. The rule (design 5.3, loosened by the user on 2026-12-11): a "
            "changed candidate must pass its timing limit and must not be worse. Worse in a set and condition: fewer "
            f"goals reached (paired by cell and seed, exact McNemar, Holm over the sets and conditions, p < {P_FLAG}) "
            f"or more contact runs (exact McNemar on the pairs' contacts, p < {P_FLAG} in that set and condition, not "
            "adjusted). Worse over all sets of a condition (the rows 'all sets'): the same two tests on all its "
            f"pairs (p < {P_FLAG}, not adjusted), so that a small loss in every set counts. The rate first: 5 Hz, the "
            "design rate, is taken when it is not worse. Then parallel_seeds at the chosen rate: four workers must "
            f"also be better in at least one set and condition (p < {P_FLAG}, not adjusted) and reach more goals over "
            "all pairs than they lose. 5 Hz with four workers differs from the tag in both switches and must also be "
            "not worse than the tag. Every difference the rule judged is in the last table (the default's share of "
            "goals reached subtracted from the changed candidate's, with Bonett and Price's 95 % interval; contact on "
            "one side only: the pairs with a contact in the one run and none in the other).\n\n"
            + "\n".join(lines) + "\n\n"
            + "\n".join(verdict) + "\n")
    Path(args.out).write_text(text)
    return 0


# ---- the tilt seeds admitted

def tilt_table(args):
    sets = [read_set(d, tilt=True) for d in args.dirs]
    for s in sets:
        if s["method"] not in ("f2", "f2_4joint"):
            raise ValueError(f"{s['name']}: not an F2 run set (the tilt seeds are the medium layer's)")
    text = caption(sets, args.allow_incomplete)
    lines = ["| Run set | Cell | Runs with a tilt seed solved | Cycles with a tilt seed solved | Runs without a log |",
             "|---|---|---|---|---|"]
    for s in sets:
        for cell, runs in s["runs"].items():
            read = [r for r in runs if r.tilt_seed_cycles is not None]
            if runs:
                lines.append(f"| {s['name']} | {cell} | {sum(r.tilt_seed_cycles > 0 for r in read)}/{len(read)} | "
                             f"{sum(r.tilt_seed_cycles for r in read)} | {len(runs) - len(read)} |")
    Path(args.out).write_text(
        "### The tilt seeds solved\n\n" + text + " A tilt seed (the configuration's `passage.tilt_seeds`) is solved in a "
        "planning cycle when it is among the cycle's seed rows. The admitted pose seeds are solved in turn, one a cycle "
        "(`seeds_per_cycle: 1`), so a tilt seed is admitted in more cycles than it is solved in; the log does not hold "
        "the admissions. A run with a tilt seed solved is a run in which one was admitted: the runs counted here are a "
        "lower bound of the runs with one admitted.\n\n" + "\n".join(lines) + "\n")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="step", required=True)
    steps = {}

    def step(name, function):
        steps[name] = function
        parser = sub.add_parser(name)
        parser.add_argument("--allow-incomplete", action="store_true",
                            help="render with fewer than 20 runs in a cell or run sets missing: no table of record")
        return parser

    p = step("main", main_tables)
    p.add_argument("--matrix", default=str(ROOT / run_matrix.MATRIX))
    p.add_argument("--profile", required=True, help="the main table's F2 candidate (25_1, 25_4, 50_1, 50_4)")
    p.add_argument("--root", default=str(ROOT / run_sets.OUT_ROOT))
    p.add_argument("--out", required=True)
    p = step("pair", pair_table)
    p.add_argument("--base", nargs="+", required=True)
    p.add_argument("--variant", nargs="+", required=True)
    p.add_argument("--across-conditions", action="store_true",
                   help="pair a run set with one of the other condition (RQ3: perceived against given)")
    p.add_argument("--out", required=True)
    p = step("unpaired", unpaired_table)
    p.add_argument("--a", required=True)
    p.add_argument("--b", required=True)
    p.add_argument("--out")
    p = step("candidates", candidates_table)
    p.add_argument("--timing", nargs="+", required=True)
    p.add_argument("--root", default=str(ROOT / run_sets.OUT_ROOT))
    p.add_argument("--allow-unpinned", action="store_true")
    p.add_argument("--out", required=True)
    p = step("transfer", transfer_table)
    p.add_argument("--mac", required=True)
    p.add_argument("--pc", required=True)
    p.add_argument("--out", required=True)
    p = step("tilt", tilt_table)
    p.add_argument("dirs", nargs="+", metavar="DIR")
    p.add_argument("--out", required=True)
    args = ap.parse_args(argv)
    try:
        return steps[args.step](args)
    except (ValueError, OSError) as error:
        print(error, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
