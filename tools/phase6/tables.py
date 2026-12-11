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
tilt seed was offered (the Plans frames' seed rows).

A run directory without a readable summary is a run that died: not reached. A baseline run is its last attempt; one
still invalid then is not reached and meets no expectation. A table of record needs 20 run directories in every cell
and one host: --allow-incomplete renders what is there and says so in the caption."""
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
PLANNER_ERRORS = range(200, 300)  # nav2_msgs ComputePathToPose's error codes (207 TIMEOUT, 208 NO_VALID_PATH, ...)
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
              "min_clearance_m,median_time_s,end_states")

Run = collections.namedtuple("Run", "cell seed outcome reached contact clearance_m time_s end_state tilt_seed_cycles valid")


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
    """The transfer check's cell groups (design 5.2): doors, gaps, beams, workers, tilted; else the cell's set."""
    for key, group in (("tilt_", "tilted"), ("worker", "workers"), ("e3_gap", "gaps"), ("e3_beam", "beams"),
                       ("door", "doors")):
        if key in cell:
            return group
    return set_of(cell)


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


def _run(cell, seed, summary, method, invalid=None, tilt=None):
    if invalid is not None:  # the stack spoiled every attempt: not reached, and nothing about the scenario
        return Run(cell, seed, "not_reached", False, False, None, None, f"invalid ({invalid})", tilt, False)
    if summary is None:
        return Run(cell, seed, "not_reached", False, False, None, None, "died", tilt, True)
    result = outcome(summary, method)
    contact = plant_campaign.contact(summary) if method in IN_PROCESS else summarize_nav_runs.contact(summary)
    time_s = summary.get("time_s")
    if time_s is None:
        time_s = (summary.get("task") or {}).get("total_time_s")
    return Run(cell, seed, result, result == "reached", bool(contact), summary.get("plant_min_clearance_m"), time_s,
               None if result == "reached" else end_state(summary, method), tilt, True)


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
    record --seed-detail). 0 for a configuration without tilt seeds; None without a readable log."""
    if not names:
        return 0
    try:
        cycles = medium_diag.cycles(medium_diag.frames_of(Path(run_dir) / "run.mmlog"))
    except (OSError, ValueError):
        return None
    return sum(any(row.get("name") in names for row in cycle["seeds"]) for cycle in cycles)


# ---- a run set

def load(run_set_dir, tilt=False):
    """{cell: [Run]} of a run set's directory, in the order of its manifest's cells and by seed. The runs are the run
    set's own (the names its manifest gives); one without a directory is missing, one without a summary died.
    `tilt`: the F2 runs' logs are read for the tilt seeds."""
    run_set_dir = Path(run_set_dir)
    run_set = manifest.read(run_set_dir)["run_set"]
    method = run_set["method"]
    by_cell = {cell: [] for cell in run_set["cells"]}
    if method in IN_PROCESS:
        perception_stats.summaries(run_set_dir)  # refuses a cell with runs under two conditions
        names = tilt_seed_names(run_set) if tilt and method != "b5" else None
        for name, run in run_sets.expected_runs(run_set, run_sets.corpus()).items():
            run_dir = run_set_dir / name
            if run_dir.is_dir():
                cycles = tilt_cycles(run_dir, names) if names is not None else None
                by_cell[run["cell"]].append(_run(run["cell"], run["seed"], _summary(run_dir), method, tilt=cycles))
    else:
        attempts = baseline_runner.attempts(run_set_dir)
        for run in run_matrix.baseline_runs(run_set):
            summaries = attempts.get(baseline_runner.run_name(run))
            if summaries:
                by_cell[run["cell"]].append(_run(run["cell"], run["seed"], summaries[-1], method,
                                                 invalid=baseline_runner.validity(summaries[-1])))
    return {cell: sorted(runs, key=lambda r: r.seed) for cell, runs in by_cell.items()}


def read_set(run_set_dir, tilt=False):
    record = manifest.read(run_set_dir)
    run_set = record["run_set"]
    label = METHODS[run_set["method"]] + ("" if run_set["condition"] == "ros" else f", {run_set['condition']}")
    return {"dir": Path(run_set_dir), "record": record, "run_set": run_set, "name": run_set["name"], "label": label,
            "method": run_set["method"], "condition": run_set["condition"], "runs": load(run_set_dir, tilt)}


def caption(sets, allow_incomplete, one_host=True):
    """The caption every table carries: the host, the tag, the seeds, the run sets. ValueError for two hosts or tags
    in one table, and for a cell with fewer than 20 run directories unless `allow_incomplete`."""
    hosts = sorted({f"{s['record']['host'].get('cpu')} ({s['record']['host'].get('os')})" for s in sets})
    tags = sorted({s["record"]["tag"] for s in sets})
    if one_host and len(hosts) > 1:
        raise ValueError(f"two hosts in one table ({'; '.join(hosts)}): a table is one host's")
    if len(tags) > 1:
        raise ValueError(f"two tags in one table ({', '.join(tags)})")
    short = [f"{s['name']}: {cell} ({len(runs)})" for s in sets for cell, runs in s["runs"].items()
             if len(runs) < RECORD_SEEDS]
    if short and not allow_incomplete:
        raise ValueError(f"fewer than {RECORD_SEEDS} run directories in {len(short)} cells ({'; '.join(short[:6])}"
                         f"{', ...' if len(short) > 6 else ''}): no table of record (--allow-incomplete shows it)")
    seeds = sorted({s["run_set"]["seeds"] for s in sets})
    text = (f"Host: {' and '.join(hosts)}; tag {tags[0]}; seeds 1-{seeds[0]}"
            + (f" to 1-{seeds[-1]}" if len(seeds) > 1 else "") + f"; run sets: {', '.join(s['name'] for s in sets)}.")
    if short:
        text += f" **Incomplete ({len(short)} cells with fewer than {RECORD_SEEDS} runs): not a table of record.**"
    for s in sets:
        if s["method"] not in IN_PROCESS:
            note = baseline_runner.record(s["dir"])
            if note["invalid"]:
                reasons = ", ".join(f"{reason} {count}" for reason, count in sorted(note["invalid"].items()))
                text += (f" {s['label']}: {sum(note['invalid'].values())} invalid attempts ({reasons}), "
                         f"{note['reruns']} reruns, {note['unresolved']} runs still invalid (not reached).")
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
    return {"n": len(runs), "reached": len(reached), "wilson": stats.wilson(len(reached), len(runs)) if runs else None,
            "expected": expectations[0] if len(expectations) == 1 else "per cell",
            "met": sum(met(r, e) for group, e in groups for r in group), "contact": sum(r.contact for r in runs),
            "clearance_m": min(clearances) if clearances else None,
            "time_s": statistics.median(times) if times else None,
            "ends": dict(collections.Counter(r.end_state for r in runs if not r.reached))}


def cell_row(runs, expected_outcome):
    return pooled_row([(runs, expected_outcome)])


def _f(value, digits):
    return "-" if value is None else f"{value:.{digits}f}"


def _p(p):
    return f"{p:.4f}" if p < 0.1 else f"{p:.3f}"


def _ends(ends):
    return ", ".join(f"{state} {count}" for state, count in sorted(ends.items())) or "-"


def _markdown(first, label, row):
    low, high = row["wilson"]
    return (f"| {first} | {label} | {row['reached']}/{row['n']} | {low:.2f}-{high:.2f} | {row['expected']} | {row['met']} | "
            f"{row['contact']} | {_f(row['clearance_m'], 3)} | {_f(row['time_s'], 1)} | {_ends(row['ends'])} |")


def _csv(set_name, cell, source, rows_of, row):
    low, high = row["wilson"]
    ends = "; ".join(f"{state} {count}" for state, count in sorted(row["ends"].items()))
    return ",".join([set_name, cell, METHODS[source["method"]], source["condition"], rows_of, str(row["n"]),
                     str(row["reached"]), f"{low:.4f}", f"{high:.4f}", row["expected"], str(row["met"]),
                     str(row["contact"]), _f(row["clearance_m"], 4).replace("-", ""),
                     _f(row["time_s"], 2).replace("-", ""), ends])


HEAD = ["| Cell | Method | Reached | 95 % | Expected | Met | Contact runs | Min clearance (m) | Median time (s) | "
        "Others ended |", "|---|---|---|---|---|---|---|---|---|---|"]
LEGEND = (" Reached: goals reached of the runs, with the Wilson 95 % interval. Met: the runs with the cell's expected "
          "outcome for the method. Min clearance: the smallest true clearance over the runs. Median time: of the runs "
          "that reached.")


# ---- the main tables

def main_tables(args):
    matrix = {r["name"]: r for r in json.loads(Path(args.matrix).read_text())["run_sets"]}
    names = [f"f2_{args.profile}_given", f"f2_{args.profile}_perc", "b5_given", "b5_perc", "f2_4joint_given",
             "f2_4joint_perc", "b1", "b2", "b3", "b4"]
    if names[0] not in matrix:
        raise ValueError(f"no candidate {args.profile} in {args.matrix}")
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
            lines.append(_markdown("pooled", s["label"], row))
            csv.append(_csv(set_name, "pooled", s, "", row))
            low, high = row["wilson"]
            summary.append(f"| {set_name} | {s['label']} | {row['reached']}/{row['n']} | {low:.2f}-{high:.2f} | "
                           f"{row['met']} | {row['contact']} |")
            summary_csv.append(",".join([set_name, METHODS[s["method"]], s["condition"], str(row["n"]),
                                         str(row["reached"]), f"{low:.4f}", f"{high:.4f}", str(row["met"]),
                                         str(row["contact"])]))
        if len(lines) == len(HEAD):
            lines = ["No runs of this set's cells."]
        files[f"main_{set_name}"] = (f"### {TITLES[set_name]}\n\n{base}{LEGEND}{NOTES.get(set_name, '')}\n\n"
                                     + "\n".join(lines) + "\n", "\n".join(csv) + "\n")
    files["main_summary"] = (
        f"### Summary over the sets\n\n{base} Pooled over each set's cells; the missions are B3's and B4's (their set in "
        "the corpus is the core).\n\n| Set | Method | Reached | 95 % | Met | Contact runs |\n|---|---|---|---|---|---|\n"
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


def _ci(value, digits):
    return "-" if value is None else f"{value[0]:.{digits}f} [{value[1]:.{digits}f}, {value[2]:.{digits}f}]"


def pair_table(args):
    if len(args.base) != len(args.variant):
        raise ValueError("--base and --variant: as many directories on each side (paired in the order given)")
    bases, variants = [read_set(d) for d in args.base], [read_set(d) for d in args.variant]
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
    lines = ["| Set | Base / variant | Pairs | Reached, base | Reached, variant | Base only | Variant only | McNemar p | "
             "Holm p | Contact runs | Median time (s), both reached | Median clearance (m), both reached | Dropped |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for index, (set_name, label, row, dropped) in enumerate(rows):
        lines.append(
            f"| {set_name} | {label} | {row['n']} | {row['base_reached']}/{row['n']} | {row['variant_reached']}/{row['n']} | "
            f"{row['b']} | {row['c']} | {_p(row['p'])} | {_p(adjusted[index]) if index in adjusted else '-'} | "
            f"{row['base_contact']} / {row['variant_contact']} | {_ci(row['base_time_s'], 1)} / {_ci(row['variant_time_s'], 1)} | "
            f"{_ci(row['base_clearance_m'], 3)} / {_ci(row['variant_clearance_m'], 3)} | {'' if dropped is None else dropped} |")
    text = ("### " + ", ".join(b["name"] for b in bases) + " against " + ", ".join(v["name"] for v in variants) + "\n\n"
            + text + " Paired by cell and seed over the variant's cells; base only and variant only are the pairs in which "
            "one side alone reached the goal (the exact McNemar test, two-sided; Holm over the rows by set). Times and "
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
                     "contact": (ca, cb)})
    return rows


def unpaired_table(args):
    a, b = read_set(args.a), read_set(args.b)
    text = caption([a, b], args.allow_incomplete)
    rows = _unpaired_rows(a["runs"], b["runs"], set_of, twins=True)
    if not rows:
        raise ValueError(f"{a['name']} and {b['name']} share no cell")
    adjusted = stats.holm([row["p"] for row in rows])
    lines = [f"| Set | Reached, {a['label']} | Reached, {b['label']} | Fisher p | Holm p | Contact runs |", "|---|---|---|---|---|---|"]
    for row, holm_p in zip(rows, adjusted):
        lines.append(f"| {row['group']} | {row['a'][0]}/{row['a'][1]} | {row['b'][0]}/{row['b'][1]} | {_p(row['p'])} | "
                     f"{_p(holm_p)} | {row['contact'][0]} / {row['contact'][1]} |")
    text = (f"### {a['name']} against {b['name']} (unpaired)\n\n{text} Over the cells both ran (a mission against its "
            "navigate cell), pooled by set: Fisher's exact test, two-sided, on the goals reached (a ROS stack's run is "
            "not reproducible bit for bit, so no pairs); Holm over the rows.\n\n" + "\n".join(lines) + "\n")
    if args.out:
        Path(args.out).write_text(text)
    else:
        print(text)
    return 0


# ---- the host transfer check

def transfer_table(args):
    mac, pc = read_set(args.mac), read_set(args.pc)
    text = caption([mac, pc], args.allow_incomplete, one_host=False)
    rows = _unpaired_rows(mac["runs"], pc["runs"], group_of)
    if not rows:
        raise ValueError("the two probe sets share no cell")
    lines = ["| Group | Reached, first host | Reached, second host | Fisher p | Contact runs | Verdict |", "|---|---|---|---|---|---|"]
    differs = False
    for row in rows:
        other = row["p"] < P_FLAG or row["contact"][0] != row["contact"][1]
        differs = differs or other
        lines.append(f"| {row['group']} | {row['a'][0]}/{row['a'][1]} | {row['b'][0]}/{row['b'][1]} | {_p(row['p'])} | "
                     f"{row['contact'][0]} / {row['contact'][1]} | {'DIFFERS' if other else 'same'} |")
    text = (f"### The host transfer check\n\nFirst host: {mac['record']['host'].get('cpu')}; second host: "
            f"{pc['record']['host'].get('cpu')}. {text} A group differs when its goals reached differ (Fisher's exact "
            f"test, two-sided, p < {P_FLAG}) or its contact runs do.\n\n" + "\n".join(lines) + "\n\n"
            + ("**A group differs: stop for a ruling.**" if differs else "No group differs.") + "\n")
    Path(args.out).write_text(text)
    return int(differs)


# ---- Stage 1: the candidates and the rule

def judge(default, changed):
    """{(set, condition): pair_row} of a changed candidate against the default one."""
    judged = collections.OrderedDict()
    for condition, base in default["runs"].items():
        kept, _ = pairs(base, changed["runs"][condition])
        for set_name, items in _by_set(kept).items():
            judged[(set_name, condition)] = pair_row(items, medians=False)
    return judged


def taken(default, changed):
    """Design 5.3's rule for one switch: the changed candidate is taken if it passes its timing limit, has no more
    contact runs in any set, is worse in goals reached in no set and better in at least one (paired, exact McNemar,
    p < 0.05; a set is judged in each condition). (taken, the reasons: against it, or the sets it is better in)."""
    against, better = [], []
    if not changed["passes"]:
        against.append("misses its timing limit")
    if changed.get("runs") is None:
        return False, against or ["no runs"]
    for (set_name, condition), row in judge(default, changed).items():
        where = f"{set_name}, {condition}"
        counts = f"{row['variant_reached']}/{row['n']} against {row['base_reached']}/{row['n']}, p {_p(row['p'])}"
        if row["variant_contact"] > row["base_contact"]:
            against.append(f"more contact runs in {where} ({row['variant_contact']} against {row['base_contact']})")
        if row["p"] < P_FLAG and row["b"] > row["c"]:
            against.append(f"worse in {where} ({counts})")
        if row["p"] < P_FLAG and row["c"] > row["b"]:
            better.append(f"better in {where} ({counts})")
    if not better:
        against.append("better in no set")
    return (False, against) if against else (True, better)


def rule(candidates):
    """Design 5.3: the rate first, at one seed worker (at four if 5 Hz misses its timing limit with one), then
    parallel_seeds at the chosen rate. candidates: {"25_1", "25_4", "50_1", "50_4"} -> {"passes", "runs": {condition:
    {cell: [Run]}} or None}. ValueError when the tag's candidate misses its own limit."""
    if not candidates["25_1"]["passes"]:
        raise ValueError("25_1, the tag's candidate, misses its timing limit: nothing to judge the others against")
    steps, rate, forced = [], "25", False
    if candidates["50_1"]["passes"]:
        ok, why = taken(candidates["25_1"], candidates["50_1"])
        steps.append(f"The rate, 5 Hz against 2.5 Hz at one seed worker: {'taken' if ok else 'not taken'} ({'; '.join(why)}).")
        rate = "50" if ok else "25"
    elif candidates["50_4"]["passes"] and candidates["25_4"]["passes"]:
        ok, why = taken(candidates["25_4"], candidates["50_4"])
        steps.append("The rate: 5 Hz misses its timing limit with one seed worker, so it is judged at four, against "
                     f"2.5 Hz at four: {'taken' if ok else 'not taken'} ({'; '.join(why)}).")
        rate, forced = ("50", True) if ok else ("25", False)
    else:
        steps.append("The rate: 5 Hz misses its timing limit (or 2.5 Hz at four seed workers does, its reference at "
                     "four): 2.5 Hz stays.")
    if forced:
        workers = 4
        steps.append("parallel_seeds: 4 at 5 Hz (one seed worker misses the timing limit there).")
    else:
        ok, why = taken(candidates[f"{rate}_1"], candidates[f"{rate}_4"])
        workers = 4 if ok else 1
        steps.append(f"parallel_seeds, 4 against 1 at {'5' if rate == '50' else '2.5'} Hz: "
                     f"{'taken' if ok else 'not taken'} ({'; '.join(why)}).")
    return {"profile": f"{rate}_{workers}", "rate_hz": 5.0 if rate == "50" else 2.5, "parallel_seeds": workers,
            "steps": steps}


CANDIDATE = re.compile(r"^t_f2_(?P<profile>\d\d_\d)_(?:given|perc)$")


def candidates_table(args):
    timed = collections.defaultdict(list)
    records = []
    for run_dir in map(Path, args.timing):
        record = manifest.read(run_dir)
        m = CANDIDATE.match(record["run_set"]["name"])
        if not m:
            raise ValueError(f"{run_dir}: {record['run_set']['name']} is no candidate's timing run set")
        if record["jobs"] != 1 or (record["pinning"] in (None, "none") and not args.allow_unpinned):
            raise ValueError(f"{record['run_set']['name']}: not one at a time and pinned: no timing result "
                             "(--allow-unpinned shows it)")
        timed[m.group("profile")] += timing.runs_of(run_dir)
        records.append({"record": record, "name": record["run_set"]["name"], "runs": {}, "run_set": record["run_set"],
                        "method": "f2", "dir": run_dir, "label": "F2"})
    root, sets, candidates, limits = Path(args.root), [], {}, {}
    for profile in run_matrix.PROFILES:
        limits[profile] = timing.f2_limit(timed[profile]) if timed.get(profile) else None
        runs = {}
        for condition, suffix in (("given", "given"), ("perceived", "perc")):
            run_dir = root / "s1" / f"f2_{profile}_{suffix}"
            if (run_dir / manifest.NAME).is_file():
                sets.append(read_set(run_dir))
                runs[condition] = sets[-1]["runs"]
        candidates[profile] = {"passes": bool(limits[profile] and limits[profile]["passes"]),
                               "runs": runs if len(runs) == 2 else None}
        if candidates[profile]["passes"] and candidates[profile]["runs"] is None and not args.allow_incomplete:
            raise ValueError(f"candidate {profile} passes its timing limit and has no outcome runs under {root}/s1")
        if limits[profile] is None and not args.allow_incomplete:
            raise ValueError(f"candidate {profile}: no timing run set given (t_f2_{profile}_given, _perc)")
    text = caption(records + sets, args.allow_incomplete)
    lines = ["| Candidate | F2 solve p99 (ms) | Limit (ms) | Cap (ms) | Solves over the cap | Timing limit |", "|---|---|---|---|---|---|"]
    for profile, limit in limits.items():
        lines.append(f"| {profile} | - | - | - | - | not measured |" if limit is None else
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
    try:
        result = rule(candidates)
        verdict = ["**The rule's result: " + result["profile"] + f"** ({result['rate_hz']:g} Hz, parallel_seeds "
                   f"{result['parallel_seeds']}).", ""] + [f"- {step}" for step in result["steps"]]
    except (ValueError, KeyError, TypeError) as error:
        if not args.allow_incomplete:
            raise ValueError(f"the rule cannot be applied: {error}")
        verdict = [f"**The rule cannot be applied: {error}.**"]
    text = ("### Stage 1: F2's rate and parallel_seeds\n\n" + text + " The timing limit: F2's solve p99 at most 75 % of "
            "the candidate's cap, on the timing set. The rule (design 5.3): a change of one switch is taken if the changed "
            "candidate passes its timing limit, has no more contact runs in any set, is worse in goals reached in no set "
            f"and better in at least one (paired by cell and seed, exact McNemar, p < {P_FLAG}; each set in each "
            "condition); the rate first, then parallel_seeds at the chosen rate.\n\n" + "\n".join(lines) + "\n\n"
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
    lines = ["| Run set | Cell | Runs with a tilt seed | Cycles with a tilt seed | Runs without a log |", "|---|---|---|---|---|"]
    for s in sets:
        for cell, runs in s["runs"].items():
            read = [r for r in runs if r.tilt_seed_cycles is not None]
            if runs:
                lines.append(f"| {s['name']} | {cell} | {sum(r.tilt_seed_cycles > 0 for r in read)}/{len(read)} | "
                             f"{sum(r.tilt_seed_cycles for r in read)} | {len(runs) - len(read)} |")
    Path(args.out).write_text("### The tilt seeds admitted\n\n" + text + " A tilt seed is admitted in a planning cycle "
                              "when it is among the cycle's seed rows (the configuration's `passage.tilt_seeds`).\n\n"
                              + "\n".join(lines) + "\n")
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
