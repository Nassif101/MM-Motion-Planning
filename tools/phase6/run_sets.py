#!/usr/bin/env python3
"""Phase 6: runs the in-process run sets of the run matrix (F2, B5 alone, the four-joint profile; b1 to b4 are
baseline_runner.py's), each into its own directory with its manifest written first:

    python3 tools/phase6/run_sets.py run NAME... [--seeds N] [--jobs J] [--pin CPUS] [--cells A,B] [--out-root DIR]
    python3 tools/phase6/run_sets.py status [--stage S] [--out-root DIR]

A run set goes to OUT_ROOT/<stage>/<name> (OUT_ROOT: experiment_runs/phase6, the runs of record; a rehearsal or a dry
run names another root and fewer seeds). A directory holds one condition: a run set that differs from the directory's
manifest (its seeds, cells, options, a configuration's checksum, the binary, the host) is refused. A stopped run set is
resumed by the same command (the campaign tool skips the runs that are done).

Timing run sets (design 5.7) run one at a time (--jobs 1), pinned (--pin CPUS, the campaign binary under `taskset -c`;
`--pin none` where the host cannot pin: recorded, and the timing tables refuse it as a result), after one warm-up run.
--cells restricts every named run set to those of its cells (a dry run); a run set with none of them is left out."""
import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import manifest  # noqa: E402
import run_matrix  # noqa: E402

OUT_ROOT = "experiment_runs/phase6"
CAMPAIGN = str(ROOT / "tools/plant/plant_campaign.py")
WARMUP = "_warmup"


def corpus():
    return json.loads((ROOT / run_matrix.CORPUS).read_text())


def run_set_of(name):
    """The committed matrix's run set of that name (KeyError naming it otherwise)."""
    for run_set in run_matrix.load()["run_sets"]:
        if run_set["name"] == name:
            return run_set
    raise KeyError(name)


def cell_of(run_dir_name):
    """The cell of a run directory's name, <cell>-<kind>-<mode>[-lattice][-tag]-s<seed>."""
    for kind in ("-f2-", "-b5-"):
        if kind in run_dir_name:
            return run_dir_name.split(kind)[0]
    return run_dir_name


def status_of(run_dir):
    """A run set's directory against its manifest: the runs expected, finished (a readable summary) and reached, and
    per cell the finished, the reached and the run directories without a summary (running, or dead: not reached)."""
    run_dir = Path(run_dir)
    run_set = manifest.read(run_dir)["run_set"]
    cells = {cell: {"finished": 0, "reached": 0, "no_summary": 0} for cell in run_set["cells"]}
    for d in sorted(p for p in run_dir.iterdir() if p.is_dir() and p.name != WARMUP):
        try:
            summary = json.loads((d / "summary.json").read_text())
        except (OSError, ValueError):
            cells.setdefault(cell_of(d.name), {"finished": 0, "reached": 0, "no_summary": 0})["no_summary"] += 1
            continue
        row = cells.setdefault(summary.get("cell") or cell_of(d.name), {"finished": 0, "reached": 0, "no_summary": 0})
        row["finished"] += 1
        row["reached"] += bool(summary.get("reached"))
    return {"expected": len(run_set["cells"]) * run_set["seeds"], "finished": sum(c["finished"] for c in cells.values()),
            "reached": sum(c["reached"] for c in cells.values()), "cells": cells}


def _call(arguments, out):
    return subprocess.run([sys.executable, CAMPAIGN] + arguments + ["--out", str(out)], cwd=ROOT).returncode


def run_one(name, args, all_cells):
    """Runs one run set; 0, 1 (a campaign call failed) or 2 (refused)."""
    try:
        run_set = dict(run_set_of(name))
    except KeyError:
        print(f"{name}: no run set of that name in {run_matrix.MATRIX}", file=sys.stderr)
        return 2
    if run_set["method"] not in run_matrix.KINDS:
        print(f"{name}: {run_set['method']} runs through the ROS stack: tools/phase6/baseline_runner.py", file=sys.stderr)
        return 2
    if args.seeds:
        run_set["seeds"] = args.seeds
    if args.cells:
        wanted = args.cells.split(",")
        run_set["cells"] = [c for c in run_set["cells"] if c in wanted]
        if not run_set["cells"]:
            print(f"{name}: none of its cells among {args.cells}: left out", flush=True)
            return 0
    jobs, pin = args.jobs, args.pin
    if run_set["timing"]:
        if jobs not in (None, 1) or not pin:
            print(f"{name}: a timing run set runs one at a time (--jobs 1) and pinned: --pin CPUS (or --pin none on a "
                  "host that cannot pin; its tables are then no result)", file=sys.stderr)
            return 2
        jobs = 1
    jobs = jobs or 4
    out = Path(args.out_root) / run_set["stage"] / name
    try:
        manifest.write(ROOT / out, run_set, jobs, pin)
    except ValueError as error:
        print(error, file=sys.stderr)
        return 2
    status = status_of(ROOT / out)
    if status["finished"] == status["expected"]:
        print(f"{name}: finished ({status['finished']} runs, {status['reached']} reached)", flush=True)
        return 0
    print(f"== {name}: {status['expected']} runs, {status['finished']} done, into {out} ==", flush=True)
    extra = ["--pin", pin] if pin and pin != "none" else []
    code = 0
    if run_set["timing"]:  # one run first whose numbers are not read: caches, the page cache, the frequency
        warm = run_matrix.invocations(dict(run_set, cells=run_set["cells"][:1]), all_cells, 1, seeds=1)[0]
        code = max(code, int(_call(warm + extra, out / WARMUP) != 0))
    for invocation in run_matrix.invocations(run_set, all_cells, jobs):
        code = max(code, int(_call(invocation + extra, out) != 0))
    return code


def run(args):
    all_cells, code = corpus(), 0
    for name in args.names:
        code = max(code, run_one(name, args, all_cells))
    return code


def show_status(args):
    root = ROOT / args.out_root
    for manifest_path in sorted(root.glob("*/*/" + manifest.NAME)):
        run_dir = manifest_path.parent
        if args.stage and run_dir.parent.name != args.stage:
            continue
        status = status_of(run_dir)
        print(f"{run_dir.parent.name}/{run_dir.name}: {status['finished']} of {status['expected']} runs, "
              f"{status['reached']} reached")
        for cell, row in status["cells"].items():
            if row["finished"] or row["no_summary"]:
                tail = f", {row['no_summary']} without a summary" if row["no_summary"] else ""
                print(f"  {cell}: {row['reached']}/{row['finished']}{tail}")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="step", required=True)
    r = sub.add_parser("run")
    r.add_argument("names", nargs="+", metavar="NAME")
    r.add_argument("--seeds", type=int, help="seeds 1..N in place of the run set's (a rehearsal)")
    r.add_argument("--jobs", type=int, help="runs side by side (default 4; a timing run set: 1)")
    r.add_argument("--pin", help="the CPUs the campaign binary is pinned to (taskset -c), or none")
    r.add_argument("--cells", help="comma-separated cells: every run set restricted to those of its cells")
    r.add_argument("--out-root", default=OUT_ROOT)
    s = sub.add_parser("status")
    s.add_argument("--stage")
    s.add_argument("--out-root", default=OUT_ROOT)
    args = ap.parse_args(argv)
    return run(args) if args.step == "run" else show_status(args)


if __name__ == "__main__":
    sys.exit(main())
