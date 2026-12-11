#!/usr/bin/env python3
"""Phase 6: runs the in-process run sets of the run matrix (F2, B5 alone, the four-joint profile; b1 to b4 are
baseline_runner.py's), each into its own directory with its manifest written first:

    python3 tools/phase6/run_sets.py run NAME... [--seeds N] [--jobs J] [--pin CPUS] [--cells A,B] [--out-root DIR]
    python3 tools/phase6/run_sets.py status [--stage S] [--out-root DIR]

A run set goes to OUT_ROOT/<stage>/<name> (OUT_ROOT: experiment_runs/phase6, the runs of record; a rehearsal or a dry
run names another root and fewer seeds). A directory holds one condition: a run set that differs from the directory's
manifest (its seeds, cells, options, a configuration's checksum, the binary, the host) is refused. A stopped run set is
resumed by the same command (the campaign tool skips the runs that are done). A run that ended without a summary and
was not interrupted is dead: it stays (not reached) and is not run again; --seeds and --cells need another root than
the runs of record's.

Timing run sets (design 5.7) run one at a time (--jobs 1), pinned (--pin CPUS, the campaign binary under `taskset -c`;
`--pin none` where the host cannot pin: recorded, and the timing tables refuse it as a result), after one warm-up run.
--cells restricts every named run set to those of its cells (a dry run); a run set with none of them is left out."""
import argparse
import fcntl
import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(ROOT / "tools/plant"))
import manifest  # noqa: E402
import plant_campaign  # noqa: E402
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


def expected_runs(run_set, all_cells):
    """Run directory name -> cell and campaign run, for every run of the run set (the campaign tool's own names)."""
    out = {}
    parser = plant_campaign.build_parser()
    for invocation in run_matrix.invocations(run_set, all_cells, 1):
        for r in plant_campaign.runs_for(parser.parse_args(invocation + ["--out", "x"])):
            out[r["name"]] = r
    return out


def status_of(run_dir, all_cells=None):
    """A run set's directory against its manifest: the runs expected, finished (a readable summary) and reached, the
    dead ones (ended without a summary and not interrupted: not reached, and not run again), and per cell the
    finished, the reached and the runs without a summary (running, interrupted or dead). Only the run set's own runs
    count; any other directory in it is listed under `foreign`."""
    run_dir = Path(run_dir)
    run_set = manifest.read(run_dir)["run_set"]
    expected = expected_runs(run_set, all_cells or corpus())
    cells = {cell: {"finished": 0, "reached": 0, "no_summary": 0} for cell in run_set["cells"]}
    dead, foreign = [], []
    for d in sorted(p for p in run_dir.iterdir() if p.is_dir() and p.name != WARMUP):
        if d.name not in expected:
            foreign.append(d.name)
            continue
        row = cells[expected[d.name]["cell"]]
        try:
            summary = json.loads((d / "summary.json").read_text())
        except (OSError, ValueError):
            row["no_summary"] += 1
            if plant_campaign.dead(d):
                dead.append(d.name)
            continue
        row["finished"] += 1
        row["reached"] += bool(summary.get("reached"))
    return {"expected": len(expected), "finished": sum(c["finished"] for c in cells.values()),
            "reached": sum(c["reached"] for c in cells.values()), "dead": dead, "foreign": foreign, "cells": cells}


def pending_runs(run_set, out, all_cells):
    """The run set's runs the campaign tool would still make: no summary, or a stale one (its own check), without the
    dead ones."""
    runs = list(expected_runs(run_set, all_cells).values())
    return [r for r in plant_campaign.pending(runs, ROOT / out) if not plant_campaign.dead(ROOT / out / r["name"])]


def _call(arguments, out):
    process = subprocess.Popen([sys.executable, CAMPAIGN] + arguments + ["--keep-dead", "--out", str(out)], cwd=ROOT)
    try:
        return process.wait()
    except KeyboardInterrupt:  # the campaign tool stops its runs in the container: wait for it
        process.wait()
        raise


GONE = 3  # the campaign tool's exit code when its container does not run (plant_campaign.ContainerGone)


def run_one(name, args, all_cells):
    """Runs one run set; 0, 1 (a campaign call failed), 2 (refused) or GONE (the container does not run)."""
    try:
        run_set = dict(run_set_of(name))
    except KeyError:
        print(f"{name}: no run set of that name in {run_matrix.MATRIX}", file=sys.stderr)
        return 2
    if run_set["method"] not in run_matrix.KINDS:
        print(f"{name}: {run_set['method']} runs through the ROS stack: tools/phase6/baseline_runner.py", file=sys.stderr)
        return 2
    if (args.seeds or args.cells) and Path(args.out_root) == Path(OUT_ROOT):
        print(f"--seeds and --cells are for a rehearsal or a dry run: name another --out-root than {OUT_ROOT} "
              "(the runs of record are the matrix's)", file=sys.stderr)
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
        if pin and pin != "none":
            plant_campaign.check_pin(pin)
        manifest.write(ROOT / out, run_set, jobs, pin)
    except ValueError as error:
        print(error, file=sys.stderr)
        return 2
    with open(ROOT / out / ".lock", "w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            print(f"{name}: another runner holds {out}: one runner per run set", file=sys.stderr)
            return 2
        try:  # a timing run set runs with nothing beside it; the others share the host among themselves
            host = manifest.host_lock(exclusive=bool(run_set["timing"]))
        except OSError:
            print(f"{name}: another runner holds the host ({manifest.HOST_LOCK}): a timing run set and the baselines "
                  "run with no other runner beside them", file=sys.stderr)
            return 2
        with host:
            return _run_locked(name, run_set, out, jobs, pin, all_cells)


def _run_locked(name, run_set, out, jobs, pin, all_cells):
    """run_one with the run set's directory and the host held."""
    status = status_of(ROOT / out, all_cells)
    if status["foreign"]:
        print(f"{name}: {out} holds runs that are not this run set's ({', '.join(status['foreign'][:5])}): one "
              "condition per directory", file=sys.stderr)
        return 2
    left = pending_runs(run_set, out, all_cells)
    tail = f", {len(status['dead'])} dead (not run again: {', '.join(status['dead'])})" if status["dead"] else ""
    if not left:
        print(f"{name}: finished ({status['finished']} of {status['expected']} runs, {status['reached']} reached{tail})",
              flush=True)
        return 0
    print(f"== {name}: {status['expected']} runs, {len(left)} to run{tail}, into {out} ==", flush=True)
    extra = ["--pin", pin] if pin and pin != "none" else []
    if run_set["timing"]:  # one run first whose numbers are not read: caches, the page cache, the frequency;
        # made again at every start of the runner (a resumed run set is as cold as a new one)
        shutil.rmtree(ROOT / out / WARMUP, ignore_errors=True)
        warm = run_matrix.invocations(dict(run_set, cells=run_set["cells"][:1]), all_cells, 1, seeds=1)[0]
        warmed = _call(warm + extra, out / WARMUP)
        if warmed != 0:
            print(f"{name}: the warm-up run failed: no timed run started", file=sys.stderr)
            return GONE if warmed == GONE else 1
    code = 0
    for invocation in run_matrix.invocations(run_set, all_cells, jobs):
        ended = _call(invocation + extra, out)
        if ended == GONE:  # the campaign tool's container does not run: every further call would fail at once
            return GONE
        code = max(code, int(ended != 0))
    return code


def run(args):
    all_cells, code = corpus(), 0
    for name in args.names:
        code = max(code, run_one(name, args, all_cells))
        if code == GONE:
            print(f"{name}: the container does not run: the runner stops here; started again it goes on where it "
                  "stopped (a run that left no log is run again)", file=sys.stderr)
            break
    return code


def show_status(args):
    root = ROOT / args.out_root
    for manifest_path in sorted(root.glob("*/*/" + manifest.NAME)):
        run_dir = manifest_path.parent
        if args.stage and run_dir.parent.name != args.stage:
            continue
        status = status_of(run_dir)
        print(f"{run_dir.parent.name}/{run_dir.name}: {status['finished']} of {status['expected']} runs, "
              f"{status['reached']} reached" + (f", {len(status['dead'])} dead" if status["dead"] else "")
              + (f", {len(status['foreign'])} FOREIGN directories" if status["foreign"] else ""))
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
