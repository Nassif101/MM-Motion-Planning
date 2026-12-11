#!/usr/bin/env python3
"""Phase 6: B1 to B4 on the plant, several ROS stacks side by side, one container per stack (design 5.4).

    python3 tools/phase6/baseline_runner.py up N          # N stack containers, each its own compose project and network
    python3 tools/phase6/baseline_runner.py down
    python3 tools/phase6/baseline_runner.py run NAME... [--seeds N] [--real-time-factor F] [--cells A,B] [--out-root DIR]
    python3 tools/phase6/baseline_runner.py record RUN_SET_DIR

`run` takes the baseline run sets of the run matrix (b1 to b4) and hands their runs (cell, seed) to the stacks that are
up, one run per stack at a time (tools/run_nav_scenario.py --sim plant, which starts a fresh plant stack per run). A
run goes to OUT_ROOT/<stage>/<name>/<cell>-<method>-s<seed>, its console output beside it.

The invalid-run rule: a run is invalid, not failed, when the stack itself spoiled it, judged from the stack's own
records and never from the outcome: no summary (the stack or the runner died), no finished ground truth, a stall of the
bridge, late steps of 1 % or more, an arm controller that had to be restarted, an out-of-memory kill, a host that
slept. An invalid run is run again with the same seed, at most twice (-r1, -r2); every attempt is kept. A failed run
that is valid is never run again. A run set that is resumed goes on where it stopped."""
import argparse
import fcntl
import json
import shutil
import subprocess
import sys
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import manifest  # noqa: E402
import run_matrix  # noqa: E402

COMPOSE = ".devcontainer/docker-compose.stacks.yml"
OUT_ROOT = "experiment_runs/phase6"
MAX_ATTEMPTS = 3   # the run and two reruns
LATE_SHARE = 0.01  # late steps of 1 % or more (the bridge's 2 ms steps more than 20 ms late)
EXECUTE = subprocess.run


def container(index):
    return f"mm-stack-{index}-stack-1"


def compose(index, *arguments):
    return ["docker", "compose", "-p", f"mm-stack-{index}", "-f", str(ROOT / COMPOSE)] + list(arguments)


def running_stacks():
    """The stack containers that are up, in order."""
    out = subprocess.run(["docker", "ps", "--filter", "name=^mm-stack-[0-9]+-stack-1$", "--format", "{{.Names}}"],
                         capture_output=True, text=True, check=True).stdout.split()
    return sorted(out, key=lambda name: int(name.split("-")[2]))


def validity(summary):
    """Why a run is invalid (the stack spoiled it), or None for a valid run. Reads the stack's records only."""
    if summary is None:
        return "crashed"
    if summary.get("plant_truth_finished") is not True:
        return "no_truth"
    if (summary.get("stalls") or 0) > 0:
        return "stalled"
    steps = summary.get("bridge_steps") or 0
    if steps and (summary.get("late_steps") or 0) / steps >= LATE_SHARE:
        return "late"
    if (summary.get("arm_control_restarts") or 0) > 0:
        return "arm_control"
    if (summary.get("container_oom_kills_during_run") or 0) > 0:
        return "oom"
    if summary.get("host_woke_during_run"):
        return "host_slept"
    return None


def run_name(run, attempt=1):
    return f"{run['cell']}-{run['method']}-s{run['seed']}" + (f"-r{attempt - 1}" if attempt > 1 else "")


def read_summary(run_dir):
    try:
        return json.loads((Path(run_dir) / "summary.json").read_text())
    except (OSError, ValueError):
        return None


def next_attempt(run_set_dir, run):
    """The attempt to make now (1: the run, 2 and 3: its reruns), or None: a valid attempt exists or all are used."""
    for attempt in range(1, MAX_ATTEMPTS + 1):
        run_dir = ROOT / run_set_dir / run_name(run, attempt)
        if not run_dir.is_dir():
            return attempt
        if validity(read_summary(run_dir)) is None:
            return None
    return None


def run_one(run, attempt, stack, run_set_dir, factor, execute=None):
    """One attempt on one stack: run_nav_scenario.py into the stack's own scratch directory, then the run's directory
    moved to its name (an attempt that left no directory gets an empty one: it counts)."""
    execute = execute or EXECUTE
    scratch = Path(run_set_dir) / f"_stack_{stack}"
    shutil.rmtree(ROOT / scratch, ignore_errors=True)
    (ROOT / scratch).mkdir(parents=True)
    command = ([sys.executable, str(ROOT / "tools/run_nav_scenario.py"), "--sim", "plant", "--site", "construction_site_v2"]
               + run["controller_args"] + ["--seed", str(run["seed"]), "--real-time-factor", str(factor),
                                           "--container", stack, "--out-root", scratch.as_posix(), run["cell"]])
    name = run_name(run, attempt)
    with open(ROOT / run_set_dir / f"{name}.log", "w") as log:
        execute(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
    made = sorted(p for p in (ROOT / scratch).iterdir() if p.is_dir())
    final = ROOT / run_set_dir / name
    if made:
        shutil.move(str(made[-1]), str(final))
    else:
        final.mkdir()
    reason = validity(read_summary(final))
    print(f"{name} on {stack}: {'valid' if reason is None else 'INVALID (' + reason + ')'}", flush=True)


def run_queue(runs, run_set_dir, stacks, factor, execute=None):
    """Every run of `runs` that is not done, one per stack at a time; an invalid attempt is followed by the next on
    the same stack."""
    (ROOT / run_set_dir).mkdir(parents=True, exist_ok=True)
    pending, lock = list(runs), threading.Lock()

    def work(stack):
        while True:
            with lock:
                if not pending:
                    return
                run = pending.pop(0)
            while (attempt := next_attempt(run_set_dir, run)) is not None:
                run_one(run, attempt, stack, run_set_dir, factor, execute)

    threads = [threading.Thread(target=work, args=(stack,)) for stack in stacks]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()


def attempts(run_set_dir):
    """Run (its name without the rerun suffix) -> the attempts' summaries in order (None: no summary)."""
    out = {}
    for d in sorted(p for p in Path(run_set_dir).iterdir() if p.is_dir() and not p.name.startswith("_")):
        base, _, rerun = d.name.rpartition("-r")
        key, index = (base, int(rerun)) if base and rerun.isdigit() else (d.name, 0)
        out.setdefault(key, {})[index] = read_summary(d)
    return {key: [by_index[i] for i in sorted(by_index)] for key, by_index in out.items()}


def record(run_set_dir):
    """The table's note: runs whose last attempt is valid, the invalid attempts by reason, the reruns made, and the
    runs still invalid after their last attempt (counted as not reached in the tables)."""
    valid = reruns = unresolved = 0
    invalid = {}
    for summaries in attempts(run_set_dir).values():
        reasons = [validity(s) for s in summaries]
        reruns += len(summaries) - 1
        valid += reasons[-1] is None
        unresolved += reasons[-1] is not None
        for reason in reasons:
            if reason is not None:
                invalid[reason] = invalid.get(reason, 0) + 1
    return {"valid": valid, "invalid": invalid, "reruns": reruns, "unresolved": unresolved}


def run(args):
    stacks = running_stacks()
    if not stacks:
        print("no stack is up: baseline_runner.py up N", file=sys.stderr)
        return 2
    code = 0
    for name in args.names:
        run_set = next((dict(s) for s in run_matrix.load()["run_sets"] if s["name"] == name), None)
        if run_set is None or run_set["method"] not in run_matrix.CONTROLLERS:
            print(f"{name}: not a baseline run set of {run_matrix.MATRIX} (b1 to b4)", file=sys.stderr)
            return 2
        if (args.seeds or args.cells) and Path(args.out_root) == Path(OUT_ROOT):
            print(f"--seeds and --cells are for a rehearsal or a trial: name another --out-root than {OUT_ROOT} "
                  "(the runs of record are the matrix's)", file=sys.stderr)
            return 2
        if args.seeds:
            run_set["seeds"] = args.seeds
        if args.cells:
            run_set["cells"] = [c for c in run_set["cells"] if c in args.cells.split(",")]
            if not run_set["cells"]:
                print(f"{name}: none of its cells among {args.cells}: left out", flush=True)
                continue
        run_set["options"] = ["--real-time-factor", str(args.real_time_factor)]  # a condition: one per directory
        out = Path(args.out_root) / run_set["stage"] / name
        try:
            manifest.write(ROOT / out, run_set, len(stacks), None)
        except ValueError as error:
            print(error, file=sys.stderr)
            return 2
        with open(ROOT / out / ".lock", "w") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError:
                print(f"{name}: another runner holds {out}: one runner per run set", file=sys.stderr)
                return 2
            print(f"== {name}: {len(run_set['cells']) * run_set['seeds']} runs on {len(stacks)} stacks, into {out} ==",
                  flush=True)
            run_queue(run_matrix.baseline_runs(run_set), out, stacks, args.real_time_factor)
        note = record(ROOT / out)
        print(f"{name}: {json.dumps(note)}", flush=True)
        code = max(code, int(note["unresolved"] > 0))
    return code


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="step", required=True)
    up = sub.add_parser("up")
    up.add_argument("stacks", type=int)
    sub.add_parser("down")
    r = sub.add_parser("run")
    r.add_argument("names", nargs="+", metavar="NAME")
    r.add_argument("--seeds", type=int)
    r.add_argument("--real-time-factor", type=float, default=1.0)
    r.add_argument("--cells")
    r.add_argument("--out-root", default=OUT_ROOT)
    rec = sub.add_parser("record")
    rec.add_argument("run_set_dir")
    args = ap.parse_args(argv)
    if args.step == "up":
        for index in range(1, args.stacks + 1):
            subprocess.run(compose(index, "up", "-d"), check=True)
        print("up:", *running_stacks())
        return 0
    if args.step == "down":
        for name in running_stacks():
            subprocess.run(compose(int(name.split("-")[2]), "down"), check=True)
        return 0
    if args.step == "record":
        print(json.dumps(record(args.run_set_dir), indent=1))
        return 0
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
