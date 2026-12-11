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
records and never from the outcome: no summary (the stack died; an arm controller that does not come up ends the run
this way too), a process of the stack that died under the run, no finished ground truth, a stall of the bridge, late
steps of 1 % or more, an out-of-memory kill, a goal Nav2 rejected (it had no robot pose), a host that slept (macOS
alone records it; the reference host under Linux does not sleep). An invalid run is run again with the same seed, at
most twice (-r1, -r2); every attempt is kept. A failed run that is valid is never run again. A run set that is resumed
goes on where it stopped.

What is no attempt: a run the runner's own stop cut (Ctrl-C in the terminal reaches the runs in flight too; SIGTERM is
passed on to them), and a call that left no run directory (the stack's container is gone or the call was refused: the
method never ran). Such a stack is left out and its run goes back to the queue. A stack is one runner's at a time."""
import argparse
import contextlib
import fcntl
import json
import shutil
import signal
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
INTERRUPTED = {130, 137, 143, -2, -9, -15}  # a child that was stopped (as plant_campaign.INTERRUPTED): no attempt
STOP = threading.Event()  # the runner is told to stop: no attempt is begun, a cut one is not kept
CHILDREN = set()          # the run_nav_scenario.py processes under way
_CHILDREN_LOCK = threading.Lock()


def _execute(command, **kwargs):
    """subprocess.run, with the child on record while it runs (terminate passes the stop on to it)."""
    child = subprocess.Popen(command, **kwargs)
    with _CHILDREN_LOCK:
        CHILDREN.add(child)
    try:
        child.wait()
    finally:
        with _CHILDREN_LOCK:
            CHILDREN.discard(child)
    return child


EXECUTE = _execute


def terminate(signum, frame):
    """SIGTERM as Ctrl-C in the terminal: the children get SIGINT once (they stop their stacks on it; a second one
    would cut that short), the runner stops."""
    STOP.set()
    with _CHILDREN_LOCK:
        children = list(CHILDREN)
    for child in children:
        with contextlib.suppress(OSError):
            child.send_signal(signal.SIGINT)
    raise KeyboardInterrupt


def container(index):
    return f"mm-stack-{index}-stack-1"


def compose(index, *arguments):
    return ["docker", "compose", "-p", f"mm-stack-{index}", "-f", str(ROOT / COMPOSE)] + list(arguments)


def running_stacks():
    """The stack containers that are up, in order."""
    out = subprocess.run(["docker", "ps", "--filter", "name=^mm-stack-[0-9]+-stack-1$", "--format", "{{.Names}}"],
                         capture_output=True, text=True, check=True).stdout.split()
    return sorted(out, key=lambda name: int(name.split("-")[2]))


def stack_images(names):
    """Container -> its image's id."""
    return {name: subprocess.run(["docker", "inspect", "--format", "{{.Image}}", name], capture_output=True, text=True,
                                 check=True).stdout.strip() for name in names}


def stack_lock(name):
    """A stack's lock file: whatever the run set and its root, a stack runs one runner's runs (a run begins by
    stopping the stack's processes, so two runners on one stack spoil each other's runs)."""
    return ROOT / "experiment_runs" / f".stack-{name}.lock"


def take_stacks(names, held):
    """The stacks no other runner holds, locked for as long as `held` (an ExitStack) is open."""
    free = []
    for name in names:
        stack_lock(name).parent.mkdir(parents=True, exist_ok=True)
        lock = held.enter_context(open(stack_lock(name), "w"))
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            print(f"{name}: another runner uses it: left out", flush=True)
            continue
        free.append(name)
    return free


def validity(summary):
    """Why a run is invalid (the stack spoiled it), or None for a valid run. Reads the stack's records only."""
    if summary is None or (summary.get("stack_process_deaths") or 0) > 0:  # Nav2, MoveIt or the plant died under it
        return "crashed"
    if "stack_process_deaths" in summary and summary["stack_process_deaths"] is None:
        return "deaths_unknown"  # the runner could not read the processes' logs: not a count of zero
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
    if summary.get("goal_rejected"):  # Nav2 rejects a goal when it has no robot pose: the stack's fault
        return "goal_rejected"
    if summary.get("host_woke_during_run"):
        return "host_slept"
    return None


def stands(summaries):
    """Whether a run's attempts are its result: the last one is valid, or no rerun is left. False while a rerun is
    owed: the run is not finished (the tables leave it out and call the run set incomplete)."""
    return bool(summaries) and (validity(summaries[-1]) is None or len(summaries) >= MAX_ATTEMPTS)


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


def run_one(run, attempt, stack, run_set_dir, factor, execute=None, stop=None):
    """One attempt on one stack: run_nav_scenario.py into the stack's own scratch directory, then the run's directory
    moved to its name. "valid" or "invalid": the attempt is made and kept. "interrupted": the child was stopped (its
    exit code), or the runner was told to stop and the run left no summary: nothing is kept. "not_started": the call
    left no run directory (the container is gone, the call was refused): the method did not run, nothing is kept
    but the console output."""
    execute, stop = execute or EXECUTE, stop or STOP
    scratch = Path(run_set_dir) / f"_stack_{stack}"
    shutil.rmtree(ROOT / scratch, ignore_errors=True)
    (ROOT / scratch).mkdir(parents=True)
    command = ([sys.executable, str(ROOT / "tools/run_nav_scenario.py"), "--sim", "plant", "--site", "construction_site_v2"]
               + run["controller_args"] + ["--seed", str(run["seed"]), "--real-time-factor", str(factor),
                                           "--container", stack, "--out-root", scratch.as_posix(), run["cell"]])
    name = run_name(run, attempt)
    console = ROOT / run_set_dir / f"{name}.log"
    with open(console, "w") as log:
        done = execute(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
    made = sorted(p for p in (ROOT / scratch).iterdir() if p.is_dir())
    if getattr(done, "returncode", 0) in INTERRUPTED or (stop.is_set() and (not made or read_summary(made[-1]) is None)):
        shutil.rmtree(ROOT / scratch, ignore_errors=True)
        console.unlink()
        print(f"{name} on {stack}: interrupted (no attempt)", flush=True)
        return "interrupted"
    if not made:
        kept = console.with_name(f"{name}.{stack}.not-started.log")
        console.replace(kept)
        print(f"{name} on {stack}: NOT STARTED, no run directory (is the container up? {kept.name})", flush=True)
        return "not_started"
    final = ROOT / run_set_dir / name
    shutil.move(str(made[-1]), str(final))
    reason = validity(read_summary(final))
    print(f"{name} on {stack}: {'valid' if reason is None else 'INVALID (' + reason + ')'}", flush=True)
    return "valid" if reason is None else "invalid"


def run_queue(runs, run_set_dir, stacks, factor, execute=None, stop=None):
    """Every run of `runs` that is not done, one per stack at a time. An invalid attempt's rerun goes back to the head
    of the queue (the stack that is free first takes it). A stack whose call did not start, or whose worker failed,
    is left out and its run goes back; an interrupted attempt stops the queue (the stop reached the children).
    True when the queue was stopped."""
    stop = stop or STOP
    (ROOT / run_set_dir).mkdir(parents=True, exist_ok=True)
    pending, lock = list(runs), threading.Lock()

    def work(stack, finished):
        try:
            serve(stack)
        finally:
            finished.set()

    def serve(stack):
        while not stop.is_set():
            with lock:
                if not pending:
                    return
                run = pending.pop(0)
            attempt = next_attempt(run_set_dir, run)
            if attempt is None:
                continue
            try:
                result = run_one(run, attempt, stack, run_set_dir, factor, execute, stop)
            except Exception as error:  # the disk, a move: this stack makes no more runs; its run is another's
                print(f"{run_name(run, attempt)} on {stack}: the runner failed ({error}): the stack is left out", flush=True)
                result = "not_started"
            if result != "valid":
                with lock:
                    pending.insert(0, run)
            if result == "interrupted":
                stop.set()
            if result == "not_started":
                return

    # the workers' ends are waited for on events, not with Thread.join: a join that an interrupt cut takes the thread
    # for ended (Python 3.12), and the runner would leave while its runs still stop their stacks
    ends = [threading.Event() for _ in stacks]
    for stack, finished in zip(stacks, ends):
        threading.Thread(target=work, args=(stack, finished)).start()
    try:
        for finished in ends:
            finished.wait()
    except KeyboardInterrupt:  # Ctrl-C: the children got it too and stop their stacks; wait for them, start nothing
        stop.set()
        for finished in ends:
            finished.wait()
        raise
    return stop.is_set()


def attempts(run_set_dir):
    """Run (its name without the rerun suffix) -> the attempts' summaries in order (None: no summary)."""
    out = {}
    for d in sorted(p for p in Path(run_set_dir).iterdir() if p.is_dir() and not p.name.startswith("_")):
        base, _, rerun = d.name.rpartition("-r")
        key, index = (base, int(rerun)) if base and rerun.isdigit() else (d.name, 0)
        out.setdefault(key, {})[index] = read_summary(d)
    return {key: [by_index[i] for i in sorted(by_index)] for key, by_index in out.items()}


def record(run_set_dir):
    """The table's note: runs whose last attempt is valid, the invalid attempts by reason, the reruns made, the runs
    with a rerun owed (pending: the run set is not finished), and the runs still invalid after their last attempt
    (unresolved: not reached in the tables). And, for the note alone and never for the rule, how many invalid
    attempts did not reach the goal or had a contact (late steps can rise with the load of a contact), and the
    controller's loop-rate misses in the runs that stand valid (the trace of a loaded host that the plant's late steps
    do not show: the controllers run on wall time)."""
    valid = reruns = pending = unresolved = not_reached = contact = misses = with_misses = 0
    invalid = {}
    for summaries in attempts(run_set_dir).values():
        reasons = [validity(s) for s in summaries]
        reruns += len(summaries) - 1
        valid += reasons[-1] is None
        if reasons[-1] is None:
            missed = (summaries[-1].get("controller_log") or {}).get("loop_rate_misses") or 0
            misses, with_misses = misses + missed, with_misses + (missed > 0)
        pending += not stands(summaries)
        unresolved += reasons[-1] is not None and stands(summaries)
        for summary, reason in zip(summaries, reasons):
            if reason is not None:
                invalid[reason] = invalid.get(reason, 0) + 1
                if summary is not None:
                    contacts = summary.get("contacts") or {}
                    not_reached += (summary.get("task") or {}).get("status") != "succeeded"
                    contact += (contacts.get("plant_contacts") or 0) + (contacts.get("plant_substep_contacts") or 0) > 0
    return {"valid": valid, "invalid": invalid, "reruns": reruns, "pending": pending, "unresolved": unresolved,
            "invalid_not_reached": not_reached, "invalid_with_contact": contact, "loop_rate_misses": misses,
            "runs_with_loop_rate_misses": with_misses}


def inside_repository(out_root):
    """--out-root as run_nav_scenario.py takes it: relative to the repository's root and inside it."""
    path = Path(out_root)
    return not path.is_absolute() and ".." not in path.parts


def run(args):
    if not inside_repository(args.out_root):
        print(f"--out-root {args.out_root}: a directory inside the repository, relative to its root", file=sys.stderr)
        return 2
    of_record = (ROOT / args.out_root).resolve() == (ROOT / OUT_ROOT).resolve()
    if (args.seeds or args.cells) and of_record:
        print(f"--seeds and --cells are for a rehearsal or a trial: name another --out-root than {OUT_ROOT} "
              "(the runs of record are the matrix's)", file=sys.stderr)
        return 2
    up = running_stacks()
    if not up:
        print("no stack is up: baseline_runner.py up N", file=sys.stderr)
        return 2
    if len(set(stack_images(up).values())) > 1:
        print(f"the stacks do not run one image ({stack_images(up)}): baseline_runner.py down, then up", file=sys.stderr)
        return 2
    STOP.clear()
    if threading.current_thread() is threading.main_thread():
        signal.signal(signal.SIGTERM, terminate)
    with contextlib.ExitStack() as held:
        try:  # the stacks' number is qualified with no in-process run beside them (plan Task 10): the host alone
            held.enter_context(manifest.host_lock(exclusive=True))
        except OSError:
            print(f"another runner holds the host ({manifest.HOST_LOCK}): the baselines run with no in-process run "
                  "set beside them", file=sys.stderr)
            return 2
        stacks = take_stacks(up, held)
        if not stacks:
            print("no free stack: every stack that is up is another runner's", file=sys.stderr)
            return 2
        try:
            return run_sets_on(args, stacks)
        except KeyboardInterrupt:
            print("interrupted: the runs that were cut are no attempts; run again to go on", flush=True)
            return 130


def run_sets_on(args, stacks):
    code = 0
    for name in args.names:
        run_set = next((dict(s) for s in run_matrix.load()["run_sets"] if s["name"] == name), None)
        if run_set is None or run_set["method"] not in run_matrix.CONTROLLERS:
            print(f"{name}: not a baseline run set of {run_matrix.MATRIX} (b1 to b4)", file=sys.stderr)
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
        try:  # the build and the image on record are the stacks' (they run the baselines)
            manifest.write(ROOT / out, run_set, len(stacks), None, container=stacks[0])
        except ValueError as error:
            print(error, file=sys.stderr)
            return 2
        runs = run_matrix.baseline_runs(run_set)
        with open(ROOT / out / ".lock", "w") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError:
                print(f"{name}: another runner holds {out}: one runner per run set", file=sys.stderr)
                return 2
            print(f"== {name}: {len(runs)} runs on {len(stacks)} stacks, into {out} ==", flush=True)
            stopped = run_queue(runs, out, stacks, args.real_time_factor)
        note = record(ROOT / out)
        left = [run_name(r) for r in runs if next_attempt(out, r) is not None]
        print(f"{name}: {json.dumps(note)}", flush=True)
        if left:
            print(f"{name}: {len(left)} runs not made ({', '.join(left[:6])}{', ...' if len(left) > 6 else ''}): run "
                  "again when the stacks are up", flush=True)
        if stopped:
            raise KeyboardInterrupt
        code = max(code, int(note["unresolved"] > 0 or bool(left)))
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
