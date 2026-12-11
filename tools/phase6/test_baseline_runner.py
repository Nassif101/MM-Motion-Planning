"""Phase 6 Task 4: B1-B4 side by side, one stack per container, and the invalid-run rule (design 5.4)."""
import json
import threading
from pathlib import Path

import pytest

import baseline_runner as br
import manifest

CLEAN = {"stalls": 0, "late_steps": 3, "bridge_steps": 50000, "plant_truth_finished": True, "arm_control_restarts": 0,
         "container_oom_kills_during_run": 0, "host_woke_during_run": False}
RUN = {"cell": "v2_open_yard_nav", "method": "b1", "seed": 4, "controller_args": ["--controller", "dwb"]}


def summary(**changes):
    return {**CLEAN, "reached": True, "task": {"status": "succeeded"}, **changes}


INTERRUPT = "interrupt"  # a scripted attempt: the child dies of SIGINT, a partial run directory behind it


class Done:
    def __init__(self, returncode=0):
        self.returncode = returncode


class Stack:
    """Stands in for run_nav_scenario.py: each call writes the next scripted summary (None: no summary at all) into a
    new run directory under the --out-root it was given. `dead`: containers that cannot be reached (the call fails
    before it makes a run directory); `broken`: containers whose call raises; `barrier`: the first call of every
    container waits for the others'; `during`: called inside every call (the stop of a runner)."""

    def __init__(self, script, dead=(), broken=(), barrier=None, during=None):
        self.script, self.calls, self.lock = list(script), [], threading.Lock()
        self.dead, self.broken, self.barrier, self.during, self.seen = set(dead), set(broken), barrier, during, set()

    def by(self, container):
        return [c for c in self.calls if c[c.index("--container") + 1] == container]

    def __call__(self, command, **kwargs):
        container = command[command.index("--container") + 1]
        with self.lock:
            self.calls.append(command)
            first = container not in self.seen
            self.seen.add(container)
            special = container in self.dead or container in self.broken
            result = None if special else self.script.pop(0) if self.script else summary()
            n = len(self.calls)
        if self.barrier is not None and first:
            self.barrier.wait(timeout=5)
        if self.during is not None:
            self.during()
        if container in self.broken:
            raise OSError("the disk is full")
        if container in self.dead:
            return Done(1)
        out = Path(command[command.index("--out-root") + 1])
        run_dir = br.ROOT / out / f"20261231T0000{n:02d}Z-{command[-1]}-plant"
        run_dir.mkdir(parents=True)
        if result is INTERRUPT:
            return Done(-2)
        if result is not None:
            (run_dir / "summary.json").write_text(json.dumps(result))
        return Done()


def note(**changes):
    return {"valid": 0, "invalid": {}, "reruns": 0, "pending": 0, "unresolved": 0, "invalid_not_reached": 0,
            "invalid_with_contact": 0, "loop_rate_misses": 0, "runs_with_loop_rate_misses": 0, **changes}


def attempt_dirs(run_set_dir):
    return sorted(p.name for p in run_set_dir.iterdir() if p.is_dir() and not p.name.startswith("_"))


@pytest.fixture
def root(tmp_path, monkeypatch):
    monkeypatch.setattr(br, "ROOT", tmp_path)
    monkeypatch.setattr(br, "STOP", threading.Event())  # a runner's own: a stop of one test is not the next one's
    monkeypatch.setattr(manifest, "HOST_LOCK", tmp_path / ".host.lock")  # not this computer's
    return tmp_path


def test_validity_names_what_the_stack_spoiled():
    assert br.validity(summary()) is None
    assert br.validity(None) == "crashed"
    assert br.validity(summary(plant_truth_finished=False)) == "no_truth"
    assert br.validity({k: v for k, v in summary().items() if k != "plant_truth_finished"}) == "no_truth"
    assert br.validity(summary(stalls=1)) == "stalled"
    assert br.validity(summary(late_steps=500)) == "late"       # 1 % of 50000
    assert br.validity(summary(late_steps=499)) is None
    assert br.validity(summary(arm_control_restarts=1)) == "arm_control"
    assert br.validity(summary(container_oom_kills_during_run=1)) == "oom"
    assert br.validity(summary(host_woke_during_run=True)) == "host_slept"
    assert br.validity(summary(stack_process_deaths=1)) == "crashed"  # review I1: Nav2 or MoveIt died under the run
    assert br.validity(summary(stack_process_deaths=0)) is None
    assert br.validity(summary(goal_rejected=True)) == "goal_rejected"  # review M8: Nav2 without a robot pose
    # the whole-branch review's M6: a count the runner could not read (the logs were not readable) is no zero
    assert br.validity(summary(stack_process_deaths=None)) == "deaths_unknown"


def test_validity_never_reads_the_outcome():
    class Watched(dict):
        read = set()

        def get(self, key, default=None):
            Watched.read.add(key)
            return super().get(key, default)

        def __getitem__(self, key):
            Watched.read.add(key)
            return super().__getitem__(key)

    for late in (3, 5000):
        answers = {br.validity(Watched(summary(late_steps=late, reached=reached, plant_contacts=contacts,
                                               task={"status": status})))
                   for reached in (True, False) for contacts in (0, 7) for status in ("succeeded", "failed")}
        assert len(answers) == 1
    assert Watched.read <= {"stalls", "late_steps", "bridge_steps", "plant_truth_finished", "arm_control_restarts",
                            "container_oom_kills_during_run", "host_woke_during_run", "stack_process_deaths",
                            "goal_rejected"}


def test_a_stalled_run_is_invalid_and_rerun_with_the_same_seed(root):
    stack = Stack([summary(stalls=2), summary(reached=False, task={"status": "failed"})])
    br.run_queue([RUN], Path("runs/b1"), ["c1"], 1.0, execute=stack)
    assert len(stack.calls) == 2
    assert all(c[c.index("--seed") + 1] == "4" and c[-1] == "v2_open_yard_nav" for c in stack.calls)
    assert attempt_dirs(root / "runs/b1") == ["v2_open_yard_nav-b1-s4", "v2_open_yard_nav-b1-s4-r1"]
    assert br.record(root / "runs/b1") == note(valid=1, invalid={"stalled": 1}, reruns=1)


def test_a_third_invalid_attempt_stays_and_no_fourth_is_made(root):
    stack = Stack([summary(stalls=1), None, summary(late_steps=5000), summary()])
    br.run_queue([RUN], Path("runs/b1"), ["c1"], 1.0, execute=stack)
    assert len(stack.calls) == 3
    assert br.record(root / "runs/b1") == note(invalid={"stalled": 1, "crashed": 1, "late": 1}, reruns=2, unresolved=1)
    br.run_queue([RUN], Path("runs/b1"), ["c1"], 1.0, execute=stack)  # a resumed run set does not try again
    assert len(stack.calls) == 3


def test_a_valid_failed_run_is_not_rerun(root):
    stack = Stack([summary(reached=False, plant_contacts=3, task={"status": "failed", "failed_step": 3})])
    br.run_queue([RUN], Path("runs/b1"), ["c1"], 1.0, execute=stack)
    br.run_queue([RUN], Path("runs/b1"), ["c1"], 1.0, execute=stack)
    assert len(stack.calls) == 1
    assert br.record(root / "runs/b1") == note(valid=1)


def test_every_attempt_directory_is_kept(root):
    stack = Stack([summary(stalls=1), summary()])
    br.run_queue([RUN], Path("runs/b1"), ["c1"], 1.0, execute=stack)
    first = json.loads((root / "runs/b1/v2_open_yard_nav-b1-s4/summary.json").read_text())
    second = json.loads((root / "runs/b1/v2_open_yard_nav-b1-s4-r1/summary.json").read_text())
    assert first["stalls"] == 1 and second["stalls"] == 0
    assert (root / "runs/b1/v2_open_yard_nav-b1-s4.log").is_file()


SIX = [dict(RUN, seed=seed, cell=cell) for seed in (1, 2, 3) for cell in ("v2_open_yard_nav", "v2_chicane_nav")]


def test_two_stacks_never_get_the_same_run(root):
    stack = Stack([], barrier=threading.Barrier(3))  # every stack holds a run before any ends
    br.run_queue(SIX, Path("runs/b1"), ["c1", "c2", "c3"], 1.0, execute=stack)
    seen = [(c[-1], c[c.index("--seed") + 1]) for c in stack.calls]
    assert len(seen) == 6 and len(set(seen)) == 6
    assert all(stack.by(container) for container in ("c1", "c2", "c3"))
    # a stack's scratch directory is its own: two stacks that start in the same second do not share a run directory
    assert all(c[c.index("--out-root") + 1].endswith(f"_stack_{c[c.index('--container') + 1]}") for c in stack.calls)


def test_an_interrupted_attempt_is_no_attempt_and_nothing_runs_after_it(root):
    # review C1: Ctrl-C reaches the children too; a run it cut is not a crash of the stack and uses up no attempt
    stack = Stack([INTERRUPT])
    assert br.run_queue(SIX, Path("runs/b1"), ["c1"], 1.0, execute=stack) is True
    assert len(stack.calls) == 1 and attempt_dirs(root / "runs/b1") == []
    assert not list((root / "runs/b1").glob("*.log"))
    assert br.record(root / "runs/b1") == note()
    br.STOP.clear()  # the runner is started again
    assert br.run_queue(SIX[:1], Path("runs/b1"), ["c1"], 1.0, execute=stack) is False  # the run's first attempt
    assert attempt_dirs(root / "runs/b1") == ["v2_open_yard_nav-b1-s1"]


def test_a_stop_keeps_a_run_that_finished_and_starts_no_other(root):
    stop = threading.Event()
    stack = Stack([], during=stop.set)  # the runner is told to stop while the first run is under way; the run ends
    assert br.run_queue(SIX, Path("runs/b1"), ["c1"], 1.0, execute=stack, stop=stop) is True
    assert len(stack.calls) == 1 and attempt_dirs(root / "runs/b1") == ["v2_open_yard_nav-b1-s1"]
    assert br.record(root / "runs/b1") == note(valid=1)


def test_a_stop_drops_an_attempt_without_a_summary(root):
    stop = threading.Event()
    stack = Stack([None], during=stop.set)  # the child was cut, whatever its exit code says
    assert br.run_queue(SIX, Path("runs/b1"), ["c1"], 1.0, execute=stack, stop=stop) is True
    assert len(stack.calls) == 1 and attempt_dirs(root / "runs/b1") == []


def test_a_dead_stack_makes_no_attempts_and_the_other_makes_every_run(root, capsys):
    # review C2: a call that leaves no run directory never reached the method (the container is gone, the call was
    # refused): no attempt; the stack is left out and its run goes back to the queue
    stack = Stack([], dead={"c2"}, barrier=threading.Barrier(2))
    assert br.run_queue(SIX, Path("runs/b1"), ["c1", "c2"], 1.0, execute=stack) is False
    assert len(stack.by("c2")) == 1 and len(stack.by("c1")) == 6
    assert len(attempt_dirs(root / "runs/b1")) == 6
    assert br.record(root / "runs/b1") == note(valid=6)
    assert "c2" in capsys.readouterr().out
    assert (root / "runs/b1/v2_open_yard_nav-b1-s1.c2.not-started.log").is_file() or list(
        (root / "runs/b1").glob("*.c2.not-started.log"))


def test_a_worker_that_fails_leaves_its_stack_out_and_its_run_to_the_others(root, capsys):
    stack = Stack([], broken={"c2"}, barrier=threading.Barrier(2))  # review M3
    br.run_queue(SIX, Path("runs/b1"), ["c1", "c2"], 1.0, execute=stack)
    assert len(stack.by("c2")) == 1 and len(stack.by("c1")) == 6
    assert br.record(root / "runs/b1") == note(valid=6)
    assert "the disk is full" in capsys.readouterr().out


def test_a_rerun_may_go_to_another_stack(root):
    # review M9: the rerun of an invalid attempt goes back to the queue's head, for the stack that is free first
    stack = Stack([summary(stalls=1), summary()])
    br.run_queue([RUN], Path("runs/b1"), ["c1"], 1.0, execute=stack)
    assert br.record(root / "runs/b1") == note(valid=1, invalid={"stalled": 1}, reruns=1)


def test_a_rerun_that_is_owed_is_pending_not_unresolved(root):
    # review I2: a run set that stopped between an invalid attempt and its rerun
    stalled = summary(stalls=1, reached=False, task={"status": "aborted"}, contacts={"plant_contacts": 2})
    assert not br.stands([]) and not br.stands([stalled]) and not br.stands([stalled, None])
    assert br.stands([stalled, summary()]) and br.stands([summary(reached=False)])
    assert br.stands([stalled, stalled, stalled]) and br.stands([stalled, stalled, None])  # no rerun is left
    run_dir = root / "runs/b1/v2_open_yard_nav-b1-s4"
    run_dir.mkdir(parents=True)
    (run_dir / "summary.json").write_text(json.dumps(stalled))
    # review M10: what the invalid attempts' outcomes were, for the table's note alone
    assert br.record(root / "runs/b1") == note(invalid={"stalled": 1}, pending=1, invalid_not_reached=1,
                                               invalid_with_contact=1)


def test_the_command_is_run_nav_scenarios_on_the_plant(root):
    stack = Stack([])
    br.run_queue([dict(RUN, method="b4", controller_args=["--controller", "rpp", "--footprint-mode", "dynamic"])],
                 Path("runs/b4"), ["mm-stack-1-stack-1"], 2.0, execute=stack)
    c = stack.calls[0]
    assert c[1].endswith("tools/run_nav_scenario.py")
    assert c[2:c.index("--seed")] == ["--sim", "plant", "--site", "construction_site_v2", "--controller", "rpp",
                                      "--footprint-mode", "dynamic"]
    assert c[c.index("--real-time-factor") + 1] == "2.0" and c[c.index("--container") + 1] == "mm-stack-1-stack-1"


def test_the_stacks_names_and_compose_commands():
    assert br.container(2) == "mm-stack-2-stack-1"
    up = br.compose(2, "up", "-d")
    assert up[:6] == ["docker", "compose", "-p", "mm-stack-2", "-f", str(br.ROOT / br.COMPOSE)] and up[6:] == ["up", "-d"]


def test_run_refuses_an_in_process_run_set_and_another_factor_in_the_directory(root, monkeypatch, capsys):
    monkeypatch.setattr(manifest, "build_facts", lambda container=None: {"binary_sha256": "b", "build_type": "R"})
    monkeypatch.setattr(manifest, "host_facts", lambda: {"cpu": "c", "machine": "m"})
    monkeypatch.setattr(manifest, "checksums", lambda run_set: {"corpus": "x"})
    stack = Stack([])
    monkeypatch.setattr(br, "EXECUTE", stack)
    monkeypatch.setattr(br, "running_stacks", lambda: ["mm-stack-1-stack-1"])
    monkeypatch.setattr(br, "stack_images", lambda names: {name: "sha256:f0" for name in names})
    assert br.main(["run", "f2_25_1_given", "--out-root", "runs"]) == 2
    assert br.main(["run", "b3", "--seeds", "1", "--out-root", "runs"]) == 0
    assert len(stack.calls) == 3
    kept = manifest.read(root / "runs/final/b3")
    assert kept["run_set"]["options"] == ["--real-time-factor", "1.0"] and kept["jobs"] == 1
    assert br.main(["run", "b3", "--seeds", "1", "--real-time-factor", "3", "--out-root", "runs"]) == 2
    assert "run_set.options" in capsys.readouterr().err


def _stubbed(monkeypatch, stacks=("mm-stack-1-stack-1",), **stack_options):
    asked = []
    monkeypatch.setattr(manifest, "build_facts",
                        lambda container=None: asked.append(container) or {"binary_sha256": "b", "build_type": "R"})
    monkeypatch.setattr(manifest, "host_facts", lambda: {"cpu": "c", "machine": "m"})
    monkeypatch.setattr(manifest, "checksums", lambda run_set: {"corpus": "x"})
    stack = Stack([], **stack_options)
    stack.asked = asked
    monkeypatch.setattr(br, "EXECUTE", stack)
    monkeypatch.setattr(br, "running_stacks", lambda: list(stacks))
    monkeypatch.setattr(br, "stack_images", lambda names: {name: "sha256:f0" for name in names})
    return stack


def test_seeds_and_cells_are_refused_under_the_root_of_the_runs_of_record(root, monkeypatch, capsys):
    stack = _stubbed(monkeypatch)
    assert br.main(["run", "b3", "--seeds", "1"]) == 2
    assert br.main(["run", "b3", "--cells", "v2_door_105_mission"]) == 2
    assert stack.calls == [] and "--out-root" in capsys.readouterr().err
    assert not (root / br.OUT_ROOT).exists()


def test_a_second_runner_on_the_same_run_set_is_refused(root, monkeypatch, capsys):
    import fcntl
    stack = _stubbed(monkeypatch)
    assert br.main(["run", "b3", "--seeds", "1", "--out-root", "runs"]) == 0
    before = len(stack.calls)
    with open(root / "runs/final/b3/.lock", "w") as held:
        fcntl.flock(held, fcntl.LOCK_EX)
        assert br.main(["run", "b3", "--seeds", "1", "--out-root", "runs"]) == 2
    assert len(stack.calls) == before and "another runner" in capsys.readouterr().err


def test_a_run_set_is_not_resumed_with_another_number_of_stacks(root, monkeypatch, capsys):
    stack = _stubbed(monkeypatch)
    assert br.main(["run", "b3", "--seeds", "1", "--out-root", "runs"]) == 0
    before = len(stack.calls)
    monkeypatch.setattr(br, "running_stacks", lambda: ["mm-stack-1-stack-1", "mm-stack-2-stack-1"])
    assert br.main(["run", "b3", "--seeds", "1", "--out-root", "runs"]) == 2  # the load side by side is a condition
    assert len(stack.calls) == before and "jobs" in capsys.readouterr().err


def test_out_root_is_a_directory_inside_the_repository(root, monkeypatch, capsys):
    # review M2: run_nav_scenario.py refuses the others, after the manifest is written and an attempt is used
    stack = _stubbed(monkeypatch)
    assert br.main(["run", "b3", "--seeds", "1", "--out-root", str(root / "elsewhere")]) == 2
    assert br.main(["run", "b3", "--seeds", "1", "--out-root", "runs/../../outside"]) == 2
    assert stack.calls == [] and capsys.readouterr().err.count("inside the repository") == 2
    (root / "experiment_runs").mkdir()
    (root / "alias").symlink_to(root / "experiment_runs")  # the records' root by another name
    assert br.main(["run", "b3", "--seeds", "1", "--out-root", "alias/phase6"]) == 2
    assert stack.calls == [] and not (root / br.OUT_ROOT).exists()


def test_the_manifests_build_is_the_stacks(root, monkeypatch, capsys):
    # review M5: the stacks run the baselines; their image and build are the record, and they must be one
    stack = _stubbed(monkeypatch, stacks=("mm-stack-1-stack-1", "mm-stack-2-stack-1"))
    assert br.main(["run", "b3", "--seeds", "1", "--out-root", "runs"]) == 0
    assert set(stack.asked) == {"mm-stack-1-stack-1"}
    monkeypatch.setattr(br, "stack_images", lambda names: dict(zip(names, ("sha256:f0", "sha256:aa"))))
    before = len(stack.calls)
    assert br.main(["run", "b4", "--seeds", "1", "--out-root", "runs"]) == 2
    assert len(stack.calls) == before and "image" in capsys.readouterr().err


def test_a_stack_another_runner_uses_is_left_out(root, monkeypatch, capsys):
    # review I3: a run starts by stopping the stack's processes; two runners on one stack spoil each other's runs
    import fcntl
    stack = _stubbed(monkeypatch, stacks=("mm-stack-1-stack-1", "mm-stack-2-stack-1"))
    (root / "experiment_runs").mkdir()
    with open(br.stack_lock("mm-stack-1-stack-1"), "w") as held:
        fcntl.flock(held, fcntl.LOCK_EX)
        assert br.main(["run", "b3", "--seeds", "1", "--out-root", "runs"]) == 0
        assert stack.by("mm-stack-1-stack-1") == [] and len(stack.by("mm-stack-2-stack-1")) == 3
        assert manifest.read(root / "runs/final/b3")["jobs"] == 1  # the stacks this runner has
        assert "mm-stack-1-stack-1" in capsys.readouterr().out
        with open(br.stack_lock("mm-stack-2-stack-1"), "w") as other:
            fcntl.flock(other, fcntl.LOCK_EX)
            assert br.main(["run", "b4", "--seeds", "1", "--out-root", "runs"]) == 2
            assert "no free stack" in capsys.readouterr().err
    assert br.main(["run", "b4", "--seeds", "1", "--out-root", "runs2"]) == 0  # the locks are let go of with the run


def test_runs_no_stack_made_fail_the_runner(root, monkeypatch, capsys):
    # review C2, M3: every stack left out: the runs stay to be made, and the runner says so
    stack = _stubbed(monkeypatch, dead={"mm-stack-1-stack-1"})
    assert br.main(["run", "b3", "--seeds", "1", "--out-root", "runs"]) == 1
    assert len(stack.calls) == 1 and "3 runs not made" in capsys.readouterr().out
    assert attempt_dirs(root / "runs/final/b3") == []


def test_an_interrupt_ends_the_runner_with_130(root, monkeypatch, capsys):
    stack = _stubbed(monkeypatch)
    stack.script = [INTERRUPT]
    assert br.main(["run", "b3", "b4", "--seeds", "1", "--out-root", "runs"]) == 130
    assert len(stack.calls) == 1 and not (root / "runs/final/b4").exists()  # the next run set is not begun
    assert "interrupted" in capsys.readouterr().out


def test_sigterm_stops_the_children_as_ctrl_c_does(monkeypatch):
    # review C1: a killed runner must not leave its children on the stacks
    import signal
    sent = []

    class Child:
        def send_signal(self, number):
            sent.append(number)

    monkeypatch.setattr(br, "CHILDREN", {Child(), Child()})
    monkeypatch.setattr(br, "STOP", threading.Event())
    with pytest.raises(KeyboardInterrupt):
        br.terminate(signal.SIGTERM, None)
    assert sent == [signal.SIGINT, signal.SIGINT] and br.STOP.is_set()


def test_a_killed_runner_stops_its_runs_and_keeps_no_attempt(root, monkeypatch, capsys):
    # review C1, end to end: a real child (a script that only sleeps, in the scenario runner's place) and a real
    # SIGTERM to the runner: the child is stopped, nothing is kept of its run, the runner ends with 130
    import os
    import signal
    import time
    _stubbed(monkeypatch)
    monkeypatch.setattr(br, "EXECUTE", br._execute)
    (root / "tools").mkdir()
    (root / "tools/run_nav_scenario.py").write_text("import time\ntime.sleep(60)\n")
    before = signal.getsignal(signal.SIGTERM)
    timer = threading.Timer(1.0, os.kill, (os.getpid(), signal.SIGTERM))
    timer.start()
    started = time.monotonic()
    try:
        assert br.main(["run", "b3", "--seeds", "1", "--out-root", "runs"]) == 130
    finally:
        timer.cancel()
        signal.signal(signal.SIGTERM, before)
    assert time.monotonic() - started < 20 and not br.CHILDREN
    assert attempt_dirs(root / "runs/final/b3") == [] and not list((root / "runs/final/b3").glob("*.log"))
    assert "interrupted" in capsys.readouterr().out


def test_the_record_counts_the_controllers_loop_rate_misses_of_the_runs_that_stand(root):
    # the whole-branch review's I4: a note for the caption (the load's trace), never the rule
    run_set_dir = root / "runs/b1"
    for index, (misses, late) in enumerate(((0, 0), (7, 0), (3, 0), (40, 900))):
        d = run_set_dir / f"v2_open_yard_nav-b1-s{index + 1}"
        d.mkdir(parents=True)
        (d / "summary.json").write_text(json.dumps(summary(late_steps=late, controller_log={"loop_rate_misses": misses})))
    note_ = br.record(run_set_dir)
    assert (note_["valid"], note_["loop_rate_misses"], note_["runs_with_loop_rate_misses"]) == (3, 10, 2)
    assert br.validity(summary(controller_log={"loop_rate_misses": 500})) is None


def test_the_baselines_take_the_host_alone(root, monkeypatch, capsys):
    # the whole-branch review's I4: the stacks' number is qualified without in-process runs beside them
    stack = _stubbed(monkeypatch)
    with manifest.host_lock(exclusive=False):  # an in-process run set runs
        assert br.main(["run", "b3", "--seeds", "1", "--out-root", "runs"]) == 2
    assert stack.calls == [] and "host" in capsys.readouterr().err
    assert br.main(["run", "b3", "--seeds", "1", "--out-root", "runs"]) == 0
    with pytest.raises(OSError):  # and while the baselines ran nobody else had it
        seen = []
        monkeypatch.setattr(br, "run_sets_on", lambda args, stacks: seen.append(manifest.host_lock(exclusive=False)))
        br.main(["run", "b3", "--seeds", "1", "--out-root", "runs"])
