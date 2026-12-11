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


class Stack:
    """Stands in for run_nav_scenario.py: each call writes the next scripted summary (None: no summary at all) into a
    new run directory under the --out-root it was given."""

    def __init__(self, script):
        self.script, self.calls, self.lock = list(script), [], threading.Lock()

    def __call__(self, command, **kwargs):
        with self.lock:
            self.calls.append(command)
            result = self.script.pop(0) if self.script else summary()
            n = len(self.calls)
        out = Path(command[command.index("--out-root") + 1])
        run_dir = br.ROOT / out / f"20261231T0000{n:02d}Z-{command[-1]}-plant"
        run_dir.mkdir(parents=True)
        if result is not None:
            (run_dir / "summary.json").write_text(json.dumps(result))

        class Done:
            returncode = 0
        return Done()


@pytest.fixture
def root(tmp_path, monkeypatch):
    monkeypatch.setattr(br, "ROOT", tmp_path)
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
                            "container_oom_kills_during_run", "host_woke_during_run"}


def test_a_stalled_run_is_invalid_and_rerun_with_the_same_seed(root):
    stack = Stack([summary(stalls=2), summary(reached=False, task={"status": "failed"})])
    br.run_queue([RUN], Path("runs/b1"), ["c1"], 1.0, execute=stack)
    assert len(stack.calls) == 2
    assert all(c[c.index("--seed") + 1] == "4" and c[-1] == "v2_open_yard_nav" for c in stack.calls)
    assert sorted(p.name for p in (root / "runs/b1").iterdir() if p.is_dir() and not p.name.startswith("_")) == [
        "v2_open_yard_nav-b1-s4", "v2_open_yard_nav-b1-s4-r1"]
    assert br.record(root / "runs/b1") == {"valid": 1, "invalid": {"stalled": 1}, "reruns": 1, "unresolved": 0}


def test_a_third_invalid_attempt_stays_and_no_fourth_is_made(root):
    stack = Stack([summary(stalls=1), None, summary(late_steps=5000), summary()])
    br.run_queue([RUN], Path("runs/b1"), ["c1"], 1.0, execute=stack)
    assert len(stack.calls) == 3
    assert br.record(root / "runs/b1") == {"valid": 0, "invalid": {"stalled": 1, "crashed": 1, "late": 1}, "reruns": 2,
                                           "unresolved": 1}
    br.run_queue([RUN], Path("runs/b1"), ["c1"], 1.0, execute=stack)  # a resumed run set does not try again
    assert len(stack.calls) == 3


def test_a_valid_failed_run_is_not_rerun(root):
    stack = Stack([summary(reached=False, plant_contacts=3, task={"status": "failed", "failed_step": 3})])
    br.run_queue([RUN], Path("runs/b1"), ["c1"], 1.0, execute=stack)
    br.run_queue([RUN], Path("runs/b1"), ["c1"], 1.0, execute=stack)
    assert len(stack.calls) == 1
    assert br.record(root / "runs/b1") == {"valid": 1, "invalid": {}, "reruns": 0, "unresolved": 0}


def test_every_attempt_directory_is_kept(root):
    stack = Stack([summary(stalls=1), summary()])
    br.run_queue([RUN], Path("runs/b1"), ["c1"], 1.0, execute=stack)
    first = json.loads((root / "runs/b1/v2_open_yard_nav-b1-s4/summary.json").read_text())
    second = json.loads((root / "runs/b1/v2_open_yard_nav-b1-s4-r1/summary.json").read_text())
    assert first["stalls"] == 1 and second["stalls"] == 0
    assert (root / "runs/b1/v2_open_yard_nav-b1-s4.log").is_file()


def test_two_stacks_never_get_the_same_run(root):
    runs = [dict(RUN, seed=seed, cell=cell) for seed in (1, 2, 3) for cell in ("v2_open_yard_nav", "v2_chicane_nav")]
    stack = Stack([])
    br.run_queue(runs, Path("runs/b1"), ["c1", "c2", "c3"], 1.0, execute=stack)
    seen = [(c[-1], c[c.index("--seed") + 1]) for c in stack.calls]
    assert len(seen) == 6 and len(set(seen)) == 6
    by_container = {c[c.index("--container") + 1] for c in stack.calls}
    assert by_container <= {"c1", "c2", "c3"}
    # a stack's scratch directory is its own: two stacks that start in the same second do not share a run directory
    assert all(c[c.index("--out-root") + 1].endswith(f"_stack_{c[c.index('--container') + 1]}") for c in stack.calls)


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
    assert br.main(["run", "f2_25_1_given", "--out-root", "runs"]) == 2
    assert br.main(["run", "b3", "--seeds", "1", "--out-root", "runs"]) == 0
    assert len(stack.calls) == 3
    kept = manifest.read(root / "runs/final/b3")
    assert kept["run_set"]["options"] == ["--real-time-factor", "1.0"] and kept["jobs"] == 1
    assert br.main(["run", "b3", "--seeds", "1", "--real-time-factor", "3", "--out-root", "runs"]) == 2
    assert "run_set.options" in capsys.readouterr().err


def _stubbed(monkeypatch, stacks=("mm-stack-1-stack-1",)):
    monkeypatch.setattr(manifest, "build_facts", lambda container=None: {"binary_sha256": "b", "build_type": "R"})
    monkeypatch.setattr(manifest, "host_facts", lambda: {"cpu": "c", "machine": "m"})
    monkeypatch.setattr(manifest, "checksums", lambda run_set: {"corpus": "x"})
    stack = Stack([])
    monkeypatch.setattr(br, "EXECUTE", stack)
    monkeypatch.setattr(br, "running_stacks", lambda: list(stacks))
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
