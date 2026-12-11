"""Phase 6 Task 2: the in-process runner (one condition per directory, the manifest first, timing runs alone)."""
import json
from pathlib import Path

import pytest

import manifest
import plant_campaign
import run_matrix
import run_sets


@pytest.fixture
def stub(monkeypatch, tmp_path):
    """No campaign, no Docker: the campaign tool's calls are recorded; its resume check is 'has a summary'."""
    monkeypatch.setattr(manifest, "build_facts", lambda container=None: {
        "commit": "abc", "dirty": False, "image": "i", "build_type": "RelWithDebInfo", "binary_sha256": "b1",
        "source_tree": "t1", "source_dirty": False})
    monkeypatch.setattr(manifest, "host_facts", lambda: {"cpu": "test cpu", "machine": "arm64", "os": "A", "wsl": None,
                                                         "governor": None})
    monkeypatch.setattr(plant_campaign, "pending",
                        lambda runs, out_dir, container=None: [r for r in runs if not (Path(out_dir) / r["name"] / "summary.json").is_file()])
    monkeypatch.setattr(manifest, "HOST_LOCK", tmp_path / ".host.lock")  # not this computer's
    calls = []

    class Process:
        code = 0

        def __init__(self, command, **kwargs):
            out = Path(command[command.index("--out") + 1])
            calls.append({"command": command, "manifest": (out / "manifest.json").is_file()
                          or (out.parent / "manifest.json").is_file()})

        def wait(self):
            return Process.code

    monkeypatch.setattr(run_sets.subprocess, "Popen", Process)
    return calls


def names_of(run_set_name, seeds, cells=None):
    run_set = dict(run_sets.run_set_of(run_set_name), seeds=seeds)
    if cells:
        run_set["cells"] = [c for c in run_set["cells"] if c in cells]
    return run_sets.expected_runs(run_set, run_sets.corpus())


def summary(run_dir, name, reached=True, exit_code=None, log=True):
    d = run_dir / name
    d.mkdir(parents=True, exist_ok=True)
    if reached is not None:
        (d / "summary.json").write_text(json.dumps({"reached": reached}))
    if exit_code is not None:
        (d / "exit.json").write_text(json.dumps({"code": exit_code}))
    if log:
        (d / "run.mmlog").write_bytes(b"")


def test_run_writes_the_manifest_before_the_first_run(stub, tmp_path):
    assert run_sets.main(["run", "f2_25_1_given", "--seeds", "2", "--jobs", "3", "--out-root", str(tmp_path)]) == 0
    run_dir = tmp_path / "s1" / "f2_25_1_given"
    assert stub and all(call["manifest"] for call in stub)
    kept = manifest.read(run_dir)
    assert kept["run_set"]["seeds"] == 2 and kept["jobs"] == 3 and kept["pinning"] is None
    expected = run_matrix.invocations(dict(run_sets.run_set_of("f2_25_1_given"), seeds=2), run_sets.corpus(), 3)
    assert [call["command"][2:-3] for call in stub] == expected
    assert all(call["command"][1].endswith("tools/plant/plant_campaign.py") for call in stub)
    assert all(call["command"][-3:] == ["--keep-dead", "--out", str(run_dir)] for call in stub)


def test_a_directory_with_another_manifest_is_refused(stub, tmp_path, capsys):
    assert run_sets.main(["run", "b5_perc", "--seeds", "2", "--out-root", str(tmp_path)]) == 0
    before = len(stub)
    assert run_sets.main(["run", "b5_perc", "--seeds", "3", "--out-root", str(tmp_path)]) == 2
    assert len(stub) == before and "run_set.seeds" in capsys.readouterr().err


def test_seeds_and_cells_are_refused_under_the_root_of_the_runs_of_record(stub, tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(run_sets, "OUT_ROOT", str(tmp_path / "record"))  # the default root, here a scratch one
    assert run_sets.main(["run", "b5_perc", "--seeds", "2"]) == 2
    assert run_sets.main(["run", "b5_perc", "--cells", "v2_open_yard_nav"]) == 2
    assert stub == [] and "--out-root" in capsys.readouterr().err


def test_a_finished_run_set_runs_nothing(stub, tmp_path, capsys):
    assert run_sets.main(["run", "f2_4joint_given", "--seeds", "1", "--out-root", str(tmp_path)]) == 0
    assert len(stub) == 1
    run_dir = tmp_path / "final" / "f2_4joint_given"
    for name in names_of("f2_4joint_given", 1):
        summary(run_dir, name)
    assert run_sets.main(["run", "f2_4joint_given", "--seeds", "1", "--out-root", str(tmp_path)]) == 0
    assert len(stub) == 1 and "finished (2 of 2 runs, 2 reached)" in capsys.readouterr().out


def test_a_directory_with_files_and_no_manifest_is_refused(stub, tmp_path, capsys):
    # Task 2 review I4: summaries of other runs in a fresh directory are not this run set's
    run_dir = tmp_path / "final" / "f2_4joint_given"
    summary(run_dir, "v2_open_yard_nav-b5-realistic-lattice-s1")
    assert run_sets.main(["run", "f2_4joint_given", "--seeds", "1", "--out-root", str(tmp_path)]) == 2
    assert stub == [] and "no manifest.json" in capsys.readouterr().err


def test_a_foreign_run_directory_stops_the_run_set(stub, tmp_path, capsys):
    assert run_sets.main(["run", "f2_4joint_given", "--seeds", "1", "--out-root", str(tmp_path)]) == 0
    run_dir = tmp_path / "final" / "f2_4joint_given"
    summary(run_dir, "tilt_beam_nav-f2-realistic-s1")  # the same cell without the variant's tag: another condition
    before = len(stub)
    assert run_sets.main(["run", "f2_4joint_given", "--seeds", "1", "--out-root", str(tmp_path)]) == 2
    assert len(stub) == before and "not this run set's" in capsys.readouterr().err
    assert run_sets.status_of(run_dir)["foreign"] == ["tilt_beam_nav-f2-realistic-s1"]
    assert run_sets.status_of(run_dir)["finished"] == 0


def test_a_dead_run_is_kept_and_not_run_again(stub, tmp_path, capsys):
    # Task 2 review I3: a crash is a result (not reached); the resume leaves it; an interrupted run is run again
    assert run_sets.main(["run", "f2_4joint_given", "--seeds", "2", "--out-root", str(tmp_path)]) == 0
    run_dir = tmp_path / "final" / "f2_4joint_given"
    names = sorted(names_of("f2_4joint_given", 2))
    summary(run_dir, names[0])
    summary(run_dir, names[1], reached=False)
    summary(run_dir, names[2], reached=None, exit_code=139)  # crashed
    summary(run_dir, names[3], reached=None, exit_code=139)
    before = len(stub)
    assert run_sets.main(["run", "f2_4joint_given", "--seeds", "2", "--out-root", str(tmp_path)]) == 0
    out = capsys.readouterr().out
    assert len(stub) == before and "finished (2 of 4 runs, 1 reached, 2 dead" in out and names[2] in out
    (run_dir / names[3] / "exit.json").write_text(json.dumps({"code": 130}))  # this one was interrupted
    assert run_sets.main(["run", "f2_4joint_given", "--seeds", "2", "--out-root", str(tmp_path)]) == 0
    assert len(stub) == before + 1
    assert run_sets.status_of(run_dir)["dead"] == [names[2]]


def test_a_run_that_never_started_is_run_again(stub, tmp_path):
    # the whole-branch review's C1: docker exec on a stopped container exits 1 and the binary opened no log
    assert run_sets.main(["run", "f2_4joint_given", "--seeds", "2", "--out-root", str(tmp_path)]) == 0
    run_dir = tmp_path / "final" / "f2_4joint_given"
    names = sorted(names_of("f2_4joint_given", 2))
    for name in names[:3]:
        summary(run_dir, name)
    summary(run_dir, names[3], reached=None, exit_code=1, log=False)
    before = len(stub)
    assert run_sets.main(["run", "f2_4joint_given", "--seeds", "2", "--out-root", str(tmp_path)]) == 0
    assert len(stub) == before + 1 and run_sets.status_of(run_dir)["dead"] == []


def test_a_timing_run_set_refuses_jobs_above_one_and_no_pin(stub, tmp_path, capsys):
    assert run_sets.main(["run", "t_b5_given", "--jobs", "2", "--pin", "2-7", "--out-root", str(tmp_path)]) == 2
    assert run_sets.main(["run", "t_b5_given", "--out-root", str(tmp_path)]) == 2
    assert stub == [] and "--pin" in capsys.readouterr().err
    assert run_sets.main(["run", "t_b5_given", "--pin", "2-7;x", "--out-root", str(tmp_path)]) == 2
    assert stub == [] and not (tmp_path / "timing" / "t_b5_given").exists()  # no manifest with a pin that is none
    assert run_sets.main(["run", "t_b5_given", "--pin", "2-7", "--out-root", str(tmp_path)]) == 0
    kept = manifest.read(tmp_path / "timing" / "t_b5_given")
    assert kept["jobs"] == 1 and kept["pinning"] == "2-7"
    runs = [call["command"] for call in stub]
    assert all(c[c.index("--jobs") + 1] == "1" and c[c.index("--pin") + 1] == "2-7" for c in runs)


def test_a_timing_run_set_is_not_resumed_under_another_pin(stub, tmp_path, capsys):
    # Task 2 review I1
    assert run_sets.main(["run", "t_b5_given", "--pin", "2-7", "--out-root", str(tmp_path)]) == 0
    before = len(stub)
    for pin in ("0-1", "none"):
        assert run_sets.main(["run", "t_b5_given", "--pin", pin, "--out-root", str(tmp_path)]) == 2
    assert len(stub) == before and "pinning" in capsys.readouterr().err


def test_a_timing_run_set_warms_up_first_and_again_when_resumed(stub, tmp_path):
    assert run_sets.main(["run", "t_b5_given", "--pin", "2-7", "--out-root", str(tmp_path)]) == 0
    run_dir = tmp_path / "timing" / "t_b5_given"
    first = stub[0]["command"]
    assert first[first.index("--out") + 1] == str(run_dir / "_warmup")
    assert first[first.index("--cells") + 1] == "v2_open_yard_nav" and first[first.index("--seeds") + 1] == "1"
    assert all("_warmup" not in call["command"][-1] for call in stub[1:])
    summary(run_dir / "_warmup", "v2_open_yard_nav-b5-realistic-lattice-s1")  # the first start's warm-up, done
    before = len(stub)
    assert run_sets.main(["run", "t_b5_given", "--pin", "2-7", "--out-root", str(tmp_path)]) == 0
    assert stub[before]["command"][-1] == str(run_dir / "_warmup")
    assert not (run_dir / "_warmup").exists()  # removed before the call, so the campaign tool runs it again


def test_no_timed_run_starts_after_a_failed_warm_up(stub, tmp_path, monkeypatch):
    monkeypatch.setattr(run_sets.subprocess.Popen, "code", 1)
    assert run_sets.main(["run", "t_b5_given", "--pin", "2-7", "--out-root", str(tmp_path)]) == 1
    assert len(stub) == 1


def test_pin_none_is_recorded_as_unpinned_and_passes_no_pin(stub, tmp_path):
    assert run_sets.main(["run", "t_b5_given", "--pin", "none", "--out-root", str(tmp_path)]) == 0
    assert manifest.read(tmp_path / "timing" / "t_b5_given")["pinning"] == "none"
    assert all("--pin" not in call["command"] for call in stub)


def test_the_cells_option_restricts_a_run_set_and_is_recorded(stub, tmp_path, capsys):
    cells = "v2_open_yard_nav,e3_gap_straight_1,tilt_beam_nav"
    assert run_sets.main(["run", "a12_nopolicy", "a14_notilt", "--seeds", "1", "--cells", cells, "--out-root", str(tmp_path)]) == 0
    assert manifest.read(tmp_path / "abl" / "a12_nopolicy")["run_set"]["cells"] == ["v2_open_yard_nav"]
    assert manifest.read(tmp_path / "abl" / "a14_notilt")["run_set"]["cells"] == ["v2_open_yard_nav", "e3_gap_straight_1", "tilt_beam_nav"]
    assert run_sets.main(["run", "f2_4joint_perc", "--cells", "v2_open_yard_nav", "--out-root", str(tmp_path)]) == 0
    assert "f2_4joint_perc: none of its cells" in capsys.readouterr().out


def test_a_baseline_run_set_and_an_unknown_name_are_refused(stub, tmp_path, capsys):
    assert run_sets.main(["run", "b1", "--out-root", str(tmp_path)]) == 2
    assert "baseline_runner.py" in capsys.readouterr().err
    assert run_sets.main(["run", "nothing_of_that_name", "--out-root", str(tmp_path)]) == 2
    assert stub == []


def test_a_failed_campaign_call_is_reported_and_the_next_run_set_still_runs(stub, tmp_path, monkeypatch):
    monkeypatch.setattr(run_sets.subprocess.Popen, "code", 1)
    assert run_sets.main(["run", "f2_4joint_given", "f2_4joint_perc", "--seeds", "1", "--out-root", str(tmp_path)]) == 1
    assert len(stub) == 2


def test_a_second_runner_on_the_same_run_set_is_refused(stub, tmp_path, capsys):
    import fcntl
    assert run_sets.main(["run", "f2_4joint_given", "--seeds", "1", "--out-root", str(tmp_path)]) == 0
    before = len(stub)
    with open(tmp_path / "final" / "f2_4joint_given" / ".lock", "w") as held:
        fcntl.flock(held, fcntl.LOCK_EX)
        assert run_sets.main(["run", "f2_4joint_given", "--seeds", "1", "--out-root", str(tmp_path)]) == 2
    assert len(stub) == before and "another runner" in capsys.readouterr().err


def test_status_counts_a_run_directory_without_summary_as_not_reached(stub, tmp_path, capsys):
    assert run_sets.main(["run", "f2_4joint_given", "--seeds", "2", "--out-root", str(tmp_path)]) == 0
    run_dir = tmp_path / "final" / "f2_4joint_given"
    summary(run_dir, "tilt_beam_nav-f2-realistic-j4-s1", reached=True)
    summary(run_dir, "tilt_gap_nav-f2-realistic-j4-s1", reached=False)
    summary(run_dir, "tilt_gap_nav-f2-realistic-j4-s2", reached=None)  # started, no summary: running or dead
    summary(run_dir / "_warmup", "tilt_beam_nav-f2-realistic-j4-s1")   # a warm-up's run is no run of the set
    status = run_sets.status_of(run_dir)
    assert status["expected"] == 4 and status["finished"] == 2 and status["reached"] == 1
    assert status["cells"]["tilt_beam_nav"] == {"finished": 1, "reached": 1, "no_summary": 0}
    assert status["cells"]["tilt_gap_nav"] == {"finished": 1, "reached": 0, "no_summary": 1}
    assert status["foreign"] == [] and status["dead"] == []
    assert run_sets.main(["status", "--stage", "final", "--out-root", str(tmp_path)]) == 0
    out = capsys.readouterr().out
    assert "f2_4joint_given" in out and "2 of 4" in out and "tilt_gap_nav" in out and "_warmup" not in out


def test_the_runner_stops_when_the_container_is_gone(stub, tmp_path, monkeypatch, capsys):
    # the whole-branch review's C1: the campaign tool ends with 3 when its container does not run; no further call,
    # no further run set
    assert run_sets.main(["run", "f2_4joint_given", "--seeds", "2", "--out-root", str(tmp_path)]) == 0
    before = len(stub)
    monkeypatch.setattr(run_sets.subprocess.Popen, "code", 3)
    assert run_sets.main(["run", "f2_4joint_perc", "b5_given", "--seeds", "2", "--out-root", str(tmp_path)]) == 3
    assert len(stub) == before + 1 and "does not run" in capsys.readouterr().err
    assert not (tmp_path / "final" / "b5_given").exists()


def test_a_timing_run_set_takes_the_host_alone_and_the_others_share_it(stub, tmp_path, capsys):
    # the whole-branch review's M3 and I4: "nothing else running" is a lock, not the printed load average
    with manifest.host_lock(exclusive=False):  # another in-process run set runs
        assert run_sets.main(["run", "f2_4joint_given", "--seeds", "1", "--out-root", str(tmp_path)]) == 0
        before = len(stub)
        assert run_sets.main(["run", "t_b5_given", "--pin", "2-7", "--seeds", "1", "--out-root", str(tmp_path)]) == 2
        assert len(stub) == before and "host" in capsys.readouterr().err
    with manifest.host_lock(exclusive=True):  # a timing run set or the baselines run
        assert run_sets.main(["run", "f2_4joint_perc", "--seeds", "1", "--out-root", str(tmp_path)]) == 2
        assert len(stub) == before and "host" in capsys.readouterr().err
    assert run_sets.main(["run", "t_b5_given", "--pin", "2-7", "--seeds", "1", "--out-root", str(tmp_path)]) == 0
