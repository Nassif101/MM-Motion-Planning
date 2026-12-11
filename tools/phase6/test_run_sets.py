"""Phase 6 Task 2: the in-process runner (one condition per directory, the manifest first, timing runs alone)."""
import json
from pathlib import Path

import pytest

import manifest
import run_matrix
import run_sets


@pytest.fixture
def stub(monkeypatch, tmp_path):
    """No campaign, no Docker: the campaign tool's calls are recorded, and each call can leave summaries behind."""
    monkeypatch.setattr(manifest, "build_facts", lambda container=None: {
        "commit": "abc", "dirty": False, "image": "i", "build_type": "RelWithDebInfo", "binary_sha256": "b1"})
    monkeypatch.setattr(manifest, "host_facts", lambda: {"cpu": "test cpu", "machine": "arm64"})
    calls = []

    class Done:
        returncode = 0

    def fake(command, **kwargs):
        out = Path(command[command.index("--out") + 1])
        calls.append({"command": command, "manifest": (out / "manifest.json").is_file()
                      or (out.parent / "manifest.json").is_file()})
        return Done()

    monkeypatch.setattr(run_sets.subprocess, "run", fake)
    return calls


def summary(run_dir, cell, seed, reached=True, kind="f2"):
    d = run_dir / f"{cell}-{kind}-realistic-s{seed}"
    d.mkdir(parents=True)
    (d / "summary.json").write_text(json.dumps({"cell": cell, "seed": seed, "reached": reached, "kind": kind}))


def test_run_writes_the_manifest_before_the_first_run(stub, tmp_path):
    assert run_sets.main(["run", "f2_25_1_given", "--seeds", "2", "--jobs", "3", "--out-root", str(tmp_path)]) == 0
    run_dir = tmp_path / "s1" / "f2_25_1_given"
    assert stub and all(call["manifest"] for call in stub)
    kept = manifest.read(run_dir)
    assert kept["run_set"]["seeds"] == 2 and kept["jobs"] == 3 and kept["pinning"] is None
    expected = run_matrix.invocations(dict(run_sets.run_set_of("f2_25_1_given"), seeds=2), run_sets.corpus(), 3)
    assert [call["command"][2:-2] for call in stub] == expected
    assert all(call["command"][1].endswith("tools/plant/plant_campaign.py") for call in stub)
    assert all(call["command"][-2:] == ["--out", str(run_dir)] for call in stub)


def test_a_directory_with_another_manifest_is_refused(stub, tmp_path, capsys):
    assert run_sets.main(["run", "b5_perc", "--seeds", "2", "--out-root", str(tmp_path)]) == 0
    before = len(stub)
    assert run_sets.main(["run", "b5_perc", "--seeds", "3", "--out-root", str(tmp_path)]) == 2
    assert len(stub) == before and "run_set.seeds" in capsys.readouterr().err


def test_a_finished_run_set_runs_nothing(stub, tmp_path, capsys):
    run_dir = tmp_path / "final" / "f2_4joint_given"
    for cell in ("tilt_beam_nav", "tilt_gap_nav"):
        summary(run_dir, cell, 1)
    assert run_sets.main(["run", "f2_4joint_given", "--seeds", "1", "--out-root", str(tmp_path)]) == 0
    assert stub == [] and "finished" in capsys.readouterr().out
    assert manifest.read(run_dir)["run_set"]["seeds"] == 1  # the directory still gets its manifest


def test_a_timing_run_set_refuses_jobs_above_one_and_no_pin(stub, tmp_path, capsys):
    assert run_sets.main(["run", "t_b5_given", "--jobs", "2", "--pin", "2-7", "--out-root", str(tmp_path)]) == 2
    assert run_sets.main(["run", "t_b5_given", "--out-root", str(tmp_path)]) == 2
    assert stub == [] and "--pin" in capsys.readouterr().err
    assert run_sets.main(["run", "t_b5_given", "--pin", "2-7", "--out-root", str(tmp_path)]) == 0
    kept = manifest.read(tmp_path / "timing" / "t_b5_given")
    assert kept["jobs"] == 1 and kept["pinning"] == "2-7"
    runs = [call["command"] for call in stub]
    assert all(c[c.index("--jobs") + 1] == "1" and c[c.index("--pin") + 1] == "2-7" for c in runs)


def test_a_timing_run_set_warms_up_first(stub, tmp_path):
    assert run_sets.main(["run", "t_b5_given", "--pin", "2-7", "--out-root", str(tmp_path)]) == 0
    first = stub[0]["command"]
    assert first[first.index("--out") + 1] == str(tmp_path / "timing" / "t_b5_given" / "_warmup")
    assert first[first.index("--cells") + 1] == "v2_open_yard_nav" and first[first.index("--seeds") + 1] == "1"
    assert all("_warmup" not in call["command"][-1] for call in stub[1:])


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
    class Failed:
        returncode = 1
    real = run_sets.subprocess.run
    monkeypatch.setattr(run_sets.subprocess, "run", lambda command, **kw: (real(command, **kw), Failed())[1])
    assert run_sets.main(["run", "f2_4joint_given", "f2_4joint_perc", "--seeds", "1", "--out-root", str(tmp_path)]) == 1
    assert len(stub) == 2


def test_status_counts_a_run_directory_without_summary_as_not_reached(stub, tmp_path, capsys):
    assert run_sets.main(["run", "f2_4joint_given", "--seeds", "2", "--out-root", str(tmp_path)]) == 0
    run_dir = tmp_path / "final" / "f2_4joint_given"
    summary(run_dir, "tilt_beam_nav", 1, reached=True)
    summary(run_dir, "tilt_gap_nav", 1, reached=False)
    (run_dir / "tilt_gap_nav-f2-realistic-j4-s2").mkdir()  # started, no summary: running or dead
    (run_dir / "_warmup").mkdir()
    status = run_sets.status_of(run_dir)
    assert status["expected"] == 4 and status["finished"] == 2 and status["reached"] == 1
    assert status["cells"]["tilt_beam_nav"] == {"finished": 1, "reached": 1, "no_summary": 0}
    assert status["cells"]["tilt_gap_nav"] == {"finished": 1, "reached": 0, "no_summary": 1}
    assert run_sets.main(["status", "--stage", "final", "--out-root", str(tmp_path)]) == 0
    out = capsys.readouterr().out
    assert "f2_4joint_given" in out and "2 of 4" in out and "tilt_gap_nav" in out
