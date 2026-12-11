"""Tests of check_reference_logs.py (perception plan Task 0: docs/superpowers/plans/2026-12-01-perception.md)."""
import check_reference_logs as crl


def test_compare_flags_only_changed_runs():
    reference = {"runs": {"a": {"fingerprint": "x"}, "b": {"fingerprint": "y"}}}
    assert crl.compare(reference, {"a": "x", "b": "z"}) == ["b"]


def test_missing_run_is_a_diff():
    reference = {"runs": {"a": {"fingerprint": "x"}, "b": {"fingerprint": "y"}}}
    assert crl.compare(reference, {"a": "x"}) == ["b"]


def test_equal_runs_give_no_diff():
    reference = {"runs": {"a": {"fingerprint": "x"}}}
    assert crl.compare(reference, {"a": "x"}) == []


def test_the_default_reference_is_the_frozen_pipelines():
    # the freeze of 2026-12-11: phase 5B's three runs with their fingerprints, and one run per tilted cell
    import json
    from pathlib import Path
    root = Path(__file__).resolve().parents[2]
    frozen = json.loads((root / crl.REFERENCE).read_text())["runs"]
    before = json.loads((root / "docs/experiments/phase5b/reference_logs.json").read_text())["runs"]
    assert {name: frozen.get(name) for name in before} == before
    tilted = [run["args"][run["args"].index("--scenario") + 1] for name, run in frozen.items() if name not in before]
    assert sorted(tilted) == ["tilt_beam_nav", "tilt_gap_nav"]


def test_write_takes_the_runs_and_arguments_and_this_hosts_fingerprints(tmp_path, monkeypatch):
    # Phase 6 Task 3: another host writes its own reference file from the frozen one's runs (design 5.2)
    import json
    reference = {"description": "the frozen pipeline's", "runs": {"a": {"args": ["--seed", "1"], "fingerprint": "mac-a"},
                                                                  "b": {"args": ["--seed", "2"], "fingerprint": "mac-b"}}}
    calls = []
    monkeypatch.setattr(crl, "rerun", lambda ref, out, container: calls.append(out.name) or {"a": "pc-a", "b": "pc-b"})
    target = tmp_path / "reference_logs_pc.json"
    assert crl.write_reference(reference, tmp_path / "out", "c1", target, host={"cpu": "Test CPU"}) == []
    assert calls == ["w1", "w2"]  # each run twice
    written = json.loads(target.read_text())
    assert written["runs"] == {"a": {"args": ["--seed", "1"], "fingerprint": "pc-a"},
                               "b": {"args": ["--seed", "2"], "fingerprint": "pc-b"}}
    assert written["host"] == {"cpu": "Test CPU"} and "Test CPU" in written["description"]
    assert crl.compare(written, {"a": "pc-a", "b": "pc-b"}) == []


def test_write_refuses_a_run_whose_two_repeats_differ(tmp_path, monkeypatch):
    reference = {"runs": {"a": {"args": [], "fingerprint": "x"}, "b": {"args": [], "fingerprint": "y"}}}
    answers = iter([{"a": "1", "b": "2"}, {"a": "1", "b": "3"}])
    monkeypatch.setattr(crl, "rerun", lambda ref, out, container: next(answers))
    target = tmp_path / "reference.json"
    assert crl.write_reference(reference, tmp_path / "out", "c1", target, host={}) == ["b"]
    assert not target.exists()


def test_write_refuses_a_run_that_failed(tmp_path, monkeypatch):
    reference = {"runs": {"a": {"args": [], "fingerprint": "x"}, "b": {"args": [], "fingerprint": "y"}}}
    monkeypatch.setattr(crl, "rerun", lambda ref, out, container: {"a": "1"})  # b has no log
    target = tmp_path / "reference.json"
    assert crl.write_reference(reference, tmp_path / "out", "c1", target, host={}) == ["b"]
    assert not target.exists()


def test_write_records_the_build_that_made_the_fingerprints(tmp_path, monkeypatch):
    # Task 3 review M7: the file shows which binary wrote it
    import json
    reference = {"runs": {"a": {"args": [], "fingerprint": "mac-a"}}}
    monkeypatch.setattr(crl, "rerun", lambda ref, out, container: {"a": "pc-a"})
    target = tmp_path / "reference_logs_pc.json"
    assert crl.write_reference(reference, tmp_path / "out", "c1", target, host={}, build={"binary_sha256": "b1"}) == []
    assert json.loads(target.read_text())["build"] == {"binary_sha256": "b1"}


def test_write_never_replaces_a_file(tmp_path, monkeypatch, capsys):
    from pathlib import Path
    calls = []
    monkeypatch.setattr(crl, "rerun", lambda ref, out, container: calls.append(out) or {})
    existing = tmp_path / "kept.json"
    existing.write_text("{}")
    frozen = Path(__file__).resolve().parents[2] / crl.REFERENCE
    before = frozen.read_text()
    for target in (existing, frozen):
        assert crl.main(["--write", str(target), "--out", str(tmp_path / "out")]) == 2
    assert calls == [] and existing.read_text() == "{}" and frozen.read_text() == before
    assert "exists" in capsys.readouterr().err
