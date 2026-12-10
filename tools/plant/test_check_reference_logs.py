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
