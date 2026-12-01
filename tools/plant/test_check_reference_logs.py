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
