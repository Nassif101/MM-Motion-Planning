"""Phase 6 Task 1: a run set's manifest (design 5.1) and the check that a directory holds one condition."""
import json

import pytest

import manifest

RUN_SET = {"name": "f2_25_4_perc", "stage": "s1", "method": "f2", "condition": "perceived", "cells": ["v2_open_yard_nav"],
           "seeds": 20, "variant": "ps4", "options": ["--mode", "realistic"],
           "medium_config": "docs/experiments/phase6/configs/medium_ps4.yaml", "b5_config": None, "timing": False}


@pytest.fixture
def quiet(monkeypatch):
    """No Docker and no git in these tests: the facts that need them are fixed here."""
    monkeypatch.setattr(manifest, "build_facts", lambda container=None: {
        "commit": "abc", "dirty": False, "image": "sha256:1", "build_type": "RelWithDebInfo", "binary_sha256": "b1"})
    monkeypatch.setattr(manifest, "host_facts", lambda: {"cpu": "test cpu", "cores": 8})


def test_write_records_the_run_set_the_checksums_and_the_host(tmp_path, quiet):
    manifest.write(tmp_path, RUN_SET, jobs=6, pinning=None)
    m = json.loads((tmp_path / "manifest.json").read_text())
    assert m["run_set"] == RUN_SET and m["jobs"] == 6 and m["pinning"] is None
    assert m["tag"] == "pipeline-frozen-2026-12-11" and m["host"] == {"cpu": "test cpu", "cores": 8}
    assert m["build"]["commit"] == "abc" and m["build"]["binary_sha256"] == "b1"
    assert set(m["sha256"]) == {"corpus", "medium", "b5", "medium_config"} and all(len(v) == 64 for v in m["sha256"].values())
    assert m["date"].endswith("Z")
    assert manifest.matches(tmp_path, RUN_SET) == []


def test_matches_reports_a_changed_config_checksum(tmp_path, quiet, monkeypatch):
    manifest.write(tmp_path, RUN_SET, jobs=6, pinning=None)
    real = manifest.checksums
    monkeypatch.setattr(manifest, "checksums", lambda run_set: dict(real(run_set), medium_config="0" * 64))
    assert manifest.matches(tmp_path, RUN_SET) == ["sha256.medium_config"]


def test_matches_reports_another_tag(tmp_path, quiet, monkeypatch):
    manifest.write(tmp_path, RUN_SET, jobs=6, pinning=None)
    monkeypatch.setattr(manifest, "TAG", "another-tag")
    assert manifest.matches(tmp_path, RUN_SET) == ["tag"]


def test_matches_reports_other_seeds_options_binary_and_host(tmp_path, quiet, monkeypatch):
    manifest.write(tmp_path, RUN_SET, jobs=6, pinning=None)
    assert manifest.matches(tmp_path, dict(RUN_SET, seeds=2)) == ["run_set.seeds"]
    assert manifest.matches(tmp_path, dict(RUN_SET, options=["--mode", "ideal"])) == ["run_set.options"]
    monkeypatch.setattr(manifest, "build_facts", lambda container=None: {
        "commit": "later", "dirty": False, "image": "sha256:1", "build_type": "RelWithDebInfo", "binary_sha256": "b2"})
    monkeypatch.setattr(manifest, "host_facts", lambda: {"cpu": "another cpu", "cores": 8})
    assert manifest.matches(tmp_path, RUN_SET) == ["build.binary_sha256", "host.cpu"]  # a later commit alone is no mismatch


def test_matches_reports_a_directory_without_manifest(tmp_path, quiet):
    assert manifest.matches(tmp_path, RUN_SET) == ["manifest.json"]


def test_write_refuses_to_replace_another_manifest(tmp_path, quiet):
    manifest.write(tmp_path, RUN_SET, jobs=6, pinning=None)
    manifest.write(tmp_path, RUN_SET, jobs=2, pinning=None)  # the same run set resumed: kept as it was
    assert json.loads((tmp_path / "manifest.json").read_text())["jobs"] == 6
    with pytest.raises(ValueError, match="run_set.seeds"):
        manifest.write(tmp_path, dict(RUN_SET, seeds=2), jobs=6, pinning=None)


def test_host_facts_have_every_key_on_this_host():
    facts = manifest.host_facts()
    assert set(facts) == {"cpu", "cores", "threads", "memory_gb", "os", "kernel", "machine", "docker", "wsl", "governor"}
    assert facts["cpu"] and facts["cores"] >= 1 and facts["threads"] >= facts["cores"] and facts["memory_gb"] > 0
    assert facts["os"] and facts["kernel"] and facts["machine"]
