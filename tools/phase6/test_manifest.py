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
        "commit": "abc", "dirty": False, "image": "sha256:1", "build_type": "RelWithDebInfo", "binary_sha256": "b1",
        "source_tree": "t1", "source_dirty": False})
    monkeypatch.setattr(manifest, "host_facts", lambda: {"cpu": "test cpu", "cores": 8, "os": "Linux A", "wsl": None,
                                                         "governor": "performance"})


def test_write_records_the_run_set_the_checksums_and_the_host(tmp_path, quiet):
    manifest.write(tmp_path, RUN_SET, jobs=6, pinning=None)
    m = json.loads((tmp_path / "manifest.json").read_text())
    assert m["run_set"] == RUN_SET and m["jobs"] == 6 and m["pinning"] is None
    assert m["tag"] == "pipeline-frozen-2026-12-11" and m["host"]["cpu"] == "test cpu"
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
        "commit": "later", "dirty": False, "image": "sha256:1", "build_type": "RelWithDebInfo", "binary_sha256": "b1",
        "source_tree": "t1", "source_dirty": False})
    assert manifest.matches(tmp_path, RUN_SET) == []  # a later commit that leaves the sources and the binary: no mismatch
    monkeypatch.setattr(manifest, "build_facts", lambda container=None: {
        "commit": "later", "dirty": False, "image": "sha256:1", "build_type": "RelWithDebInfo", "binary_sha256": "b2",
        "source_tree": "t2", "source_dirty": True})
    monkeypatch.setattr(manifest, "host_facts", lambda: {"cpu": "another cpu", "cores": 8, "os": "Windows boot",
                                                         "wsl": "5.15-microsoft", "governor": "powersave"})
    assert manifest.matches(tmp_path, RUN_SET) == ["build.binary_sha256", "build.source_tree", "build.source_dirty",
                                                   "host.cpu", "host.os", "host.wsl"]  # the governor: timing run sets only


def test_a_timing_run_set_keeps_its_pinning_jobs_and_governor(tmp_path, quiet, monkeypatch):
    timed = dict(RUN_SET, name="t_f2_25_4_perc", stage="timing", timing=True)
    manifest.write(tmp_path, timed, jobs=1, pinning="2-7")
    manifest.write(tmp_path, timed, jobs=1, pinning="2-7")
    for jobs, pinning, field in ((1, "0-1", "pinning"), (1, "none", "pinning"), (1, None, "pinning"), (2, "2-7", "jobs")):
        with pytest.raises(ValueError, match=field):
            manifest.write(tmp_path, timed, jobs=jobs, pinning=pinning)
    monkeypatch.setattr(manifest, "host_facts", lambda: {"cpu": "test cpu", "cores": 8, "os": "Linux A", "wsl": None,
                                                         "governor": "powersave"})
    assert manifest.matches(tmp_path, timed, jobs=1, pinning="2-7") == ["host.governor"]


def test_a_baseline_run_set_keeps_its_number_of_stacks(tmp_path, quiet):
    ros = dict(RUN_SET, name="b1", stage="final", method="b1", condition="ros", medium_config=None, variant=None)
    manifest.write(tmp_path, ros, jobs=4, pinning=None)
    with pytest.raises(ValueError, match="jobs"):
        manifest.write(tmp_path, ros, jobs=6, pinning=None)


def test_write_refuses_a_directory_with_files_and_no_manifest(tmp_path, quiet):
    (tmp_path / "v2_open_yard_nav-b5-realistic-s1").mkdir()
    with pytest.raises(ValueError, match="no manifest.json"):
        manifest.write(tmp_path, RUN_SET, jobs=6, pinning=None)


def test_write_refuses_without_the_binarys_checksum(tmp_path, quiet, monkeypatch):
    monkeypatch.setattr(manifest, "build_facts", lambda container=None: {"commit": "abc", "binary_sha256": None})
    with pytest.raises(ValueError, match="binary"):
        manifest.write(tmp_path / "new", RUN_SET, jobs=6, pinning=None)
    assert not (tmp_path / "new").exists()


def test_a_resume_without_the_binary_says_so(tmp_path, quiet, monkeypatch):
    # the whole-branch review's M12: with the container down a resume is no "other run set"
    manifest.write(tmp_path, RUN_SET, jobs=6, pinning=None)
    monkeypatch.setattr(manifest, "build_facts", lambda container=None: {"commit": "abc", "binary_sha256": None})
    with pytest.raises(ValueError, match="binary cannot be read") as error:
        manifest.write(tmp_path, RUN_SET, jobs=6, pinning=None)
    assert "another run set" not in str(error.value)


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
    assert set(facts) == {"cpu", "cores", "threads", "memory_gb", "os", "kernel", "machine", "docker", "wsl", "governor",
                          "epp", "boost"}
    assert facts["cpu"] and facts["cores"] >= 1 and facts["threads"] >= facts["cores"] and facts["memory_gb"] > 0
    assert facts["os"] and facts["kernel"] and facts["machine"]
