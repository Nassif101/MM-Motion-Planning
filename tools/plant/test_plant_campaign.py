"""Tests of the parallel plant campaign runner's pure parts (MuJoCo plant plan Task 8)."""
import json
import shutil

import pytest

import plant_campaign as pc


def corpus(tmp_path):
    path = tmp_path / "corpus.json"
    path.write_text(json.dumps({"cells": [{"cell": "a", "scenario": "v2_a", "bag": "runs/a/bag"},
                                          {"cell": "b", "scenario": "v2_b", "bag": None}]}))
    return path


# the effective B5 a summary records since the final review (C1): the installed config and the default model, as a
# stand-in container install tree reports them
EFFECTIVE = {"b5_config_sha256": "cfg", "tracking_model": pc.INSTALLED_TRACKING_MODEL, "tracking_model_sha256": "model",
             "plant_substep_contacts": 0}


@pytest.fixture
def installed(monkeypatch):
    files = {pc.INSTALLED_B5_CONFIG: "cfg", pc.INSTALLED_TRACKING_MODEL: "model"}
    monkeypatch.setattr(pc, "installed_sha256", lambda path, container=None: files.get(path, ""))
    return files


def test_runs_cover_cells_and_seeds(tmp_path):
    runs = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=3, mode="ideal", kinds=("f2", "b5"))
    assert len(runs) == 2 * 3 * 2
    assert len({r["name"] for r in runs}) == len(runs)  # one directory each
    assert {r["seed"] for r in runs} == {1, 2, 3}
    synthetic = next(r for r in runs if r["cell"] == "b")
    assert "--bag" not in synthetic["args"]


def test_command_runs_in_the_container(tmp_path):
    run = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=1, mode="realistic", kinds=("b5",))[0]
    cmd = pc.command(run, "out/x", container="c1")
    assert cmd[:3] == ["docker", "exec", "c1"]
    joined = " ".join(cmd)
    assert "plant_campaign" in joined and "--mode realistic" in joined and "--b5-only" in joined
    assert pc.command(run, "out/x", container="")[0].endswith("plant_campaign")  # already inside


def test_table_has_plant_fields():
    record = {"cell": "a", "seed": 2, "kind": "f2", "plant_profile": "mujoco-ideal", "reached": True, "end_status": "goal_reached",
              "time_s": 30.5, "min_clearance_m": 0.06, "plant_min_clearance_m": 0.055, "plant_contacts": 0,
              "following_cycles": 900, "b5_cycles": 1000, "real_time_factor": 12.3}
    text = pc.table([record])
    for column in ("Plant min clearance", "Contacts", "RTF", "Seed"):
        assert column in text
    assert "mujoco-ideal" in text and "0.055" in text


def test_ensemble_table_rates_per_cell():
    records = [{"cell": "a", "kind": "f2", "reached": r, "time_s": 10.0 + i, "plant_profile": "mujoco-ideal"}
               for i, r in enumerate([True, True, False, True])]
    text = pc.ensemble_table(records)
    assert "| a | f2 | recorded | 4 | 3/4 (75 %) |" in text  # a summary without `routes` is a recorded-route run


def test_tables_keep_the_route_conditions_apart():
    """Spec 2 Task 13: generated (lattice) and recorded-route runs of one cell are separate conditions, labelled by
    the summary's `routes`, never pooled into one ensemble."""
    base = {"cell": "a", "kind": "f2", "seed": 1, "time_s": 10.0, "end_status": "goal_reached"}
    records = [{**base, "routes": "recorded", "reached": True}, {**base, "routes": "recorded", "reached": True},
               {**base, "routes": "lattice", "reached": False}]
    text = pc.ensemble_table(records)
    assert "| a | f2 | lattice | 1 | 0/1 (0 %) |" in text
    assert "| a | f2 | recorded | 2 | 2/2 (100 %) |" in text
    rows = pc.table(records).splitlines()
    assert "Routes" in rows[0]
    assert "| a | f2 | lattice | 1 |" in rows[-1]


def test_table_names_a_timeout():
    record = {"cell": "a", "seed": 1, "reached": False, "end_status": "ok", "timed_out": True, "time_s": 120.0}
    assert "no (timeout)" in pc.table([record])


def test_runs_take_a_profile_variant(tmp_path):
    # the grip ensemble (CP3b): the same cells on a profile variant, its tag in the run names
    runs = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=2, mode="realistic", kinds=("f2",),
                      profile="experiment_runs/x/profile_mu0.4.yaml", tag="mu0.4")
    assert all(r["args"][r["args"].index("--profile") + 1] == "experiment_runs/x/profile_mu0.4.yaml" for r in runs)
    assert all(r["name"].endswith(("mu0.4-s1", "mu0.4-s2")) and r["variant"] == "mu0.4" for r in runs)


def test_finished_runs_are_skipped(tmp_path, installed):
    # a campaign of hours restarts where it stopped: a run with a summary is done
    runs = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=2, mode="ideal", kinds=("f2",))
    done = tmp_path / "out" / runs[0]["name"]
    done.mkdir(parents=True)
    (done / "summary.json").write_text(json.dumps({"args": runs[0]["args"], **EFFECTIVE}))  # done with these arguments
    (tmp_path / "out" / runs[1]["name"]).mkdir()  # started, no summary: runs again
    left = pc.pending(runs, tmp_path / "out")
    assert [r["name"] for r in left] == [r["name"] for r in runs[1:]]


def test_resume_redoes_a_run_without_the_substep_contact_count(tmp_path, installed):
    # perception plan Task 6b (run-evidence review M-1): a summary from before the substep count cannot show a contact
    # between the 50 Hz samples, so a resume redoes the run (perception_stats' gate fails such a corpus)
    runs = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=1, mode="ideal", kinds=("f2",))
    old = {k: v for k, v in EFFECTIVE.items() if k != "plant_substep_contacts"}
    for r, summary in zip(runs, (old, EFFECTIVE)):
        d = tmp_path / "out" / r["name"]
        d.mkdir(parents=True)
        (d / "summary.json").write_text(json.dumps({"args": r["args"], **summary}))
    assert [r["name"] for r in pc.pending(runs, tmp_path / "out")] == [runs[0]["name"]]


def test_contact_counts_the_samples_and_the_substeps():
    assert not pc.contact({"plant_contacts": 0, "plant_substep_contacts": 0})
    assert pc.contact({"plant_contacts": 0, "plant_substep_contacts": 3})  # between two samples
    assert pc.contact({"plant_contacts": 2})  # a summary from before the substep count
    assert not pc.contact({})


def test_table_names_a_stall():
    record = {"cell": "a", "seed": 1, "reached": False, "end_status": "holding", "timed_out": False, "stalled": True,
              "time_s": 85.0}
    assert "no (stalled)" in pc.table([record])


def test_resume_reruns_a_run_with_another_configuration(tmp_path, installed):
    # a summary is done only for the arguments it ran with (another timeout, lidar, profile or bag: run again)
    runs = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=1, mode="ideal", kinds=("f2",))
    for r, args in zip(runs, (runs[0]["args"], runs[1]["args"] + ["--lidar"])):
        d = tmp_path / "out" / r["name"]
        d.mkdir(parents=True)
        (d / "summary.json").write_text(json.dumps({"args": args, **EFFECTIVE}))
    left = pc.pending(runs, tmp_path / "out")
    assert [r["name"] for r in left] == [runs[1]["name"]]


def test_command_quotes_its_arguments(tmp_path):
    import shlex
    run = {"name": "x", "args": ["--scenario", "v2_a", "--bag", "experiment_runs/a run/bag"]}
    inner = pc.command(run, "out/x", container="c1")[-1]
    words = shlex.split(inner.split("&& ")[-1])
    assert words[words.index("--bag") + 1] == "experiment_runs/a run/bag"


def test_command_takes_an_absolute_out(tmp_path):
    import pytest
    run = {"name": "x", "args": ["--scenario", "v2_a"]}
    inner = pc.command(run, pc.ROOT / "experiment_runs/y/x", container="c1")[-1]
    assert f"--out {pc.WORKSPACE}/experiment_runs/y/x" in inner
    with pytest.raises(ValueError):
        pc.command(run, "/tmp/elsewhere/x", container="c1")  # the container sees the repository only


def test_stop_command_stops_only_this_campaigns_runs():
    cmd = pc.stop_command("experiment_runs/y", "c1")
    assert cmd[:3] == ["docker", "exec", "c1"] and "pkill" in cmd
    assert f"--out {pc.WORKSPACE}/experiment_runs/y/" in cmd[-1]


def test_runs_name_their_corpus_cell(tmp_path):
    path = tmp_path / "c.json"
    path.write_text(json.dumps({"cells": [{"cell": "v2_x@run1", "scenario": "v2_x", "bag": "b"},
                                          {"cell": "v2_y", "scenario": "v2_y", "bag": "b"}]}))
    runs = pc.runs_of(pc.load_corpus(path), seeds=1, mode="ideal", kinds=("f2",))
    named = {r["cell"]: r["args"] for r in runs}
    assert named["v2_x@run1"][named["v2_x@run1"].index("--cell") + 1] == "v2_x@run1"
    assert "--cell" not in named["v2_y"]  # the scenario's own name: nothing to add


def test_runs_take_a_b5_config_and_a_nudge(tmp_path):
    # E1 (spec Section 3.3): a B5 config variant for every run, and twin runs nudged at the start yaw (name suffix -n)
    runs = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=3, mode="realistic", kinds=("b5",),
                      b5_config="experiment_runs/e1/b5_absolute.yaml", tag="abs", start_nudge=1e-12)
    assert all(r["args"][r["args"].index("--b5-config") + 1] == "experiment_runs/e1/b5_absolute.yaml" for r in runs)
    assert all(r["args"][r["args"].index("--start-nudge") + 1] == "1e-12" for r in runs)
    assert all(r["name"].endswith(("-abs-s1-n", "-abs-s2-n", "-abs-s3-n")) and r["twin"] for r in runs)
    plain = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=1, mode="realistic", kinds=("b5",))
    assert all("--b5-config" not in r["args"] and "--start-nudge" not in r["args"] and not r["twin"] for r in plain)
    assert plain[0]["name"] == "a-b5-realistic-s1"


def test_resume_reruns_when_the_b5_config_changed(tmp_path, installed):
    # Review Focus 4: an edited variant under an unchanged path runs again (the summary's b5_config_sha256 differs)
    import hashlib
    rel = f"experiment_runs/test_plant_campaign_{tmp_path.name}/b5.yaml"  # repository-relative, as E1 uses it
    cfg = pc.ROOT / rel
    cfg.parent.mkdir(parents=True, exist_ok=True)
    cfg.write_text("slack_gate_inside: absolute\n")
    runs = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=1, mode="ideal", kinds=("f2",), b5_config=rel, tag="v")
    sha = hashlib.sha256(cfg.read_bytes()).hexdigest()
    for r in runs:
        d = tmp_path / "out" / r["name"]
        d.mkdir(parents=True)
        (d / "summary.json").write_text(json.dumps({"args": r["args"], **EFFECTIVE, "b5_config_sha256": sha}))
    assert pc.pending(runs, tmp_path / "out") == []
    cfg.write_text("slack_gate_inside: increment\n")
    try:
        assert [r["name"] for r in pc.pending(runs, tmp_path / "out")] == [r["name"] for r in runs]
    finally:
        import shutil
        shutil.rmtree(cfg.parent)


def test_resume_reruns_when_the_medium_config_changed(tmp_path, installed):
    # E3 final review I2: an explicit medium config edited under an unchanged path runs again (its hash in the summary)
    import hashlib
    rel = f"experiment_runs/test_plant_campaign_{tmp_path.name}/medium.yaml"
    cfg = pc.ROOT / rel
    cfg.parent.mkdir(parents=True, exist_ok=True)
    cfg.write_text("margins:\n  arm: 0.05\n")
    runs = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=1, mode="ideal", kinds=("f2",), medium_config=rel, tag="v")
    sha = hashlib.sha256(cfg.read_bytes()).hexdigest()
    try:
        for r in runs:
            d = tmp_path / "out" / r["name"]
            d.mkdir(parents=True)
            (d / "summary.json").write_text(json.dumps({"args": r["args"], **EFFECTIVE, "medium_config_sha256": sha}))
        assert pc.pending(runs, tmp_path / "out") == []
        cfg.write_text("margins:\n  arm: 0.02\n")
        assert [r["name"] for r in pc.pending(runs, tmp_path / "out")] == [r["name"] for r in runs]
        # a summary written before the hash was recorded cannot show it ran this file: it runs again
        for r in runs:
            (tmp_path / "out" / r["name"] / "summary.json").write_text(json.dumps({"args": r["args"], **EFFECTIVE}))
        assert len(pc.pending(runs, tmp_path / "out")) == len(runs)
    finally:
        import shutil
        shutil.rmtree(cfg.parent)


def test_run_all_counts_failed_runs(tmp_path, monkeypatch):
    # the pool that run and divergence.py share: every run once, its log beside it, the number of failures back
    runs = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=2, mode="ideal", kinds=("f2",))
    seen = []

    def fake(cmd, stdout, stderr):
        seen.append(cmd)
        class Done:
            returncode = 1 if "--seed" in cmd and cmd[cmd.index("--seed") + 1] == "2" else 0
        return Done()
    monkeypatch.setattr(pc.subprocess, "run", fake)
    out = tmp_path / "out"
    assert pc.run_all(runs, out, jobs=2, container="") == 2  # seed 2 of both cells
    assert len(seen) == len(runs)
    assert all((out / f"{r['name']}.log").exists() for r in runs)


def test_a_host_absolute_variant_becomes_repository_relative(tmp_path):
    # the runs start in the container's repository root: a host-absolute path under the repository is passed relative
    # (Task 3 review); one outside the repository is refused, as the container cannot see it
    inside = pc.ROOT / "experiment_runs" / "e1" / "b5_absolute.yaml"
    runs = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=1, mode="ideal", kinds=("b5",), b5_config=str(inside),
                      tag="abs")
    assert runs[0]["args"][runs[0]["args"].index("--b5-config") + 1] == "experiment_runs/e1/b5_absolute.yaml"
    assert runs[0]["b5_config"] == "experiment_runs/e1/b5_absolute.yaml"
    with pytest.raises(ValueError, match="outside the repository"):
        pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=1, mode="ideal", kinds=("b5",),
                   b5_config=str(tmp_path / "b5.yaml"), tag="abs")


def test_a_b5_variant_needs_a_tag(tmp_path):
    # without a tag the variant's runs would take the baseline runs' names and overwrite them in a shared --out
    with pytest.raises(ValueError, match="tag"):
        pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=1, mode="ideal", kinds=("b5",),
                   b5_config="experiment_runs/e1/b5_absolute.yaml")


def test_a_tag_has_no_hyphen(tmp_path):
    # run names are <cell>-<kind>-<mode>[-<tag>]-s<seed>: a hyphen in the tag breaks their parsing (compare_variants)
    with pytest.raises(ValueError, match="hyphen"):
        pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=1, mode="ideal", kinds=("b5",), tag="abs-mu0.4")


def test_runs_take_cells_a_seed_list_and_diagnostics(tmp_path):
    # E2 Task 4: the measurement runs pick cells and single seeds and record the diagnostics
    cells = pc.load_corpus(corpus(tmp_path))
    names = [c["cell"] for c in cells]
    runs = pc.runs_of(cells, seeds=None, mode="realistic", kinds=("f2",), seed_list=[4, 19], cells_only=[names[0]],
                      diagnostics=True)
    assert [r["seed"] for r in runs] == [4, 19]
    assert {r["cell"] for r in runs} == {names[0]}
    assert all("--diagnostics" in r["args"] and r["args"][r["args"].index("--seed") + 1] in ("4", "19") for r in runs)
    plain = pc.runs_of(cells, seeds=1, mode="realistic", kinds=("f2",))
    assert all("--diagnostics" not in r["args"] for r in plain)
    with pytest.raises(ValueError, match="no_such_cell"):
        pc.runs_of(cells, seeds=1, mode="realistic", kinds=("f2",), cells_only=["no_such_cell"])


def test_runs_take_a_tracking_model_and_its_adaptation(tmp_path, installed):
    # E2 Task 7: a tracking model (repository-relative, or none) and the online correction on or off, every run;
    # either one is a variant and needs a tag; an edited model under the same path runs again on resume
    import hashlib
    cells = pc.load_corpus(corpus(tmp_path))
    rel = f"experiment_runs/test_plant_campaign_{tmp_path.name}/tracking.yaml"
    model = pc.ROOT / rel
    model.parent.mkdir(parents=True, exist_ok=True)
    model.write_text("sideslip: 0.1\n")
    try:
        runs = pc.runs_of(cells, seeds=1, mode="realistic", kinds=("b5",), tracking_model=str(model),
                          tracking_adaptation="on", tag="track")
        assert all(r["args"][r["args"].index("--tracking-model") + 1] == rel for r in runs)
        assert all(r["args"][r["args"].index("--tracking-adaptation") + 1] == "on" for r in runs)
        none = pc.runs_of(cells, seeds=1, mode="realistic", kinds=("b5",), tracking_model="none", tag="unicycle")
        assert all(r["args"][r["args"].index("--tracking-model") + 1] == "none" for r in none)
        plain = pc.runs_of(cells, seeds=1, mode="realistic", kinds=("b5",))
        assert all("--tracking-model" not in r["args"] and "--tracking-adaptation" not in r["args"] for r in plain)
        with pytest.raises(ValueError, match="tag"):
            pc.runs_of(cells, seeds=1, mode="realistic", kinds=("b5",), tracking_adaptation="off")
        # E2 Task 11: "none" reproduces the unicycle runs (the old default), so it needs no tag
        untagged = pc.runs_of(cells, seeds=1, mode="realistic", kinds=("b5",), tracking_model="none")
        assert all(r["args"][r["args"].index("--tracking-model") + 1] == "none" for r in untagged)
        with pytest.raises(ValueError, match="on|off"):
            pc.runs_of(cells, seeds=1, mode="realistic", kinds=("b5",), tracking_adaptation="yes", tag="t")
        # Task 10c: "gain" is the correction of the turn gain alone (the sideslip frozen)
        gain = pc.runs_of(cells, seeds=1, mode="realistic", kinds=("b5",), tracking_adaptation="gain", tag="g")
        assert all(r["args"][r["args"].index("--tracking-adaptation") + 1] == "gain" for r in gain)
        sha = hashlib.sha256(model.read_bytes()).hexdigest()
        for r in runs:
            d = tmp_path / "out" / r["name"]
            d.mkdir(parents=True)
            (d / "summary.json").write_text(json.dumps({"args": r["args"], "b5_config_sha256": "cfg", "plant_substep_contacts": 0,
                                                        "tracking_model": rel, "tracking_model_sha256": sha}))
        assert pc.pending(runs, tmp_path / "out") == []
        model.write_text("sideslip: 0.2\n")
        assert [r["name"] for r in pc.pending(runs, tmp_path / "out")] == [r["name"] for r in runs]
    finally:
        import shutil
        shutil.rmtree(model.parent)


def test_resume_follows_the_tracking_model_the_run_loaded(tmp_path):
    # E2 Task 7 review I2, closure R2: resume reruns a run whose tracking model changed, whatever selected it (a B5
    # config variant in any YAML form, or --tracking-model): the summary records the path the C++ loader resolved and
    # its hash; a recorded model that is gone also reruns
    import hashlib
    rel_dir = f"experiment_runs/test_plant_campaign_{tmp_path.name}"
    folder = pc.ROOT / rel_dir
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "b5.yaml").write_text("slack_gate_inside: absolute\n'tracking_model': models/tracking.yaml\n")
    (folder / "models").mkdir()
    model = folder / "models" / "tracking.yaml"
    model.write_text("sideslip: 0.1\n")
    cells = pc.load_corpus(corpus(tmp_path))
    try:
        runs = pc.runs_of(cells, seeds=1, mode="ideal", kinds=("b5",), b5_config=f"{rel_dir}/b5.yaml", tag="v")
        cfg_sha = hashlib.sha256((folder / "b5.yaml").read_bytes()).hexdigest()
        sha = hashlib.sha256(model.read_bytes()).hexdigest()
        # as the session writes it: the container's view of the resolved path (relative here, absolute for the
        # installed config)
        recorded = [f"{rel_dir}/models/tracking.yaml", f"{pc.WORKSPACE}/{rel_dir}/models/tracking.yaml"]
        for r, path in zip(runs, recorded * len(runs)):
            d = tmp_path / "out" / r["name"]
            d.mkdir(parents=True)
            (d / "summary.json").write_text(json.dumps({"args": r["args"], "b5_config_sha256": cfg_sha, "plant_substep_contacts": 0,
                                                        "tracking_model": path, "tracking_model_sha256": sha}))
        assert pc.pending(runs, tmp_path / "out") == []
        model.write_text("sideslip: 0.2\n")
        assert [r["name"] for r in pc.pending(runs, tmp_path / "out")] == [r["name"] for r in runs]
        model.unlink()
        assert len(pc.pending(runs, tmp_path / "out")) == len(runs)
    finally:
        import shutil
        shutil.rmtree(folder)


def test_runs_take_profile_timing(tmp_path):
    # E2 Task 9 (T7): B5's solve and cycle times in the summaries (--profile-timing); not a variant, no tag needed
    cells = pc.load_corpus(corpus(tmp_path))
    timed = pc.runs_of(cells, seeds=1, mode="realistic", kinds=("b5",), profile_timing=True)
    assert all("--profile-timing" in r["args"] for r in timed)
    assert all("--profile-timing" not in r["args"] for r in pc.runs_of(cells, seeds=1, mode="realistic", kinds=("b5",)))


def summary_for(tmp_path, run, **fields):
    d = tmp_path / "out" / run["name"]
    d.mkdir(parents=True, exist_ok=True)
    (d / "summary.json").write_text(json.dumps({"args": run["args"], "plant_substep_contacts": 0, **fields}))


def fake_installed(monkeypatch, files):
    """The container's install tree (a named volume the host cannot read), as installed_sha256 sees it."""
    monkeypatch.setattr(pc, "installed_sha256", lambda path, container=None: files.get(path, ""))


def test_resume_checks_the_effective_b5_and_model(tmp_path, monkeypatch):
    # final review C1, I1: a run without --tracking-model means the plant default since CP4 (the installed MuJoCo
    # model, the installed B5 config); a summary is done only if it ran that: a pre-CP4 unicycle summary with the same
    # arguments is stale; the installed files are hashed in the container (the host cannot read the volume)
    run = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=1, mode="realistic", kinds=("f2",))[0]
    model = pc.INSTALLED_TRACKING_MODEL
    files = {pc.INSTALLED_B5_CONFIG: "cfg1", model: "model1"}
    fake_installed(monkeypatch, files)
    summary_for(tmp_path, run, b5_config="", b5_config_sha256="cfg1", tracking_model="", tracking_model_sha256="")
    assert run["name"] in [r["name"] for r in pc.pending([run], tmp_path / "out")]  # the old unicycle run
    summary_for(tmp_path, run, b5_config="", b5_config_sha256="cfg1", tracking_model=model, tracking_model_sha256="model1")
    assert pc.pending([run], tmp_path / "out") == []  # the default, current
    files[model] = "model2"
    assert pc.pending([run], tmp_path / "out") == [run]  # the installed model changed
    files[model] = "model1"
    files[pc.INSTALLED_B5_CONFIG] = "cfg2"
    assert pc.pending([run], tmp_path / "out") == [run]  # the installed B5 config changed (CP4's follow switch)


def test_resume_of_a_unicycle_run_needs_no_model(tmp_path, monkeypatch):
    run = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=1, mode="realistic", kinds=("f2",),
                     tracking_model="none")[0]
    fake_installed(monkeypatch, {pc.INSTALLED_B5_CONFIG: "cfg1"})
    summary_for(tmp_path, run, b5_config="", b5_config_sha256="cfg1", tracking_model="", tracking_model_sha256="")
    assert pc.pending([run], tmp_path / "out") == []
    summary_for(tmp_path, run, b5_config="", b5_config_sha256="cfg1", tracking_model=pc.INSTALLED_TRACKING_MODEL,
                tracking_model_sha256="x")
    assert pc.pending([run], tmp_path / "out") == [run]


def test_none_takes_no_correction():
    # final review C2, as the campaign session refuses it
    with pytest.raises(ValueError, match="none"):
        pc.runs_of([{"cell": "a", "scenario": "v2_a", "bag": None}], seeds=1, mode="realistic", kinds=("b5",),
                   tracking_model="none", tracking_adaptation="on", tag="t")


def test_runs_pass_the_row_trace(tmp_path):
    # E3 Task 1: --row-trace reaches every run's command line; it is a diagnostic, not a variant (no tag needed)
    cells = pc.load_corpus(corpus(tmp_path))
    traced = pc.runs_of(cells, seeds=2, mode="realistic", kinds=("f2", "b5"), row_trace=True)
    assert traced and all("--row-trace" in r["args"] for r in traced)
    plain = pc.runs_of(cells, seeds=2, mode="realistic", kinds=("f2", "b5"))
    assert all("--row-trace" not in r["args"] for r in plain)
    assert [r["name"] for r in traced] == [r["name"] for r in plain]


def test_runs_pass_the_row_trace_at_every_stage(tmp_path):
    # review-fixes mouth investigation: --row-trace-all (the session turns the trace on with it) reaches every run's
    # command line in place of --row-trace; a diagnostic, not a variant (the same run names)
    cells = pc.load_corpus(corpus(tmp_path))
    every = pc.runs_of(cells, seeds=2, mode="realistic", kinds=("f2", "b5"), row_trace_all=True)
    assert every and all("--row-trace-all" in r["args"] and "--row-trace" not in r["args"] for r in every)
    plain = pc.runs_of(cells, seeds=2, mode="realistic", kinds=("f2", "b5"))
    assert all("--row-trace-all" not in r["args"] for r in plain)
    assert [r["name"] for r in every] == [r["name"] for r in plain]


def test_prediction_and_seed_detail_are_passed(tmp_path):
    # Medium diagnosis Task 1: --prediction (B5's plan) and --seed-detail (the richer seed rows) reach every run's
    # command line; diagnostics, not variants (no tag, the same run names)
    cells = pc.load_corpus(corpus(tmp_path))
    rich = pc.runs_of(cells, seeds=2, mode="realistic", kinds=("f2",), prediction=True, seed_detail=True)
    assert rich and all("--prediction" in r["args"] and "--seed-detail" in r["args"] for r in rich)
    plain = pc.runs_of(cells, seeds=2, mode="realistic", kinds=("f2",))
    assert all("--prediction" not in r["args"] and "--seed-detail" not in r["args"] for r in plain)
    assert [r["name"] for r in rich] == [r["name"] for r in plain]


def test_the_e3_tightness_corpus_lists_the_sixteen_cells():
    # E3 Task 3: beam and gap, straight and turn, four steps; synthetic (the scenario's own start, goal and route)
    cells = pc.load_corpus(pc.ROOT / "docs/experiments/execution-fixes/corpus_e3_tight.json")
    names = [c["cell"] for c in cells]
    assert sorted(names) == sorted(f"e3_{g}_{m}_{k}" for g in ("beam", "gap") for m in ("straight", "turn")
                                   for k in range(1, 5))
    assert all(c["scenario"] == c["cell"] and c.get("synthetic") is True and "bag" not in c for c in cells)
    scenarios = (pc.ROOT / "ros2_ws/src/mobile_manipulator_navigation/config/scenarios_site_v2.yaml").read_text()
    assert all(f"\n  {name}:\n" in scenarios for name in names)


def test_medium_config_reaches_the_command_line(tmp_path):
    # E3 Task 4: a medium planner config variant (the margin's value, the slow control) is passed to every run and,
    # like a B5 config variant, needs a tag
    cells = pc.load_corpus(corpus(tmp_path))
    runs = pc.runs_of(cells, seeds=1, mode="realistic", kinds=("f2",), medium_config="docs/x/medium_slow.yaml", tag="slow")
    assert runs and all(r["args"][r["args"].index("--medium-config") + 1] == "docs/x/medium_slow.yaml" for r in runs)
    assert all("--medium-config" not in r["args"] for r in pc.runs_of(cells, seeds=1, mode="realistic", kinds=("f2",)))
    with pytest.raises(ValueError, match="tag"):
        pc.runs_of(cells, seeds=1, mode="realistic", kinds=("f2",), medium_config="docs/x/medium_slow.yaml")


def test_iteration_budget_reaches_the_command_line(tmp_path):
    # Phase 5B (F2 analysis): F2's iteration budget per cycle (the session's default 30) is a variant: passed to every
    # run, needs a tag, a positive integer
    cells = pc.load_corpus(corpus(tmp_path))
    runs = pc.runs_of(cells, seeds=1, mode="realistic", kinds=("f2",), iteration_budget=90, tag="b90")
    assert runs and all(r["args"][r["args"].index("--iteration-budget") + 1] == "90" for r in runs)
    assert all("--iteration-budget" not in r["args"] for r in pc.runs_of(cells, seeds=1, mode="realistic", kinds=("f2",)))
    with pytest.raises(ValueError, match="tag"):
        pc.runs_of(cells, seeds=1, mode="realistic", kinds=("f2",), iteration_budget=90)
    with pytest.raises(ValueError, match="iteration_budget"):
        pc.runs_of(cells, seeds=1, mode="realistic", kinds=("f2",), iteration_budget=-1, tag="bneg")


def test_runs_pass_an_iteration_budget_of_zero(tmp_path):
    # review plan item 2 (the timing set): budget 0 is the time cap only, still a variant (a tag)
    cells = pc.load_corpus(corpus(tmp_path))
    runs = pc.runs_of(cells, seeds=1, mode="realistic", kinds=("f2",), iteration_budget=0, tag="b0")
    assert runs and all(r["args"][r["args"].index("--iteration-budget") + 1] == "0" for r in runs)
    with pytest.raises(ValueError, match="tag"):
        pc.runs_of(cells, seeds=1, mode="realistic", kinds=("f2",), iteration_budget=0)


def test_route_approach_reaches_the_command_line():
    # passage approach, slice 1: the settings file is a variant: passed to every lattice run, needs a tag
    cells = [{"cell": "c1", "scenario": "v2_open_yard_nav", "goals": "tools/plant/goals.json"}]
    runs = pc.runs_of(cells, seeds=1, mode="realistic", kinds=("f2",), routes="lattice", tag="approach",
                      route_approach="docs/experiments/review-fixes/approach_r4.json")
    assert runs and all(r["args"][r["args"].index("--route-approach") + 1]
                        == "docs/experiments/review-fixes/approach_r4.json" for r in runs)
    assert all("--route-approach" not in r["args"]
               for r in pc.runs_of(cells, seeds=1, mode="realistic", kinds=("f2",), routes="lattice"))
    with pytest.raises(ValueError, match="tag"):
        pc.runs_of(cells, seeds=1, mode="realistic", kinds=("f2",), routes="lattice", route_approach="x.json")
    with pytest.raises(ValueError, match="lattice"):
        pc.runs_of(cells, seeds=1, mode="realistic", kinds=("f2",), tag="approach", route_approach="x.json")


def test_resume_asks_for_the_fingerprint_with_the_runs_approach(tmp_path, installed, monkeypatch):
    # the approach settings are part of a run's routing fingerprint: the installed binary is asked with the run's file
    asked = []

    def fingerprint(container=None, approach=None):
        asked.append(approach)
        return {"map_yaml_sha256": "m", "known_additions": [], **({"approach": {"run_in_m": 0.65}} if approach else {})}

    monkeypatch.setattr(pc, "routing_fingerprint", fingerprint)
    cells = [{"cell": "v2_open_yard_nav", "scenario": "v2_open_yard_nav"}]
    runs = pc.runs_of(cells, seeds=2, mode="ideal", kinds=("f2",), routes="lattice", tag="approach",
                      route_approach="docs/experiments/review-fixes/approach_r4.json")
    for r, approach in zip(runs, ({"run_in_m": 0.65}, {"run_in_m": 0.55})):  # the second planned with other settings
        d = tmp_path / r["name"]
        d.mkdir()
        (d / "summary.json").write_text(json.dumps({
            "args": r["args"], **EFFECTIVE, "routing": {"map_yaml_sha256": "m", "known_additions": [], "approach": approach}}))
    assert pc.pending(runs, tmp_path) == [runs[1]]
    assert asked == ["docs/experiments/review-fixes/approach_r4.json"]  # once per file


def test_lattice_routes_drop_the_bag_and_pass_the_goal_script():
    cells = [{"cell": "c1", "scenario": "v2_open_yard_nav", "bag": "bags/x", "goals": "tools/plant/goals.json"},
             {"cell": "c2", "scenario": "v2_spine_nav", "bag": "bags/y"}]
    runs = pc.runs_of(cells, 1, "ideal", kinds=("f2",), routes="lattice")
    assert [r["name"] for r in runs] == ["c1-f2-ideal-lattice-s1", "c2-f2-ideal-lattice-s1"]
    assert "--bag" not in runs[0]["args"] and "--bag" not in runs[1]["args"]
    assert runs[0]["args"][-4:] == ["--routes", "lattice", "--goals", "tools/plant/goals.json"]
    assert runs[1]["args"][-2:] == ["--routes", "lattice"]
    recorded = pc.runs_of(cells, 1, "ideal", kinds=("f2",))
    assert "--bag" in recorded[0]["args"] and "--routes" not in recorded[0]["args"]


def test_the_b5_kind_runs_on_lattice_routes():
    # campaign revision Task 11 (design 5.7): B5 alone on generated routes, so that it and F2 drive the same route
    cells = [{"cell": "c1", "scenario": "v2_open_yard_nav", "bag": "bags/x", "goals": "tools/plant/goals.json"}]
    runs = pc.runs_of(cells, 2, "realistic", kinds=("f2", "b5"), routes="lattice", tag="t1")
    assert [r["name"] for r in runs] == ["c1-f2-realistic-lattice-t1-s1", "c1-f2-realistic-lattice-t1-s2",
                                         "c1-b5-realistic-lattice-t1-s1", "c1-b5-realistic-lattice-t1-s2"]
    f2, b5 = runs[0]["args"], runs[2]["args"]
    assert "--b5-only" not in f2 and "--bag" not in b5
    assert b5 == f2[:f2.index("--goals") + 2] + ["--b5-only"] + f2[f2.index("--goals") + 2:]
    assert b5[b5.index("--routes") + 1] == "lattice"
    untagged = pc.runs_of(cells, 1, "ideal", kinds=("b5",), routes="lattice")
    assert [r["name"] for r in untagged] == ["c1-b5-ideal-lattice-s1"]


def test_resume_reruns_a_lattice_run_whose_goal_script_or_routing_inputs_changed(tmp_path, installed, monkeypatch):
    # spec 2 Task 9: a lattice run is done only for the goal script it hashed and the routing fingerprint the installed
    # binary reports now (review I5, I6: the files the binary resolves, the URDF, the effective footprint)
    import hashlib
    rel = f"experiment_runs/test_plant_campaign_{tmp_path.name}/goals.json"
    script = pc.ROOT / rel
    script.parent.mkdir(parents=True, exist_ok=True)
    script.write_text('{"goals": []}')
    cells = [{"cell": "c1", "scenario": "v2_open_yard_nav", "goals": rel}]
    runs = pc.runs_of(cells, 1, "ideal", kinds=("f2",), routes="lattice")
    current = {"map_yaml_sha256": "m", "urdf_sha256": "u", "footprint": [[0.5, 0.4]], "lattice": {"tolerance": 0.2}}
    calls = []
    monkeypatch.setattr(pc, "routing_fingerprint", lambda container=None: calls.append(1) or dict(current))
    try:
        def write(sha, routing):
            for r in runs:
                d = tmp_path / "out" / r["name"]
                d.mkdir(parents=True, exist_ok=True)
                (d / "summary.json").write_text(json.dumps({"args": r["args"], **EFFECTIVE, "goal_script_sha256": sha,
                                                            "routing": routing}))
        sha = hashlib.sha256(script.read_bytes()).hexdigest()
        write(sha, dict(current))
        assert pc.pending(runs, tmp_path / "out") == []
        assert len(calls) == 1  # asked once per resume check
        script.write_text('{"goals": [], "time_limit_s": 5, "end": "time_limit"}')  # same path, other bytes
        assert len(pc.pending(runs, tmp_path / "out")) == 1
        sha = hashlib.sha256(script.read_bytes()).hexdigest()
        write(sha, dict(current))
        assert pc.pending(runs, tmp_path / "out") == []
        script.unlink()  # a missing script cannot show the run used it
        assert len(pc.pending(runs, tmp_path / "out")) == 1
        script.write_text('{"goals": [], "time_limit_s": 5, "end": "time_limit"}')
        current["urdf_sha256"] = "changed"  # a reinstalled URDF (the footprint's source)
        assert len(pc.pending(runs, tmp_path / "out")) == 1
        current["urdf_sha256"] = "u"
        current["footprint"] = [[0.6, 0.4]]  # an effective footprint change
        assert len(pc.pending(runs, tmp_path / "out")) == 1
        current.clear()  # the binary could not report one: nothing is reused
        assert len(pc.pending(runs, tmp_path / "out")) == 1
    finally:
        import shutil
        shutil.rmtree(script.parent)


def test_a_scripted_run_succeeds_by_its_script():
    # Task 8 review I4: a scripted run whose last goal was refused is not a success, whatever the current destination did
    base = {"cell": "c", "kind": "f2", "seed": 1, "time_s": 10.0, "reached": True}
    assert pc.succeeded(base)
    assert not pc.succeeded({**base, "script_success": False})
    assert pc.succeeded({**base, "reached": False, "script_success": True})
    text = pc.table([{**base, "script_success": False}])
    assert "no (script)" in text
    assert "| 0/1 (0 %) |" in pc.ensemble_table([{**base, "script_success": False}])


# Perception plan Task 1 (docs/superpowers/plans/2026-12-01-perception.md): the run conditions as options of every run.
PERCEPTION_CELLS = [{"cell": "beam", "scenario": "e3_beam_straight_1", "synthetic": True},
                    {"cell": "gap_me03", "scenario": "e3_gap_straight_1", "synthetic": True,
                     "map_error": [{"box": "brace_left", "dx": 0.0, "dy": -0.03}]}]


def test_given_is_the_default_and_adds_no_argument():
    runs = pc.runs_of(PERCEPTION_CELLS[:1], seeds=1, mode="realistic", kinds=("f2",))
    assert runs[0]["args"] == ["--scenario", "e3_beam_straight_1", "--mode", "realistic", "--seed", "1", "--cell", "beam"]


def test_perception_options_reach_every_run():
    runs = pc.runs_of(PERCEPTION_CELLS, seeds=2, mode="realistic", kinds=("f2",), lidar=True, perception="perceived",
                      stop_check=True, scan_decimation=100)
    assert len(runs) == 4
    for run in runs:
        joined = " ".join(run["args"])
        assert "--perception perceived" in joined and "--lidar" in joined
        assert "--scan-decimation 100" in joined and "--stop-check" in joined


def test_the_worker_policy_switch_reaches_every_run():
    # phase 5C Task 4: --worker-policy; off by default (no argument: the runs as before)
    on = pc.runs_of(PERCEPTION_CELLS, seeds=2, mode="realistic", kinds=("f2",), worker_policy=True)
    assert len(on) == 4 and all("--worker-policy" in run["args"] for run in on)
    unset = pc.runs_of(PERCEPTION_CELLS, seeds=2, mode="realistic", kinds=("f2",))
    assert not any("worker-policy" in arg for run in unset for arg in run["args"])  # the medium config decides
    # the whole-branch review: off against the config too (the baselines once workers.policy is true by default)
    off = pc.runs_of(PERCEPTION_CELLS, seeds=2, mode="realistic", kinds=("f2",), worker_policy=False)
    assert all("--no-worker-policy" in run["args"] and "--worker-policy" not in run["args"] for run in off)


def test_a_cells_map_error_becomes_an_argument():
    runs = pc.runs_of(PERCEPTION_CELLS, seeds=1, mode="realistic", kinds=("f2",))
    plain, shifted = runs[0]["args"], runs[1]["args"]
    assert "--map-error" not in plain
    assert shifted[shifted.index("--map-error") + 1] == "brace_left:0.0,-0.03"


def test_perceived_needs_the_lidar_and_no_recorded_route():
    with pytest.raises(ValueError, match="lidar"):
        pc.runs_of(PERCEPTION_CELLS, seeds=1, mode="realistic", kinds=("f2",), perception="perceived")
    recorded = [{"cell": "a", "scenario": "v2_room_r4_nav", "bag": "experiment_runs/x/bag"}]
    with pytest.raises(ValueError, match="recorded"):
        pc.runs_of(recorded, seeds=1, mode="realistic", kinds=("f2",), lidar=True, perception="perceived")
    with pytest.raises(ValueError, match="perception"):
        pc.runs_of(PERCEPTION_CELLS, seeds=1, mode="realistic", kinds=("f2",), perception="guessed")
    with pytest.raises(ValueError, match="scan_decimation"):
        pc.runs_of(PERCEPTION_CELLS, seeds=1, mode="realistic", kinds=("f2",), lidar=True, scan_decimation=0)


# Task 0-1 review I1: with Task 1 a lattice run's route map takes the scenario's obstacles inside the route band, so its
# summary's routing `known_additions` depends on the scenario and the condition; the installed binary's fingerprint
# (asked without a scenario) has none.
def lattice_run(tmp_path, scenario, perception="given", additions=()):
    cells = [{"cell": scenario, "scenario": scenario}]
    run = pc.runs_of(cells, seeds=1, mode="realistic", kinds=("f2",), routes="lattice", lidar=perception == "perceived",
                     perception=perception)[0]
    out = tmp_path / run["name"]
    out.mkdir(parents=True)
    routing = {"map_yaml_sha256": "m", "known_additions": [{"name": name} for name in additions]}
    (out / "summary.json").write_text(json.dumps({"args": run["args"], **EFFECTIVE, "routing": routing}))
    return run


def test_resume_knows_a_lattice_runs_route_additions(tmp_path, installed, monkeypatch):
    monkeypatch.setattr(pc, "routing_fingerprint", lambda container=None: {"map_yaml_sha256": "m", "known_additions": []})
    # the right-swing gate: two posts on the ground (in the band), the shelf raised above it and flagged unknown
    done = lattice_run(tmp_path / "a", "v2_gate_right_swing_nav", additions=("gate_post_left", "gate_post_right"))
    assert pc.pending([done], tmp_path / "a") == []
    # a summary from before Task 1 (no additions) is stale: the route map changed for this scenario
    stale = lattice_run(tmp_path / "b", "v2_gate_right_swing_nav")
    assert pc.pending([stale], tmp_path / "b") == [stale]
    # a scenario with nothing in the band (an overhead beam) keeps its runs
    beam = lattice_run(tmp_path / "c", "v2_low_beam_123_nav")
    assert pc.pending([beam], tmp_path / "c") == []
    # the pallet stands on the ground: in the route map when given, not when perceived (unknown)
    given = lattice_run(tmp_path / "d", "v2_unknown_pallet_nav", additions=("pallet",))
    assert pc.pending([given], tmp_path / "d") == []
    perceived = lattice_run(tmp_path / "e", "v2_unknown_pallet_nav", perception="perceived")
    assert pc.pending([perceived], tmp_path / "e") == []
    wrong = lattice_run(tmp_path / "f", "v2_unknown_pallet_nav", perception="perceived", additions=("pallet",))
    assert pc.pending([wrong], tmp_path / "f") == [wrong]
    # another routing input still makes a run stale
    monkeypatch.setattr(pc, "routing_fingerprint", lambda container=None: {"map_yaml_sha256": "other", "known_additions": []})
    assert pc.pending([beam], tmp_path / "c") == [beam]


def test_route_additions_are_the_obstacles_in_the_band():
    assert pc.route_additions("v2_gate_right_swing_nav", "given") == ["gate_post_left", "gate_post_right"]
    assert pc.route_additions("v2_low_beam_123_nav", "given") == []
    assert pc.route_additions("v2_unknown_pallet_nav", "given") == ["pallet"]
    assert pc.route_additions("v2_unknown_pallet_nav", "perceived") == []
    assert pc.route_additions("v2_room_r4_nav", "given") == []


def test_a_tilted_obstacle_joins_the_route_additions_by_its_low_corner(monkeypatch):
    # campaign revision Task 3 (design 5.1; routing_inputs.cpp in_route_band): a tilted box reaches into the route band
    # (0.02-0.60 m) with its lowest corner, |R| size / 2 below its centre
    beam = {"name": "beam", "x": 0.0, "y": 0.0, "size_x": 2.0, "size_y": 0.2, "height": 0.2, "z": 0.7}
    scenarios = {"level": {"obstacles": [dict(beam)]},
                 "pitched": {"obstacles": [dict(beam, pitch=0.3)]},        # low corner 0.8 - 0.391 = 0.409 m
                 "rolled": {"obstacles": [dict(beam, roll=0.3)]},          # 0.8 - (0.1 sin 0.3 + 0.1 cos 0.3) = 0.675 m
                 "yawed": {"obstacles": [dict(beam, yaw=0.3)]},
                 "sunk": {"obstacles": [dict(beam, z=0.0, height=0.01, size_x=0.1, pitch=0.05)]},  # top corner under 0.02
                 "hidden": {"obstacles": [dict(beam, pitch=0.3, known=False)]}}
    monkeypatch.setitem(pc._scenarios, "all", scenarios)
    assert pc.route_additions("level", "given") == []
    assert pc.route_additions("pitched", "given") == ["beam"]
    assert pc.route_additions("rolled", "given") == []
    assert pc.route_additions("yawed", "given") == []
    assert pc.route_additions("sunk", "given") == []
    assert pc.route_additions("hidden", "given") == ["beam"]
    assert pc.route_additions("hidden", "perceived") == []
    assert pc.box_z_range(dict(beam, pitch=0.3)) == pytest.approx((0.8 - 0.39105, 0.8 + 0.39105), abs=1e-5)
    assert pc.box_z_range(beam) == (0.7, 0.7 + 0.2)  # an upright box: its bottom and top as before


def test_the_tilt_fixtures_route_additions():
    assert pc.route_additions("tilt_fixture_nav", "given") == ["tilted_crate", "yawed_pallet"]
    assert pc.route_additions("tilt_fixture_nav", "perceived") == ["yawed_pallet"]


def test_the_worker_policy_is_refused_for_the_b5_kind():
    # campaign revision Task 11 (review M4): the policy is the medium layer's; a b5 run would record the option and
    # run without it. Off is what a b5 run is anyway
    with pytest.raises(ValueError, match="worker policy"):
        pc.runs_of(PERCEPTION_CELLS, seeds=1, mode="realistic", kinds=("f2", "b5"), routes="lattice", worker_policy=True)
    runs = pc.runs_of(PERCEPTION_CELLS, seeds=1, mode="realistic", kinds=("b5",), routes="lattice", worker_policy=False)
    assert all("--no-worker-policy" in run["args"] for run in runs)


def test_an_unknown_kind_is_refused():
    # the second whole-branch review's M5
    with pytest.raises(ValueError, match="kinds"):
        pc.runs_of(PERCEPTION_CELLS, seeds=1, mode="realistic", kinds=("f2", "f2_4joint"), routes="lattice")


def test_the_pin_prefixes_taskset(tmp_path):
    # Phase 6 Task 2: a timing run is pinned to fixed cores, inside the container
    run = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=1, mode="realistic", kinds=("b5",))[0]
    inner = pc.command(run, "out/x", container="c1", pin="2-7")[-1]
    assert f"&& taskset -c 2-7 {pc.WORKSPACE}/{pc.BINARY} " in inner
    assert pc.command(run, "out/x", container="", pin="2-7")[:4] == ["taskset", "-c", "2-7", str(pc.ROOT / pc.BINARY)]
    assert "taskset" not in " ".join(pc.command(run, "out/x", container="c1"))
    with pytest.raises(ValueError, match="pin"):
        pc.command(run, "out/x", container="c1", pin="2-7; rm")


def test_run_all_records_the_load_at_each_runs_start_and_passes_the_pin(tmp_path, monkeypatch):
    runs = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=1, mode="ideal", kinds=("f2",))
    seen = []

    def fake(cmd, stdout, stderr):
        seen.append(cmd)
        class Done:
            returncode = 0
        return Done()
    monkeypatch.setattr(pc.subprocess, "run", fake)
    monkeypatch.setattr(pc.os, "getloadavg", lambda: (1.5, 1.0, 0.5))
    out = tmp_path / "out"
    assert pc.run_all(runs, out, jobs=1, container="", pin="3") == 0
    assert all(cmd[:3] == ["taskset", "-c", "3"] for cmd in seen)
    for r in runs:
        load = json.loads((out / r["name"] / "load.json").read_text())
        assert load["loadavg"] == [1.5, 1.0, 0.5] and load["jobs"] == 1 and load["pin"] == "3" and load["time"].endswith("Z")


def test_runs_for_gives_the_runs_of_a_command_line(tmp_path):
    # Phase 6 (Task 1 review M6): the parser and the runs of a command line, without running it
    path = corpus(tmp_path)
    args = pc.build_parser().parse_args(["run", "--corpus", str(path), "--mode", "realistic", "--kinds", "b5", "--seeds", "2",
                                         "--stop-check", "--out", "x"])
    assert pc.runs_for(args) == pc.runs_of(pc.load_corpus(path), seeds=2, mode="realistic", kinds=("b5",), stop_check=True)
    assert args.pin is None and args.keep_dead is False
    with pytest.raises(SystemExit):
        pc.build_parser().parse_args(["run", "--corpus", str(path), "--mode", "ideal", "--out", "x", "--pin", "2-7;x"])


def test_run_all_records_each_runs_exit_code(tmp_path, monkeypatch):
    runs = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=1, mode="ideal", kinds=("f2",))

    def fake(cmd, stdout, stderr):
        class Done:
            returncode = 139
        return Done()
    monkeypatch.setattr(pc.subprocess, "run", fake)
    out = tmp_path / "out"
    assert pc.run_all(runs, out, jobs=1, container="") == len(runs)
    assert all(json.loads((out / r["name"] / "exit.json").read_text()) == {"code": 139} for r in runs)


def test_a_dead_run_is_one_without_summary_that_was_not_interrupted(tmp_path):
    # Phase 6 (Task 2 review I3): a crash is a result and is not run again; an interrupted run is
    def run_dir(name, code=None, summary=False, log=True):
        d = tmp_path / name
        d.mkdir()
        if code is not None:
            (d / "exit.json").write_text(json.dumps({"code": code}))
        if summary:
            (d / "summary.json").write_text("{}")
        if log:
            (d / "run.mmlog").write_bytes(b"")
        return d
    assert pc.dead(run_dir("crashed", 139)) and pc.dead(run_dir("threw", 1)) and pc.dead(run_dir("aborted", 134))
    assert not pc.dead(run_dir("interrupted", 130)) and not pc.dead(run_dir("killed", 137))
    assert not pc.dead(run_dir("never_ended")) and not pc.dead(run_dir("done", 1, summary=True))
    assert not pc.dead(tmp_path / "not_there")
    # the whole-branch review's C1: a run that never started (docker exec on a stopped container exits 1, the binary
    # opened no log) is no run: it is run again
    assert not pc.dead(run_dir("never_started", 1, log=False)) and not pc.dead(run_dir("no_binary", 127, log=False))


@pytest.mark.parametrize("log", [False, True])
def test_run_all_stops_when_the_container_is_gone(tmp_path, monkeypatch, log):
    # the whole-branch review's C1: with the container stopped every queued run would fail in milliseconds; the queue
    # stops at the first run that ended while the container does not run, and makes no further run directory. That
    # run is no result, whether the binary had opened its log (the container went under it) or not: no exit code is
    # kept, and it is run again
    runs = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=3, mode="ideal", kinds=("f2",))
    calls = []
    out = tmp_path / "out"

    def fake(cmd, **kwargs):
        if cmd[:2] == ["docker", "inspect"]:
            class Gone:
                returncode, stdout = 1, ""
            return Gone()
        calls.append(cmd)
        if log:
            (out / runs[0]["name"] / "run.mmlog").write_bytes(b"")
        class Failed:
            returncode = 1
        return Failed()
    monkeypatch.setattr(pc.subprocess, "run", fake)
    monkeypatch.setattr(pc, "command", lambda *a, **k: ["run"])
    with pytest.raises(pc.ContainerGone):
        pc.run_all(runs, out, jobs=1, container="mm-test")
    assert len(calls) == 1 and len([p for p in out.iterdir() if p.is_dir()]) == 1
    assert not pc.dead(out / runs[0]["name"]) and not (out / runs[0]["name"] / "exit.json").exists()


def test_run_all_goes_on_after_a_run_that_failed_in_a_running_container(tmp_path, monkeypatch):
    runs = pc.runs_of(pc.load_corpus(corpus(tmp_path)), seeds=2, mode="ideal", kinds=("f2",))

    def fake(cmd, **kwargs):
        class Result:
            returncode, stdout = (0, "true\n") if cmd[:2] == ["docker", "inspect"] else (1, "")
        return Result()
    monkeypatch.setattr(pc.subprocess, "run", fake)
    monkeypatch.setattr(pc, "command", lambda *a, **k: ["run"])
    assert pc.run_all(runs, tmp_path / "out", jobs=2, container="mm-test") == len(runs)

