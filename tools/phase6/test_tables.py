"""Phase 6 Task 5: the tables (design 5.3, 5.5, 5.8): outcomes, expectations, pairs, the candidates' rule."""
import json

import pytest

import baseline_runner
import manifest
import run_matrix
import run_sets
import tables
from tables import Run

HOST = {"cpu": "AMD Ryzen 7 7800X3D", "machine": "x86_64", "os": "Ubuntu 24.04", "wsl": None, "governor": "performance"}
MAC = {"cpu": "Apple M4", "machine": "arm64", "os": "macOS 26.6.2", "wsl": None, "governor": None}
YARD, GAP, DOOR, STAYS = "v2_open_yard_nav", "e3_gap_straight_1", "v2_door_105_nav", "v2_worker_hallway_stays_nav"


BUILD = {"commit": "c0ffee1234", "binary_sha256": "b", "source_tree": "t", "source_dirty": False}


def write_manifest(run_dir, run_set, host=HOST, build=None, sha256=None):
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / manifest.NAME).write_text(json.dumps({
        "run_set": run_set, "tag": manifest.TAG, "sha256": dict(manifest.checksums(run_set), **(sha256 or {})),
        "build": dict(BUILD, **(build or {})), "host": host, "jobs": 4, "pinning": None, "date": "2026-12-11T00:00:00Z"}))


def in_process(seed, cell, reached=True, time_s=30.0, clearance=0.10, contacts=0, blocked=0, **more):
    routes = "lattice" if tables._cells()[cell]["routes"] == "lattice" else "recorded"  # as the session writes it
    return {"cell": cell, "seed": seed, "kind": "f2", "routes": routes, "reached": reached, "time_s": time_s,
            "plant_min_clearance_m": clearance, "plant_contacts": contacts, "plant_substep_contacts": 0,
            "end_status": "ok" if reached else "timeout", "timed_out": not reached, "stalled": False,
            "worker_policy": {"on": True, "blocked_events": blocked}, **more}


MATRIX = {}  # the matrix's run sets as the tests' tables see them: the fixtures' cells, 20 seeds


@pytest.fixture(autouse=True)
def matrix(monkeypatch):
    MATRIX.clear()
    monkeypatch.setattr(tables, "matrix_run_set", lambda name: MATRIX.get(name) or run_sets.run_set_of(name))


def make_set(root, name, cells, seeds=20, host=HOST, fill=in_process, skip=(), dead=(), interrupted=(), started=(),
             of_record=True, never_started=(), build=None, sha256=None, options=None):
    """A run set of the matrix under root, restricted to `cells`, with a summary per run from fill(seed, cell).
    (cell, seed) in `skip`: no directory; in `dead`: no summary and an exit code that is no interrupt; in
    `interrupted`: no summary, exit code 130; in `started`: a directory alone; in `never_started`: exit code 1 and no
    log (docker exec on a stopped container). `of_record`: the tests' matrix holds
    the run set with these cells (and 20 seeds); without it the real matrix's run set stands."""
    run_set = dict(run_sets.run_set_of(name), cells=list(cells), seeds=seeds)
    if of_record:
        MATRIX[name] = dict(run_set, seeds=20)
    run_dir = root / run_set["stage"] / name
    write_manifest(run_dir, dict(run_set, **(options or {})), host, build, sha256)
    for run_name, run in run_sets.expected_runs(run_set, run_sets.corpus()).items():
        key = (run["cell"], run["seed"])
        if key in skip:
            continue
        (run_dir / run_name).mkdir()
        if key in never_started:
            (run_dir / run_name / "exit.json").write_text(json.dumps({"code": 1}))
        elif key in dead or key in interrupted:
            (run_dir / run_name / "exit.json").write_text(json.dumps({"code": 139 if key in dead else 130}))
            (run_dir / run_name / "run.mmlog").write_bytes(b"")
        elif key not in started:
            summary = fill(run["seed"], run["cell"])
            if "kind" in summary:
                summary["kind"] = run["kind"]
            (run_dir / run_name / "summary.json").write_text(json.dumps(summary))
    return run_dir


def baseline(seed, cell, status="succeeded", error_code=0, path_m=12.0, contacts=0, **more):
    return {"scenario": {"name": cell, "task": "navigate_to_pose"}, "cell": cell, "seed": seed, "sim": "plant",
            "task": {"status": status, "nav2_status": status, "error_code": error_code, "path_length_m": path_m,
                     "time_s": 40.0},
            "contacts": {"plant_contacts": contacts, "plant_substep_contacts": 0, "plant_truth_finished": True},
            "plant_truth_finished": True, "stalls": 0, "bridge_steps": 1000, "late_steps": 0, "time_s": 40.0,
            "plant_min_clearance_m": 0.2, **more}


def make_baseline(root, name, cells, seeds=20, host=HOST, fill=baseline, attempts=None):
    """A baseline run set; `attempts`: {(cell, seed): [summary or None, ...]} in place of the one filled run."""
    run_set = dict(run_sets.run_set_of(name), cells=list(cells), seeds=seeds)
    MATRIX[name] = dict(run_set, seeds=20)
    run_dir = root / run_set["stage"] / name
    write_manifest(run_dir, run_set, host)
    for run in run_matrix.baseline_runs(run_set):
        tries = (attempts or {}).get((run["cell"], run["seed"]), [fill(run["seed"], run["cell"])])
        for index, summary in enumerate(tries, start=1):
            d = run_dir / baseline_runner.run_name(run, index)
            d.mkdir()
            if summary is not None:
                (d / "summary.json").write_text(json.dumps(summary))
    return run_dir


def runs(cell, reached, contact=(), seeds=20, time_s=30.0):
    """Twenty runs of a cell: `reached` and `contact` are the seeds that did."""
    return [Run(cell, s, "reached" if s in reached else "not_reached", s in reached, s in contact, 0.1, time_s,
                None if s in reached else "timeout", None, True) for s in range(1, seeds + 1)]


ALL = set(range(1, 21))


# ---- outcomes and expectations

def test_outcome_of_an_in_process_run():
    assert tables.outcome(in_process(1, YARD), "f2") == "reached"
    assert tables.outcome(in_process(1, YARD, reached=False), "f2") == "not_reached"
    assert tables.outcome(in_process(1, STAYS, reached=False, blocked=1), "f2") == "blocked"
    assert tables.outcome(in_process(1, STAYS, reached=True, blocked=1), "f2") == "reached"
    assert tables.outcome(None, "f2") == "not_reached"
    # a scripted run's success is its script's (plant_campaign.succeeded)
    assert tables.outcome(in_process(1, YARD, script_success=False), "f2") == "not_reached"


def test_outcome_of_a_baseline_run():
    assert tables.outcome(baseline(1, YARD), "b1") == "reached"
    assert tables.outcome(baseline(1, DOOR, status="aborted", error_code=207, path_m=0.0), "b1") == "no_plan"
    assert tables.outcome(baseline(1, DOOR, status="aborted", error_code=208, path_m=0.0), "b2") == "no_plan"
    # the planner gave up after the robot had driven: no refusal of the scenario's plan
    assert tables.outcome(baseline(1, DOOR, status="aborted", error_code=208, path_m=3.0), "b1") == "not_reached"
    assert tables.outcome(baseline(1, DOOR, status="aborted", error_code=105, path_m=0.0), "b1") == "not_reached"
    for stack_fault in (200, 201, 202, 203, 204, 205):  # unknown, no such planner, TF, off the map, the start occupied
        assert tables.outcome(baseline(1, DOOR, status="aborted", error_code=stack_fault, path_m=0.0), "b1") == "not_reached"
    assert tables.outcome(baseline(1, DOOR, status="aborted", error_code=206, path_m=0.0), "b1") == "no_plan"
    assert tables.outcome(baseline(1, YARD, status="off_goal"), "b1") == "not_reached"
    mission = baseline(1, "v2_door_105_mission")
    mission["task"] = {"status": "failed", "failed_step": 3, "total_time_s": 88.0, "steps": [
        {"type": "navigate", "status": "succeeded", "error_code": 0, "path_length_m": 4.5},
        {"type": "reconfigure", "status": "succeeded"},
        {"type": "navigate", "status": "aborted", "error_code": 208, "path_length_m": 0.0}]}
    assert tables.outcome(mission, "b3") == "not_reached"  # it drove before: no refusal at the start
    assert tables.end_state(mission, "b3") == "failed at step 3 (navigate)"


def test_a_dead_run_counts_as_not_reached(tmp_path):
    run_dir = make_set(tmp_path, "f2_25_1_perc", [YARD], dead={(YARD, 7)})
    by_cell = tables.load(run_dir)
    assert len(by_cell[YARD]) == 20
    died = [r for r in by_cell[YARD] if r.seed == 7][0]
    assert died.outcome == "not_reached" and not died.reached and died.end_state == "died" and not died.contact
    row = tables.cell_row(by_cell[YARD], "reached")
    assert (row["reached"], row["n"], row["met"]) == (19, 20, 19) and row["ends"] == {"died": 1}
    assert not died.valid and not tables.met(died, "not_reached")  # a crash shows nothing about the scenario
    assert len(tables.load(make_set(tmp_path, "b5_perc", [YARD], dead={(YARD, 7)}))[YARD]) == 20


def test_an_interrupted_or_running_run_is_no_run(tmp_path, capsys):
    # Task 5 review I1: only a dead run (exit.json, no interrupt) is a result; the others leave the cell short
    base = make_set(tmp_path, "f2_25_1_perc", [YARD])
    variant = make_set(tmp_path, "b5_perc", [YARD], interrupted={(YARD, 3)}, started={(YARD, 4)})
    assert len(tables.load(variant)[YARD]) == 18
    out = tmp_path / "pair.md"
    assert tables.main(["pair", "--base", str(base), "--variant", str(variant), "--out", str(out)]) == 2
    assert "v2_open_yard_nav (18" in capsys.readouterr().err


def test_a_run_that_never_started_is_no_run(tmp_path, capsys):
    # the whole-branch review's C1: the container was down (exit 1, no log): no result, and the table is refused
    base = make_set(tmp_path, "f2_25_1_perc", [YARD])
    variant = make_set(tmp_path, "b5_perc", [YARD], never_started={(YARD, 3), (YARD, 4)})
    assert len(tables.load(variant)[YARD]) == 18
    out = tmp_path / "pair.md"
    assert tables.main(["pair", "--base", str(base), "--variant", str(variant), "--out", str(out)]) == 2
    assert "v2_open_yard_nav (18" in capsys.readouterr().err


def test_a_run_set_that_is_not_the_matrixs_is_incomplete(tmp_path, capsys):
    # Task 5 review I2: a rehearsal restricted with --cells, or another seed count, is no table of record
    base = make_set(tmp_path, "f2_25_1_perc", [YARD], of_record=False)
    variant = make_set(tmp_path, "b5_perc", [YARD], of_record=False)
    out = tmp_path / "pair.md"
    assert tables.main(["pair", "--base", str(base), "--variant", str(variant), "--out", str(out)]) == 2
    assert "1 of the matrix's 43 cells" in capsys.readouterr().err
    more = make_set(tmp_path / "more", "f2_25_1_perc", [YARD], seeds=25, skip={(YARD, s) for s in range(1, 6)})
    assert tables.main(["pair", "--base", str(more), "--variant", str(variant), "--out", str(out)]) == 2
    assert "seeds 1-25" in capsys.readouterr().err
    assert tables.main(["pair", "--base", str(base), "--variant", str(variant), "--out", str(out),
                        "--allow-incomplete"]) == 0
    text = out.read_text()
    assert "not a table of record" in text and "1 of the matrix's 43 cells" in text  # named in the caption


def test_expected_no_plan_met_is_not_reached(tmp_path):
    refused = lambda seed, cell: baseline(seed, cell, status="aborted", error_code=207, path_m=0.0)  # noqa: E731
    run_dir = make_baseline(tmp_path, "b1", [DOOR], fill=refused)
    by_cell = tables.load(run_dir)
    assert tables.expected(DOOR, "b1") == "no_plan"
    row = tables.cell_row(by_cell[DOOR], tables.expected(DOOR, "b1"))
    assert (row["reached"], row["met"], row["n"]) == (0, 20, 20) and row["ends"] == {"no plan": 20}


def test_blocked_meets_f2s_expectation_at_the_worker_that_stays(tmp_path):
    held = lambda seed, cell: in_process(seed, cell, reached=False, blocked=1 if seed != 3 else 0)  # noqa: E731
    by_cell = tables.load(make_set(tmp_path, "f2_25_1_perc", [STAYS], fill=held))
    assert tables.expected(STAYS, "f2") == "blocked" and tables.expected(STAYS, "b5") == "not_reached"
    row = tables.cell_row(by_cell[STAYS], "blocked")
    assert (row["reached"], row["met"]) == (0, 19)  # seed 3 held without a report: not what the scenario allows F2
    # B5 alone cannot report: any end short of the goal meets its "not_reached"; reaching does not
    assert tables.cell_row(runs(STAYS, set()), "not_reached")["met"] == 20
    assert tables.cell_row(runs(STAYS, {1, 2}), "not_reached")["met"] == 18
    refused = tables.load(make_baseline(tmp_path, "b1", [YARD], seeds=1, fill=lambda seed, cell: baseline(
        seed, cell, status="aborted", error_code=208, path_m=0.0)))[YARD]
    assert refused[0].outcome == "no_plan" and tables.met(refused[0], "not_reached")  # a refusal is short of the goal
    assert not tables.met(refused[0], "blocked") and not tables.met(refused[0], "reached")


def test_an_invalid_baseline_run_keeps_its_last_attempt_and_meets_nothing(tmp_path):
    stalled = baseline(2, YARD, stalls=1)
    attempts = {(YARD, 2): [stalled, None, baseline(2, YARD)],                       # valid at the third attempt
                (YARD, 5): [stalled, stalled, dict(stalled, task={"status": "aborted"})],  # never valid
                (YARD, 7): [stalled, stalled]}                                       # a rerun is still owed: no run yet
    by_cell = tables.load(make_baseline(tmp_path, "b1", [YARD], attempts=attempts))
    two, five = ([r for r in by_cell[YARD] if r.seed == s][0] for s in (2, 5))
    assert two.reached and two.valid
    assert not five.reached and not five.valid and five.end_state == "invalid (stalled)"
    assert 7 not in [r.seed for r in by_cell[YARD]]
    row = tables.cell_row(by_cell[YARD], "reached")
    assert (row["reached"], row["n"], row["met"]) == (18, 19, 18)
    assert tables.cell_row([five], "not_reached")["met"] == 0  # a spoiled run shows nothing about the scenario


def test_cell_row_reads_clearance_time_and_contacts():
    cell = runs(YARD, ALL - {4}, contact={2, 9})
    cell[0] = cell[0]._replace(clearance_m=0.031, time_s=50.0)
    cell[3] = cell[3]._replace(time_s=999.0)  # not reached: its time is no time to the goal
    row = tables.cell_row(cell, "reached")
    assert row["contact"] == 2 and row["clearance_m"] == 0.031 and row["time_s"] == 30.0 and row["ends"] == {"timeout": 1}
    assert [round(x, 3) for x in row["wilson"]] == [0.764, 0.991]
    late = [r if r.reached else r._replace(time_s=480.0) for r in runs(YARD, {1, 2, 3})]  # most ran out of time
    assert tables.cell_row(late, "reached")["time_s"] == 30.0


# ---- a table of record

def test_a_cell_with_19_runs_is_refused_without_the_flag(tmp_path, capsys):
    base = make_set(tmp_path, "f2_25_1_perc", [YARD, GAP])
    variant = make_set(tmp_path, "b5_perc", [YARD, GAP], skip={(GAP, 20)})
    out = tmp_path / "pair.md"
    arguments = ["pair", "--base", str(base), "--variant", str(variant), "--out", str(out)]
    assert tables.main(arguments) == 2
    assert "e3_gap_straight_1 (19" in capsys.readouterr().err and not out.exists()
    assert tables.main(arguments + ["--allow-incomplete"]) == 0
    assert "not a table of record" in out.read_text()


def test_a_rehearsal_with_two_seeds_is_incomplete(tmp_path, capsys):
    base = make_set(tmp_path, "f2_25_1_perc", [YARD], seeds=2)
    variant = make_set(tmp_path, "b5_perc", [YARD], seeds=2)
    assert tables.main(["pair", "--base", str(base), "--variant", str(variant), "--out", str(tmp_path / "p.md")]) == 2
    assert "seeds 1-2, the matrix has 1-20" in capsys.readouterr().err


def test_the_caption_names_host_tag_and_seeds(tmp_path):
    base = make_set(tmp_path, "f2_25_1_perc", [YARD])
    variant = make_set(tmp_path, "b5_perc", [YARD])
    out = tmp_path / "pair.md"
    assert tables.main(["pair", "--base", str(base), "--variant", str(variant), "--out", str(out)]) == 0
    text = out.read_text()
    for needle in ("AMD Ryzen 7 7800X3D", "Ubuntu 24.04", manifest.TAG, "seeds 1-20", "f2_25_1_perc", "b5_perc"):
        assert needle in text, needle
    assert "not a table of record" not in text


def test_two_builds_in_one_table_are_refused(tmp_path, capsys):
    # the whole-branch review's I1: the tag is a constant; the binary and the source tree say what ran
    base = make_set(tmp_path, "f2_25_1_perc", [YARD])
    out = tmp_path / "pair.md"
    for build in ({"binary_sha256": "b2"}, {"source_tree": "t2"}):
        variant = make_set(tmp_path / next(iter(build.values())), "b5_perc", [YARD], build=build)
        assert tables.main(["pair", "--base", str(base), "--variant", str(variant), "--out", str(out)]) == 2
        assert "two builds" in capsys.readouterr().err and not out.exists()
    # --allow-incomplete shows a table, it does not mix builds
    assert tables.main(["pair", "--base", str(base), "--variant", str(variant), "--out", str(out),
                        "--allow-incomplete"]) == 2


def test_a_run_set_made_with_uncommitted_sources_is_no_table_of_record(tmp_path, capsys):
    base = make_set(tmp_path, "f2_25_1_perc", [YARD], build={"source_dirty": True})
    variant = make_set(tmp_path, "b5_perc", [YARD], build={"source_dirty": True})
    out = tmp_path / "pair.md"
    assert tables.main(["pair", "--base", str(base), "--variant", str(variant), "--out", str(out)]) == 2
    assert "uncommitted" in capsys.readouterr().err


def test_the_caption_names_the_build(tmp_path):
    base = make_set(tmp_path, "f2_25_1_perc", [YARD])
    variant = make_set(tmp_path, "b5_perc", [YARD])
    out = tmp_path / "pair.md"
    assert tables.main(["pair", "--base", str(base), "--variant", str(variant), "--out", str(out)]) == 0
    assert "commit c0ffee12" in out.read_text()


def test_a_run_set_under_other_options_or_configurations_is_no_table_of_record(tmp_path, capsys):
    # the whole-branch review's M2: the matrix's run set is its options and its configurations too
    base = make_set(tmp_path, "f2_25_1_perc", [YARD])
    out = tmp_path / "pair.md"
    other = make_set(tmp_path / "options", "b5_perc", [YARD], options={"variant": "another"})
    assert tables.main(["pair", "--base", str(base), "--variant", str(other), "--out", str(out)]) == 2
    assert "b5_perc: variant" in capsys.readouterr().err
    stale = make_set(tmp_path / "config", "b5_perc", [YARD], sha256={"b5": "0" * 64})
    assert tables.main(["pair", "--base", str(base), "--variant", str(stale), "--out", str(out)]) == 2
    assert "b5_perc: another b5" in capsys.readouterr().err


def test_two_hosts_in_one_table_are_refused(tmp_path, capsys):
    base = make_set(tmp_path / "pc", "f2_25_1_perc", [YARD])
    variant = make_set(tmp_path / "mac", "b5_perc", [YARD], host=MAC)
    out = tmp_path / "pair.md"
    assert tables.main(["pair", "--base", str(base), "--variant", str(variant), "--out", str(out)]) == 2
    assert "two hosts" in capsys.readouterr().err and not out.exists()
    # the same processor under another operating system is another host (the manifest's compared facts)
    windows = make_set(tmp_path / "wsl", "b5_perc", [YARD], host=dict(HOST, os="Ubuntu 24.04 (WSL2)", wsl="2"))
    assert tables.main(["pair", "--base", str(base), "--variant", str(windows), "--out", str(out)]) == 2
    assert "two hosts" in capsys.readouterr().err


# ---- pairs

def test_pairs_are_for_in_process_run_sets(tmp_path, capsys):
    base = make_set(tmp_path, "f2_25_1_perc", [YARD])
    ros = make_baseline(tmp_path, "b1", [YARD])
    assert tables.main(["pair", "--base", str(base), "--variant", str(ros), "--out", str(tmp_path / "p.md")]) == 2
    assert "unpaired" in capsys.readouterr().err


def test_a_pair_with_one_side_missing_is_dropped_and_counted():
    base = {YARD: runs(YARD, ALL)}
    variant = {YARD: [r for r in runs(YARD, ALL - {1, 2, 3, 4, 5, 6}) if r.seed != 20]}
    kept, dropped = tables.pairs(base, variant)
    assert len(kept) == 19 and dropped == 1
    row = tables.pair_row(kept)
    assert (row["n"], row["base_reached"], row["variant_reached"], row["b"], row["c"]) == (19, 19, 13, 6, 0)
    assert row["p"] == pytest.approx(0.03125)


def test_a_cell_only_one_side_runs_is_no_pair():
    kept, dropped = tables.pairs({YARD: runs(YARD, ALL), GAP: runs(GAP, ALL)}, {YARD: runs(YARD, ALL)})
    assert len(kept) == 20 and dropped == 0  # the variant's cells are the table's (an ablation runs a subset)


def test_the_time_median_uses_only_pairs_both_reached():
    base = {YARD: runs(YARD, ALL, time_s=30.0)}
    variant = {YARD: runs(YARD, ALL - {1, 2}, time_s=40.0)}
    base[YARD][0] = base[YARD][0]._replace(time_s=500.0)     # seed 1: the variant did not reach: out of the medians
    variant[YARD][1] = variant[YARD][1]._replace(time_s=900.0)  # seed 2: not reached on the variant's side
    row = tables.pair_row(tables.pairs(base, variant)[0])
    assert row["both"] == 18 and row["base_time_s"][0] == 30.0 and row["variant_time_s"][0] == 40.0
    assert row["base_time_s"][1] == 30.0 and row["variant_time_s"][2] == 40.0  # the interval's ends


def test_the_pair_table_is_per_set_with_holm(tmp_path):
    worse = lambda seed, cell: in_process(seed, cell, reached=cell == YARD or seed > 8)  # noqa: E731
    base = make_set(tmp_path, "f2_25_1_perc", [YARD, GAP])
    variant = make_set(tmp_path, "b5_perc", [YARD, GAP], fill=worse)
    out = tmp_path / "pair.md"
    assert tables.main(["pair", "--base", str(base), "--variant", str(variant), "--out", str(out)]) == 0
    text = out.read_text()
    core = [line for line in text.splitlines() if line.startswith("| core")][0]
    tight = [line for line in text.splitlines() if line.startswith("| tightness")][0]
    assert "20/20" in core and "| 0 | 0 |" in core and "1.000" in core
    assert "12/20" in tight and "| 8 | 0 |" in tight and "0.0078" in tight and "0.0156" in tight  # Holm over two rows
    # design 5.8: the effect and its interval first, the p-values after them
    assert "-0.40 [-0.60, -0.13]" in tight and tight.index("-0.40 [") < tight.index("0.0078")
    assert "+0.00 [-0.13, +0.13]" in core


# ---- unpaired, transfer

def test_a_pair_table_without_a_pair_has_a_row_of_none(tmp_path):
    # the Mac's dry run: the two run sets ran no cell in common
    base = make_set(tmp_path, "f2_25_1_perc", [YARD], seeds=1)
    variant = make_set(tmp_path, "b5_perc", [GAP], seeds=1)
    out = tmp_path / "pair.md"
    assert tables.main(["pair", "--base", str(base), "--variant", str(variant), "--out", str(out),
                        "--allow-incomplete"]) == 0
    assert "| all sets | f2_25_1_perc / b5_perc | 0 | 0/0 | 0/0 | - |" in out.read_text()


def test_unpaired_is_fishers_test_per_set(tmp_path):
    half = lambda seed, cell: baseline(seed, cell, status="succeeded" if seed > 10 else "aborted")  # noqa: E731
    a = make_baseline(tmp_path, "b1", [YARD], fill=half)
    b = make_set(tmp_path, "f2_25_1_perc", [YARD])
    out = tmp_path / "unpaired.md"
    assert tables.main(["unpaired", "--a", str(a), "--b", str(b), "--out", str(out)]) == 0
    text = out.read_text()
    assert "10/20" in text and "20/20" in text and "Fisher" in text and "0.0004" in text
    assert "+0.50 [+0.24, +0.70]" in text and text.index("+0.50 [") < text.index("0.0004")


def test_unpaired_sets_a_mission_against_its_navigate_cell(tmp_path):
    a = make_baseline(tmp_path, "b3", ["v2_door_105_mission", "v2_through_building_mission"])
    b = make_set(tmp_path, "f2_25_1_perc", [DOOR, YARD])
    out = tmp_path / "unpaired.md"
    assert tables.main(["unpaired", "--a", str(a), "--b", str(b), "--out", str(out)]) == 0
    rows = [line for line in out.read_text().splitlines() if line.startswith("| missions")]
    assert len(rows) == 1 and "| 20/20 | 20/20 |" in rows[0]  # the door mission against v2_door_105_nav alone


def test_transfer_flags_a_group_that_differs(tmp_path):
    assert [tables.group_of(c) for c in run_matrix.PROBE_CELLS] == ["doors"] * 3 + ["gaps"] * 2 + ["beams"] * 2 + [
        "workers"] * 2 + ["tilted"] * 2  # review I3: the R4 and store-room cells are door cells
    cells = ["e3_gap_straight_3", "e3_gap_turn_3", "tilt_beam_nav"]
    weak = lambda seed, cell: in_process(seed, cell, reached=not cell.startswith("e3_gap") or seed > 6)  # noqa: E731
    mac = make_set(tmp_path / "mac", "probe_f2_perc", cells, host=MAC)
    pc = make_set(tmp_path / "pc", "probe_f2_perc", cells, fill=weak)
    out = tmp_path / "transfer.md"
    assert tables.main(["transfer", "--mac", str(mac), "--pc", str(pc), "--out", str(out)]) == 1  # a difference
    text = out.read_text()
    gaps = [line for line in text.splitlines() if line.startswith("| gaps")][0]
    tilted = [line for line in text.splitlines() if line.startswith("| tilted")][0]
    assert "40/40" in gaps and "28/40" in gaps and "DIFFERS" in gaps and "DIFFERS" not in tilted
    assert "Apple M4" in text and "AMD Ryzen 7 7800X3D" in text
    same = make_set(tmp_path / "pc2", "probe_f2_perc", cells)
    assert tables.main(["transfer", "--mac", str(mac), "--pc", str(same), "--out", str(out)]) == 0
    # contact runs (the user's ruling of 2026-12-11): flagged at Fisher p < 0.05 like the goals; one contact run more
    # on a host is likely by chance (p = 1.0) and is named, not flagged
    touched = lambda seed, cell: in_process(seed, cell, contacts=int(seed == 1 and cell == "tilt_beam_nav"))  # noqa: E731
    contact = make_set(tmp_path / "pc3", "probe_f2_perc", cells, fill=touched)
    assert tables.main(["transfer", "--mac", str(mac), "--pc", str(contact), "--out", str(out)]) == 0
    text = out.read_text()
    assert "DIFFERS" not in text and "Contact runs differ without a flag in: tilted (0 against 1, p 1.000)" in text
    many = lambda seed, cell: in_process(seed, cell, contacts=int(seed <= 6 and cell == "tilt_beam_nav"))  # noqa: E731
    contact = make_set(tmp_path / "pc5", "probe_f2_perc", cells, fill=many)
    assert tables.main(["transfer", "--mac", str(mac), "--pc", str(contact), "--out", str(out)]) == 1  # 0/20 against 6/20
    assert "DIFFERS" in [line for line in out.read_text().splitlines() if line.startswith("| tilted")][0]
    other = make_set(tmp_path / "pc4", "f2_25_1_perc", cells)
    assert tables.main(["transfer", "--mac", str(mac), "--pc", str(other), "--out", str(out)]) == 2  # one run set, two hosts


# ---- the candidates' rule (design 5.3)

def candidate(passes=True, core=ALL, tight=ALL, contact=()):
    side = {YARD: runs(YARD, core), GAP: runs(GAP, tight, contact=contact)}
    return {"passes": passes, "runs": {"given": side, "perceived": side}}


WEAK = ALL - {1, 2, 3, 4, 5, 6, 7, 8}  # 12 of 20: against 20 of 20 the exact McNemar p is 0.0078


def test_the_rate_is_taken_when_it_holds_its_limit_and_is_not_worse():
    # the user's ruling of 2026-12-11: 5 Hz is the design rate; it need not be shown better, only not worse
    tag = candidate(tight=WEAK)
    take = lambda changed: tables.taken(tag, changed, needs_benefit=False)  # noqa: E731
    assert take(candidate())[0] and any("better in tightness" in r for r in take(candidate())[1])
    assert take(candidate(tight=WEAK))[0]                                        # equal: taken
    assert not take(candidate(passes=False))[0]                                  # the timing limit missed
    ok, why, _ = tables.taken(candidate(), candidate(tight=WEAK), needs_benefit=False)
    assert not ok and any("worse in tightness" in r for r in why)                # Holm p 0.031 in both conditions
    # a set's loss that does not survive the correction over the sets and conditions, and that another set's gain
    # makes up for over all sets, is no veto, and is named
    ok, why, _ = tables.taken(candidate(core=ALL - {15, 16, 17, 18, 19, 20}), candidate(tight=ALL - {1, 2, 3, 4, 5, 6}),
                              needs_benefit=False)
    assert ok and any("fewer goals reached in tightness" in r and "0.0312" in r and "no veto" in r for r in why)
    assert any("better in core" in r for r in why)
    # Holm, not Bonferroni: 7 and 8 runs lost in two sets (p 0.0156 and 0.0078, four rows) are both vetoes
    ok, why, _ = tables.taken(candidate(), candidate(core=ALL - set(range(1, 8)), tight=ALL - set(range(1, 9))),
                              needs_benefit=False)
    assert not ok and any("worse in core" in r for r in why)
    # contact runs: one more is named and no veto; significantly more (6 against 0: p 0.031) is one
    ok, why, _ = take(candidate(tight=WEAK, contact={3}))
    assert ok and any("more contact runs in tightness" in r and "1 against 0" in r and "no veto" in r for r in why)
    ok, why, _ = take(candidate(tight=WEAK, contact={1, 2, 3, 4, 5, 6}))
    assert not ok and any("more contact runs in tightness" in r and "6 against 0" in r for r in why)
    # the pairs' contacts, not the totals: 10 against 16 of 20 with no pair the other way is p 0.031 (Fisher: 0.10)
    assert not tables.taken(candidate(contact=set(range(1, 11))), candidate(contact=set(range(1, 17))),
                            needs_benefit=False)[0]


def test_slightly_worse_in_every_set_is_worse():
    # the rule's review (I1): four runs lost in each set is no veto in any set (p 0.125 each) and eight lost over
    # all sets is one (p 0.0078): "not worse" is judged over all sets of a condition too
    ok, why, rows = tables.taken(candidate(), candidate(core=ALL - {1, 2, 3, 4}, tight=ALL - {1, 2, 3, 4}),
                                 needs_benefit=False)
    assert not ok and any("worse over all sets, given (32/40 against 40/40, p 0.0078)" in r for r in why)
    assert not any("worse in " in r for r in why)
    pooled = [r for r in rows if r["pooled"]]
    assert [(r["set"], r["condition"], r["b"], r["c"]) for r in pooled] == [("all sets", "given", 8, 0),
                                                                           ("all sets", "perceived", 8, 0)]
    # fewer goals over all sets without significance is not worse: two runs lost in each set (p 0.125 over all)
    assert tables.taken(candidate(), candidate(core=ALL - {1, 2}, tight=ALL - {1, 2}), needs_benefit=False)[0]
    # contact runs the same way: three more in each set (p 0.25 each), six more over all sets (p 0.031)
    def touched(contact):
        side = {YARD: runs(YARD, ALL, contact=contact), GAP: runs(GAP, ALL, contact=contact)}
        return {"passes": True, "runs": {"given": side, "perceived": side}}
    ok, why, _ = tables.taken(touched(()), touched({1, 2, 3}), needs_benefit=False)
    assert not ok and any("more contact runs over all sets, given (6 against 0" in r for r in why)
    assert tables.taken(touched(()), touched({1, 2}), needs_benefit=False)[0]
    # no pair at all is no evidence of "not worse" (M4)
    empty = {"passes": True, "runs": {"given": {}, "perceived": {}}}
    ok, why, _ = tables.taken(candidate(), empty, needs_benefit=False)
    assert not ok and any("no pairs" in r for r in why)


def test_four_workers_need_a_benefit():
    tag = candidate(tight=WEAK)
    assert tables.taken(tag, candidate())[0]                                     # better in the tightness set
    assert not tables.taken(tag, candidate(tight=WEAK))[0]                       # equal: one worker stays
    assert not tables.taken(tag, candidate(tight=WEAK | {1}))[0]                 # one more run: no evidence
    assert not tables.taken(candidate(core=ALL, tight=WEAK), candidate(core=WEAK))[0]   # better in one, worse in one
    assert tables.taken(tag, candidate(contact={3}))[0]                          # one more contact run: named, no veto
    assert not tables.taken(tag, candidate(passes=False))[0]                     # the timing limit missed
    # "better" is not adjusted: six runs gained in one set (p 0.031; Holm 0.125) are a gain
    assert tables.taken(candidate(tight=ALL - {1, 2, 3, 4, 5, 6}), candidate())[0]
    # the rule's review (I2): a gain in one set with as many runs lost in another is no net gain
    ok, why, _ = tables.taken(candidate(core=ALL - {15, 16, 17, 18, 19, 20}), candidate(tight=ALL - {1, 2, 3, 4, 5, 6}))
    assert not ok and any("no net gain" in r and "12 gained, 12 lost" in r for r in why)
    reasons = tables.taken(candidate(core=ALL, tight=WEAK),
                           candidate(core=WEAK, passes=False, contact={1, 2, 3, 4, 5, 6}))[1]
    assert any("timing limit" in r for r in reasons) and any("worse" in r and "core" in r for r in reasons)
    assert any("contact" in r and "tightness" in r for r in reasons)


def test_the_comparison_has_holms_p_over_the_sets_and_conditions():
    rows = tables.compare(candidate(), candidate(tight=WEAK))
    assert [(r["set"], r["condition"]) for r in rows] == [
        ("core", "given"), ("tightness", "given"), ("all sets", "given"),
        ("core", "perceived"), ("tightness", "perceived"), ("all sets", "perceived")]
    assert all(r["holm"] is None for r in rows if r["pooled"])  # the rows over all sets are outside Holm's family
    tight = [r for r in rows if r["set"] == "tightness"]
    assert all(abs(r["p"] - 0.0078125) < 1e-9 for r in tight)
    assert sorted(round(r["holm"], 4) for r in tight) == [0.0312, 0.0312]  # 4 p and then max(3 p, 4 p)
    assert all(r["holm"] == 1.0 for r in rows if r["set"] == "core")
    contact = tables.compare(candidate(contact={1, 2}), candidate(contact={2, 3, 4}))[1]
    assert (contact["contact_b"], contact["contact_c"]) == (1, 2) and contact["contact_p"] == 1.0


def test_the_rule_judges_the_rate_before_parallel_seeds():
    # 5 Hz is better than the tag; at 2.5 Hz four workers would be better too, at 5 Hz they add nothing
    result = tables.rule({"25_1": candidate(tight=WEAK), "25_4": candidate(), "50_1": candidate(),
                          "50_4": candidate()})
    assert result["profile"] == "50_1" and len(result["steps"]) == 2
    assert "rate" in result["steps"][0] and "parallel_seeds" in result["steps"][1]
    assert [title for title, _ in result["comparisons"]] == ["5 Hz against 2.5 Hz, one seed worker",
                                                             "four seed workers against one, 5 Hz"]
    assert "no set and not over all sets" in result["steps"][1] or "better in no set" in result["steps"][1]
    # 5 Hz equal to the tag: taken (the design rate, not worse); four workers are then judged at 5 Hz
    assert tables.rule({"25_1": candidate(tight=WEAK), "25_4": candidate(), "50_1": candidate(tight=WEAK),
                        "50_4": candidate()})["profile"] == "50_4"
    assert tables.rule({name: candidate() for name in ("25_1", "25_4", "50_1", "50_4")})["profile"] == "50_1"
    # 5 Hz worse than the tag: 2.5 Hz stays, and four workers are judged there
    assert tables.rule({"25_1": candidate(), "25_4": candidate(), "50_1": candidate(tight=WEAK),
                        "50_4": candidate()})["profile"] == "25_1"
    assert tables.rule({"25_1": candidate(tight=WEAK), "25_4": candidate(), "50_1": candidate(core=WEAK, tight=WEAK),
                        "50_4": candidate()})["profile"] == "25_4"
    # at 2.5 Hz four workers against one is the comparison with the tag: 5 Hz with four workers is not asked
    result = tables.rule({"25_1": candidate(tight=WEAK), "25_4": candidate(), "50_1": candidate(core=WEAK, tight=WEAK),
                          "50_4": candidate(core=WEAK)})
    assert result["profile"] == "25_4" and len(result["comparisons"]) == 2


def test_the_rule_judges_the_rate_at_four_workers_when_5hz_misses_its_limit_with_one():
    result = tables.rule({"25_1": candidate(tight=WEAK), "25_4": candidate(tight=WEAK),
                          "50_1": candidate(passes=False), "50_4": candidate()})
    assert result["profile"] == "50_4"
    stays = tables.rule({"25_1": candidate(tight=WEAK), "25_4": candidate(tight=WEAK),
                         "50_1": candidate(passes=False), "50_4": candidate(passes=False)})
    assert stays["profile"] == "25_1"


def test_5hz_at_four_is_taken_when_it_is_worse_than_neither_reference():
    # 5 Hz misses its limit with one worker. At four it is judged against 2.5 Hz at four and against the tag (four
    # workers would then stand): not worse than either is enough (the user's ruling of 2026-12-11)
    result = tables.rule({"25_1": candidate(), "25_4": candidate(core=WEAK), "50_1": candidate(passes=False),
                          "50_4": candidate()})
    assert result["profile"] == "50_4" and "the tag" in result["steps"][0]
    # equal to both: taken (5 Hz is the design rate)
    assert tables.rule({"25_1": candidate(), "25_4": candidate(), "50_1": candidate(passes=False),
                        "50_4": candidate()})["profile"] == "50_4"
    # both references count: worse than 2.5 Hz at four, equal to the tag: 2.5 Hz stays (and four workers are better there)
    assert tables.rule({"25_1": candidate(core=WEAK), "25_4": candidate(), "50_1": candidate(passes=False),
                        "50_4": candidate(core=WEAK)})["profile"] == "25_4"
    # worse than the tag: 2.5 Hz stays, although it equals 2.5 Hz at four
    result = tables.rule({"25_1": candidate(), "25_4": candidate(core=WEAK), "50_1": candidate(passes=False),
                          "50_4": candidate(core=WEAK)})
    assert result["profile"] == "25_1" and "2.5 Hz stays" in result["steps"][0]


def test_four_workers_at_5hz_are_judged_against_the_tag_too():
    # the rule's review (I3): "not worse" does not chain. 5 Hz at one worker is not worse than the tag, four workers
    # are not worse than one at 5 Hz and better in a set; against the tag they lose half the core
    # (2.5 Hz at four workers loses the same half: it is not the reference here)
    step = {"25_1": candidate(tight=ALL - set(range(1, 13))), "25_4": candidate(core=ALL - set(range(1, 11))),
            "50_1": candidate(core=ALL - {1, 2, 3, 4, 5}, tight=ALL - {1, 2, 3, 4, 5, 6}),
            "50_4": candidate(core=ALL - set(range(1, 11)))}
    assert tables.taken(step["25_1"], step["50_1"], needs_benefit=False)[0]
    assert tables.taken(step["50_1"], step["50_4"])[0] and not tables.taken(step["25_1"], step["50_4"], needs_benefit=False)[0]
    result = tables.rule(step)
    assert result["profile"] == "50_1" and "the tag" in result["steps"][1] and "worse in core" in result["steps"][1]
    assert [title for title, _ in result["comparisons"]] == [
        "5 Hz against 2.5 Hz, one seed worker", "four seed workers against one, 5 Hz",
        "5 Hz with four seed workers against the tag (2.5 Hz, one)"]
    # not worse than the tag: four workers at 5 Hz stand, and the comparison is shown
    result = tables.rule({"25_1": candidate(tight=WEAK), "25_4": candidate(), "50_1": candidate(tight=WEAK),
                          "50_4": candidate()})
    assert result["profile"] == "50_4" and len(result["comparisons"]) == 3
    # against the tag "not worse" is enough: four workers better than one at 5 Hz and equal to the tag stand
    late = {15, 16, 17, 18, 19, 20}
    result = tables.rule({"25_1": candidate(core=ALL - late), "25_4": candidate(),
                          "50_1": candidate(tight=ALL - {1, 2, 3, 4, 5, 6}), "50_4": candidate(core=ALL - (late - {20}))})
    assert result["profile"] == "50_4" and "four workers stand" in result["steps"][1]


def test_the_rule_needs_the_tags_runs():
    with pytest.raises(ValueError, match="25_1"):
        tables.rule({"25_1": {"passes": True, "runs": None}, "25_4": candidate(), "50_1": candidate(),
                     "50_4": candidate()})


def test_a_candidate_that_missed_its_limit_needs_no_runs():
    result = tables.rule({"25_1": candidate(), "25_4": candidate(), "50_1": {"passes": False, "runs": None},
                          "50_4": {"passes": False, "runs": None}})
    assert result["profile"] == "25_1"


def test_the_rule_stops_when_the_tags_candidate_misses_its_limit():
    with pytest.raises(ValueError, match="25_1"):
        tables.rule({"25_1": candidate(passes=False), "25_4": candidate(), "50_1": candidate(), "50_4": candidate()})


# ---- the main tables

def test_the_main_tables_set_the_missions_beside_their_navigate_cells(tmp_path):
    root, out = tmp_path / "runs", tmp_path / "tables"
    for name in ("f2_25_1_given", "f2_25_1_perc", "b5_given", "b5_perc"):
        make_set(root, name, [YARD, DOOR, "v2_scaffold_tunnel_nav"], seeds=2)
    refused = lambda seed, cell: (baseline(seed, cell) if cell == YARD  # noqa: E731
                                  else baseline(seed, cell, status="aborted", error_code=207, path_m=0.0))
    for name in ("b1", "b2"):
        make_baseline(root, name, [YARD, DOOR], seeds=2, fill=refused)
    for name in ("b3", "b4"):
        make_baseline(root, name, ["v2_door_105_mission", "v2_through_building_mission"], seeds=2)
    arguments = ["main", "--matrix", str(tables.ROOT / run_matrix.MATRIX), "--profile", "25_1", "--root", str(root),
                 "--out", str(out)]
    assert tables.main(arguments) == 2  # two seeds, four run sets missing: no table of record
    assert tables.main(arguments + ["--allow-incomplete"]) == 0
    core = (out / "main_core.md").read_text()
    assert "| v2_open_yard_nav | F2, perceived | 2/2 |" in core and "| v2_door_105_nav | B1 | 0/2 |" in core
    door_b1 = [line for line in core.splitlines() if line.startswith("| v2_door_105_nav | B1 ")][0]
    assert "| no_plan | 2 |" in door_b1 and "no plan 2" in door_b1
    assert "mission" not in core.split("\n\n")[2]  # the core table's rows are the navigate cells
    assert "not a table of record" in core and "f2_25_1_perc" in core
    missions = (out / "main_missions.md").read_text()
    assert "v2_door_105_nav" in missions.split("\n\n")[1]  # the caption says whose rows stand beside B3 and B4
    assert "| v2_door_105_mission | B3 | 2/2 |" in missions
    assert "| v2_door_105_mission | F2, perceived (v2_door_105_nav) | 2/2 |" in missions
    through = [line for line in missions.splitlines() if line.startswith("| v2_through_building_mission")]
    assert len(through) == 2  # B3 and B4 alone
    summary = (out / "main_summary.md").read_text()
    assert "| core | F2, perceived | 6/6 |" in summary and "| core | B1 | 2/4 |" in summary
    csv = (out / "main_core.csv").read_text().splitlines()
    assert csv[0].startswith("set,cell,method,") and any(line.startswith("core,v2_door_105_nav,B1,") for line in csv)
    assert "no worker policy" in (out / "main_workers.md").read_text()
    assert "| pooled (3 cells) | F2, perceived | 6/6 |" in core and "| pooled (2 cells) | B1 | 2/4 |" in core
    assert csv[0].split(",")[11:14] == ["contact_runs", "contact_wilson_low", "contact_wilson_high"]


def test_the_csv_keeps_the_sign_of_a_clearance(tmp_path, capsys):
    # Task 5 review C1: a contact run's clearance is negative
    root, out = tmp_path / "runs", tmp_path / "tables"
    touched = lambda seed, cell: in_process(seed, cell, clearance=-0.0333 if seed == 1 else 0.1, contacts=int(seed == 1))  # noqa: E731
    make_set(root, "f2_25_1_perc", [YARD], seeds=2, fill=touched)
    assert tables.main(["main", "--profile", "25_1", "--root", str(root), "--out", str(out), "--allow-incomplete"]) == 0
    assert "| -0.033 |" in (out / "main_core.md").read_text()
    row = [line for line in (out / "main_core.csv").read_text().splitlines() if line.startswith("core,v2_open_yard_nav,F2,")][0]
    assert ",-0.0333," in row and ",1,0.0945,0.9055," in row  # one contact run of two, with its interval
    capsys.readouterr()
    assert tables.main(["main", "--profile", "50_4", "--root", str(root), "--out", str(out)]) == 2
    assert "the matrix's profile is 25_1" in capsys.readouterr().err


# ---- the candidates' table

def timing_set(root, profile, suffix, solve_s, cap_s, pin="2-7"):
    name = f"t_f2_{profile}_{suffix}"
    run_dir = root / "timing" / name
    run_set = dict(run_sets.run_set_of(name), cells=[YARD], seeds=1)  # the tests' matrix: one run is the whole set
    MATRIX[name] = run_set
    write_manifest(run_dir, run_set)
    record = json.loads((run_dir / manifest.NAME).read_text())
    (run_dir / manifest.NAME).write_text(json.dumps(dict(record, jobs=1, pinning=pin)))
    d = run_dir / "v2_open_yard_nav-f2-realistic-lattice-s1"
    d.mkdir()
    (d / "summary.json").write_text(json.dumps({"cell": YARD, "seed": 1, "reached": True}))
    (d / "timing.json").write_text(json.dumps({"f2_solve_s": [solve_s] * 10, "medium_cap_s": cap_s}))
    return run_dir


def test_the_candidates_table_applies_the_rule(tmp_path, capsys):
    root, out = tmp_path / "runs", tmp_path / "candidates.md"
    weak = lambda seed, cell: in_process(seed, cell, reached=cell == YARD or seed > 8,  # noqa: E731
                                         contacts=int(cell == GAP and seed == 1))
    timed = []
    for profile, cap in (("25_1", 0.28), ("25_4", 0.28), ("50_1", 0.14), ("50_4", 0.14)):
        for suffix in ("given", "perc"):
            timed.append(str(timing_set(root, profile, suffix, 0.12 if profile == "50_4" else 0.05, cap)))
            if profile != "50_4":  # it misses its limit (120 ms against 105): no outcome runs are needed
                make_set(root, f"f2_{profile}_{suffix}", [YARD, GAP], fill=weak if profile == "25_1" else in_process)
    assert tables.main(["candidates", "--timing"] + timed + ["--root", str(root), "--out", str(out)]) == 0
    text = out.read_text()
    assert "**The rule's result: 50_1**" in text and "| 50_4 | 120.0 | 105 | 140 |" in text and "MISSED" in text
    assert "| 25_1 | perceived | tightness | 12/20 |" in text and "better in tightness, given" in text
    # every difference the rule judged is printed (design 5.8: effects and intervals before the tests)
    assert "| 5 Hz against 2.5 Hz, one seed worker | tightness | given | 12/20 | 20/20 | +0.40 [" in text
    assert "| 5 Hz against 2.5 Hz, one seed worker | core | perceived | 20/20 | 20/20 | +0.00 [" in text
    assert "| 5 Hz against 2.5 Hz, one seed worker | all sets | given | 32/40 | 40/40 | +0.20 [" in text
    # the rows over all sets have no Holm p; the contact runs and the pairs with a contact on one side only
    compared = [line for line in text.splitlines() if line.startswith("| 5 Hz against 2.5 Hz, one seed worker |")]
    assert [line.split(" | ", 6)[-1] for line in compared if "| given |" in line] == [
        "1.000 | 1.000 | 0 / 0 | 0 / 0 | 1.000 |", "0.0078 | 0.0312 | 1 / 0 | 1 / 0 | 1.000 |",
        "0.0078 | - | 1 / 0 | 1 / 0 | 1.000 |"]
    # one condition's timing alone, or a passing candidate without runs: no result
    assert tables.main(["candidates", "--timing"] + timed[1:] + ["--root", str(root), "--out", str(out)]) == 2
    assert "t_f2_25_1_given" in capsys.readouterr().err
    assert tables.main(["candidates", "--timing"] + timed[1:] + ["--root", str(root), "--out", str(out),
                                                                "--allow-incomplete"]) == 0
    assert "The rule's result" not in out.read_text() and "cannot be applied" in out.read_text()
    # a timing run set short of its runs is no measurement of the limit
    capsys.readouterr()
    for summary in (root / "timing" / "t_f2_25_4_perc").glob("*/summary.json"):
        summary.unlink()
    assert tables.main(["candidates", "--timing"] + timed + ["--root", str(root), "--out", str(out)]) == 2
    assert "t_f2_25_4_perc: 0 of 1 timing runs" in capsys.readouterr().err


# ---- the tilt seeds

def test_the_tilt_table_counts_runs_and_cycles_with_a_tilt_seed(tmp_path, monkeypatch):
    run_dir = make_set(tmp_path, "f2_25_1_perc", ["tilt_beam_nav", YARD], seeds=3)
    names = tables.tilt_seed_names(manifest.read(run_dir)["run_set"])
    assert len(names) == 2 and all("wrist_1_joint" in name for name in names)

    def cycles(frames):  # the open yard's runs offer none; the tilted cell's seed 1 in two cycles, seed 2 in one
        cell, seed = frames
        offered = {("tilt_beam_nav", 1): [names[0], names[1]], ("tilt_beam_nav", 2): [names[0]]}.get((cell, seed), [])
        return [{"seeds": [{"name": "previous"}, {"name": name}]} for name in offered] + [{"seeds": [{"name": "fold"}]}]

    monkeypatch.setattr(tables.medium_diag, "frames_of",
                        lambda path: (path.parent.name.split("-f2-")[0], int(path.parent.name.rsplit("-s", 1)[1])))
    monkeypatch.setattr(tables.medium_diag, "cycles", cycles)
    for d in run_dir.iterdir():
        if d.is_dir():
            (d / "run.mmlog").write_text("")
    by_cell = tables.load(run_dir, tilt=True)
    assert sorted(r.tilt_seed_cycles for r in by_cell["tilt_beam_nav"]) == [0, 1, 2]
    out = tmp_path / "tilt.md"
    assert tables.main(["tilt", str(run_dir), "--out", str(out), "--allow-incomplete"]) == 0
    text = out.read_text()
    assert "| f2_25_1_perc | tilt_beam_nav | 2/3 | 3 |" in text and "| f2_25_1_perc | v2_open_yard_nav | 0/3 | 0 |" in text
    assert "solved" in text and "in turn" in text  # review I4: the log holds the seeds solved, not those admitted

    def broken(path):
        raise StopIteration  # a log of the eight magic bytes alone (review M11)

    monkeypatch.setattr(tables.medium_diag, "frames_of", broken)
    assert tables.tilt_cycles(run_dir / "tilt_beam_nav-f2-realistic-s1", names) is None
    notilt = make_set(tmp_path, "a14_notilt", ["tilt_beam_nav"], seeds=1)
    assert tables.tilt_seed_names(manifest.read(notilt)["run_set"]) == []


# ---- the whole-branch review's fixes

def test_a_baselines_contact_counts_up_to_its_tasks_end(tmp_path):
    # M5: the stack runs on (some 20 s) after the task until it is stopped; an in-process run ends at its goal
    def run(**more):
        return tables._run(YARD, 1, baseline(1, YARD, contacts=3, **more), "b1")
    during = {"first_contact_t": 60.0}
    after = {"first_contact_t": 80.0}
    task = {"status": "succeeded", "time_s": 36.0, "started_s": 32.0, "finished_s": 68.0}
    assert run().contact and run(**during).contact                       # no times on record: a contact
    assert run(task=task, **during).contact and not run(task=task, **after).contact
    assert not run(task=task, **after).clearance_late
    # the smallest clearance after the task's end is kept (a lower bound) and marked
    assert run(task=task, plant_min_clearance_t=70.0).clearance_late and run(task=task, plant_min_clearance_t=70.0).clearance_m == 0.2
    assert not run(task=task, plant_min_clearance_t=68.0).clearance_late
    # a run without a finished ground truth stays a contact run, whatever the times say
    unfinished = baseline(1, YARD, contacts=0, task=task, **after)
    unfinished["contacts"]["plant_truth_finished"] = False
    assert tables._run(YARD, 1, unfinished, "b1").contact
    # a mission: its end is its last step's, and only a drive's end is on record
    drive = {"type": "navigate", "status": "succeeded", "started_s": 30.0, "finished_s": 50.0}
    arm = {"type": "reconfigure", "time_s": 6.0}
    mission = lambda steps, **more: {"status": "succeeded", "total_time_s": 60.0, "steps": steps, **more}  # noqa: E731
    assert not run(task=mission([drive, arm, drive]), **after).contact
    assert run(task=mission([drive, arm]), **after).contact               # it ended in a step without a time
    assert run(task=mission([drive, arm, drive], failed_step=2, status="failed"), **after).contact
    # an in-process run is scored by its own summary, as before
    assert tables._run(YARD, 1, in_process(1, YARD, contacts=2, first_contact_t=99.0), "f2").contact


def test_the_caption_names_the_baselines_late_clearances_and_loop_rate_misses(tmp_path):
    task = {"status": "succeeded", "nav2_status": "succeeded", "error_code": 0, "path_length_m": 12.0, "time_s": 36.0,
            "started_s": 32.0, "finished_s": 68.0}
    fill = lambda seed, cell: baseline(seed, cell, task=task, plant_min_clearance_t=70.0 if seed <= 3 else 50.0,  # noqa: E731
                                       controller_log={"loop_rate_misses": 4 if seed == 9 else 0})
    a = make_baseline(tmp_path, "b1", [YARD], fill=fill)
    b = make_baseline(tmp_path, "b2", [YARD])
    out = tmp_path / "unpaired.md"
    assert tables.main(["unpaired", "--a", str(a), "--b", str(b), "--out", str(out)]) == 0
    text = out.read_text()
    assert "in 3 runs the smallest clearance fell after the task's end" in text
    assert "controller loop-rate misses in 1 of 20 valid runs (4 in all)" in text
    assert "controller loop-rate misses in 0 of 20 valid runs" in text and text.count("fell after the task's end") == 1


def test_the_median_time_has_its_bootstrap_interval(tmp_path):
    # M4 (design 5.8): time is a median with a bootstrap 95 % interval
    runs = [Run(YARD, seed, "reached", True, False, 0.1, 30.0 + seed, None, None, True) for seed in range(1, 21)]
    row = tables.cell_row(runs, "reached")
    median, low, high = tables.stats.median_ci([30.0 + seed for seed in range(1, 21)])
    assert row["time_s"] == median and row["time_ci"] == (low, high) and low < median < high
    assert f"| {median:.1f} ({low:.1f}-{high:.1f}) |" in tables._markdown(YARD, "F2", row)
    assert tables.cell_row([r._replace(reached=False, outcome="not_reached") for r in runs], "reached")["time_ci"] is None
    header = tables.CSV_HEADER.split(",")
    assert header[header.index("median_time_s") + 1:][:2] == ["median_time_low_s", "median_time_high_s"]
    source = {"method": "f2", "condition": "given"}
    line = tables._csv("core", YARD, source, "cell", row).split(",")
    assert line[header.index("median_time_low_s")] == f"{low:.2f}" and len(line) == len(header)


def test_pair_refuses_two_conditions_unless_asked(tmp_path, capsys):
    # M11: an ablation (perceived) against the given runs would change two things at once
    base = make_set(tmp_path, "f2_25_1_given", [YARD])
    variant = make_set(tmp_path, "f2_25_1_perc", [YARD])
    out = tmp_path / "pair.md"
    assert tables.main(["pair", "--base", str(base), "--variant", str(variant), "--out", str(out)]) == 2
    assert "two conditions" in capsys.readouterr().err and not out.exists()
    assert tables.main(["pair", "--base", str(base), "--variant", str(variant), "--out", str(out),
                        "--across-conditions"]) == 0


def test_a_baseline_run_set_of_record_carries_the_runners_factor(tmp_path):
    # the runner writes its real-time factor into the manifest's options (a condition of the directory): the matrix
    # has none there, and the run set is still the matrix's; the caption names the factor
    a = make_baseline(tmp_path, "b1", [YARD])
    b = make_baseline(tmp_path, "b2", [YARD])
    for run_dir in (a, b):
        record = json.loads((run_dir / manifest.NAME).read_text())
        record["run_set"]["options"] = ["--real-time-factor", "1.0"]
        (run_dir / manifest.NAME).write_text(json.dumps(record))
    out = tmp_path / "unpaired.md"
    assert tables.main(["unpaired", "--a", str(a), "--b", str(b), "--out", str(out)]) == 0
    text = out.read_text()
    assert "not a table of record" not in text and "B1: real-time factor 1.0;" in text
