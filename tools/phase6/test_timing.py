"""Phase 6 Task 3: the timing tables from the raw per-cycle samples (design 5.7)."""
import json

import pytest

import timing

RUN_SET = {"name": "t_f2_25_1_perc", "stage": "timing", "method": "f2", "condition": "perceived",
           "cells": ["v2_open_yard_nav", "v2_door_105_nav"], "seeds": 1, "variant": None, "options": [],
           "medium_config": None, "b5_config": None, "timing": True}


@pytest.fixture(autouse=True)
def matrix(monkeypatch):
    """The tests' matrix holds the tests' run set."""
    monkeypatch.setattr(timing, "matrix_run_set", lambda name: RUN_SET)


def run_dir(root, cell, seed=1, cap=0.28, f2=(0.05, 0.10), b5=(0.004, 0.006), cpu=30.0, sim=60.0, loadavg=0.4,
            solve=None, jobs=1, pin="2-7"):
    d = root / f"{cell}-f2-realistic-lattice-s{seed}"
    d.mkdir(parents=True)
    (d / "summary.json").write_text(json.dumps({"cell": cell, "seed": seed, "reached": True}))
    (d / "load.json").write_text(json.dumps({"loadavg": [loadavg, 0.3, 0.2], "jobs": jobs, "pin": pin}))
    solve = list(solve) if solve is not None else [0.002] * len(b5)
    (d / "timing.json").write_text(json.dumps({
        "b5": {"linearize_s": [0.001] * len(b5), "collision_s": [0.001] * len(b5), "setup_s": [0.0005] * len(b5),
               "solve_s": solve, "total_s": list(b5), "cycle_s": [x + 0.001 for x in b5]},
        "stop_check_s": [0.001] * len(b5), "f2_solve_s": list(f2), "f2_round_wall_s": [], "perception_s": [0.010, 0.040],
        "route_search_s": [0.002], "plant_step_s": [0.1, 0.1], "scan_cast_s": [0.05],
        "process": {"cpu_user_s": cpu - 1.0, "cpu_system_s": 1.0, "peak_rss_kb": 204800},
        "sim_time_s": sim, "medium_period_s": 0.4, "medium_cap_s": cap}))
    return d


def manifest_of(root, jobs=1, pinning="2-7", run_set=RUN_SET, **host):
    (root / "manifest.json").write_text(json.dumps({
        "run_set": run_set, "tag": "pipeline-frozen-2026-12-11", "jobs": jobs, "pinning": pinning,
        "host": dict({"cpu": "Test CPU 9000", "os": "Linux"}, **host), "build": {"commit": "abc"}, "sha256": {},
        "date": "2026-12-31T00:00:00Z"}))


def test_percentiles_of_a_known_series():
    p = timing.percentiles([i / 1000.0 for i in range(1, 101)])  # 1..100 ms
    assert p["n"] == 100 and p["max"] == pytest.approx(100.0) and p["mean"] == pytest.approx(50.5)
    assert (p["p50"], p["p90"], p["p95"], p["p99"]) == pytest.approx((50.0, 90.0, 95.0, 99.0))
    assert timing.percentiles([]) == {"n": 0}
    assert timing.percentiles([0.002])["p99"] == pytest.approx(2.0)


def test_over_counts_strictly_above():
    assert timing.over([0.019, 0.020, 0.021, 0.030], 0.020) == pytest.approx(0.5)
    assert timing.over([], 0.020) == 0.0


def test_pool_gathers_every_layer_over_the_runs(tmp_path):
    a = run_dir(tmp_path, "v2_open_yard_nav", f2=(0.05, 0.10))
    b = run_dir(tmp_path, "v2_door_105_nav", f2=(0.20,))
    pooled = timing.pool([a, b])
    assert sorted(pooled["f2_solve_s"]) == [0.05, 0.10, 0.20]
    assert len(pooled["b5_cycle_s"]) == 4 and len(pooled["b5_total_s"]) == 4 and len(pooled["perception_s"]) == 4
    # a cycle without a QP (a hold) has no solve: it is in the cycle's rows and not in the QP's parts (review M5)
    c = run_dir(tmp_path, "v2_chicane_nav", b5=(0.004, 0.0001, 0.006), solve=(0.002, 0.0, 0.003))
    held = timing.pool([c])
    assert len(held["b5_total_s"]) == 3 and len(held["b5_cycle_s"]) == 3
    assert held["b5_solve_s"] == [0.002, 0.003] and len(held["b5_linearize_s"]) == 2 and len(held["b5_setup_s"]) == 2
    assert set(pooled) == {"b5_linearize_s", "b5_collision_s", "b5_setup_s", "b5_solve_s", "b5_total_s", "b5_cycle_s",
                           "stop_check_s", "f2_solve_s", "perception_s", "route_search_s", "plant_step_s", "scan_cast_s"}


def test_f2_limit_is_three_quarters_of_the_cap(tmp_path):
    ok = run_dir(tmp_path / "ok", "v2_open_yard_nav", f2=[0.05] * 99 + [0.21])
    limit = timing.f2_limit([ok])
    assert limit["cap_ms"] == pytest.approx(280.0) and limit["limit_ms"] == pytest.approx(210.0)
    assert limit["p99_ms"] == pytest.approx(50.0) and limit["passes"] and limit["over_cap_share"] == 0.0
    assert limit["over_limit_share"] == 0.0  # 210 ms is at the limit, not over it
    late = run_dir(tmp_path / "late", "v2_open_yard_nav", f2=[0.05] * 98 + [0.211, 0.30])
    limit = timing.f2_limit([late])
    assert limit["p99_ms"] == pytest.approx(211.0) and not limit["passes"] and limit["over_cap_share"] == pytest.approx(0.01)
    assert limit["over_limit_share"] == pytest.approx(0.02)
    at_5hz = run_dir(tmp_path / "hz5", "v2_open_yard_nav", cap=0.14, f2=[0.05] * 98 + [0.106, 0.106])
    assert timing.f2_limit([at_5hz])["limit_ms"] == pytest.approx(105.0) and not timing.f2_limit([at_5hz])["passes"]


def test_f2_limit_refuses_runs_with_two_caps(tmp_path):
    a = run_dir(tmp_path, "v2_open_yard_nav", cap=0.28)
    b = run_dir(tmp_path, "v2_door_105_nav", cap=0.14)
    with pytest.raises(ValueError, match="cap"):
        timing.f2_limit([a, b])


def test_load_is_cpu_per_simulated_second(tmp_path):
    a = run_dir(tmp_path, "v2_open_yard_nav", cpu=30.0, sim=60.0)
    b = run_dir(tmp_path, "v2_door_105_nav", cpu=50.0, sim=40.0)
    load = timing.load([a, b])
    assert load["cpu_s_per_sim_s"] == pytest.approx(80.0 / 100.0)
    # the plant's steps; a scan's ray casting runs inside the plant's step and is not taken off twice (review I2)
    assert load["without_simulator"] == pytest.approx((80.0 - 2 * 0.2) / 100.0)
    assert load["peak_rss_mb"] == pytest.approx(200.0)


def test_table_names_the_host_and_every_layer(tmp_path):
    root = tmp_path / "t_f2_25_1_perc"
    run_dir(root, "v2_open_yard_nav")
    run_dir(root, "v2_door_105_nav", loadavg=1.7)
    (root / "_warmup").mkdir()
    manifest_of(root)
    out, csv = tmp_path / "timing.md", tmp_path / "timing.csv"
    assert timing.main(["table", str(root), "--out", str(out), "--csv", str(csv)]) == 0
    text = out.read_text()
    for needle in ("t_f2_25_1_perc", "Test CPU 9000", "pipeline-frozen-2026-12-11", "pinned to 2-7", "2 runs",
                   "largest 1.70", "B5 cycle with the stop check", "F2 solve",
                   "perception", "stop check", "| 20 | 0.00 % |", "| 280 | 0.00 % |", "against 210 ms",
                   "0.00 % of the solves over 75 % of the cap", "median 1.05", "v2_door_105_nav",
                   "CPU seconds per simulated second", "cycles with a QP"):
        assert needle in text, needle
    rows = csv.read_text().splitlines()
    assert rows[0] == "run_set,scope,layer,n,mean_ms,p50_ms,p90_ms,p95_ms,p99_ms,max_ms,budget_ms,over_share"
    assert any(r.startswith("t_f2_25_1_perc,pooled,b5_cycle,4,") for r in rows)
    assert any(r.startswith("t_f2_25_1_perc,v2_door_105_nav,f2_solve,2,") for r in rows)
    assert any(r.startswith("t_f2_25_1_perc,v2_door_105_nav,perception,2,") for r in rows)  # every layer per cell (5.7)
    assert any(r.startswith("t_f2_25_1_perc,v2_open_yard_nav,stop_check,2,") for r in rows)
    assert "died" not in text


def test_table_counts_the_runs_that_died(tmp_path):
    root = tmp_path / "t_f2_25_1_perc"
    run_dir(root, "v2_open_yard_nav")
    (root / "v2_door_105_nav-f2-realistic-lattice-s1").mkdir()  # started, no summary
    (root / "_warmup").mkdir()
    manifest_of(root)
    with pytest.raises(ValueError, match=r"no table of record: t_f2_25_1_perc: v2_door_105_nav \(0 of 1 runs\)"):
        timing.table([root])  # the whole-branch review's M3: a timing table of record holds every run of the matrix's
    text, _ = timing.table([root], allow_incomplete=True)
    assert "1 runs" in text and "1 run directory without a summary (died: not in the samples)" in text
    assert "**Incomplete, not a table of record:** t_f2_25_1_perc: v2_door_105_nav (0 of 1 runs)" in text


def test_table_refuses_a_run_set_that_is_not_the_matrixs(tmp_path):
    root = tmp_path / "t_f2_25_1_perc"
    run_dir(root, "v2_open_yard_nav")
    manifest_of(root, run_set=dict(RUN_SET, cells=["v2_open_yard_nav"]))
    with pytest.raises(ValueError, match="cells not the matrix's"):
        timing.table([root])
    assert timing.main(["table", str(root), "--out", str(tmp_path / "t.md"), "--allow-incomplete"]) == 0
    assert "cells not the matrix's" in (tmp_path / "t.md").read_text()


def test_table_shows_the_governor_and_refuses_another_than_performance(tmp_path):
    # the whole-branch review's M3: the frequency policy is part of a timing result
    root = tmp_path / "t_f2_25_1_perc"
    run_dir(root, "v2_open_yard_nav")
    run_dir(root, "v2_door_105_nav")
    manifest_of(root, governor="performance", epp="performance", boost="1")
    text, _ = timing.table([root])
    assert "governor performance (energy preference performance, boost 1)" in text
    manifest_of(root, governor="powersave", epp="balance_power", boost="1")
    with pytest.raises(ValueError, match="governor powersave"):
        timing.table([root])
    text, _ = timing.table([root], allow_unpinned=True)
    assert "**governor powersave: no result**" in text
    manifest_of(root)  # a host without the files (macOS): nothing to show
    assert "governor" not in timing.table([root])[0]


def test_table_refuses_a_run_that_did_not_run_as_the_manifest_says(tmp_path):
    for index, (change, word) in enumerate(((dict(jobs=2), "jobs"), (dict(pin="0-1"), "pin"), (dict(pin=None), "pin"))):
        root = tmp_path / f"t_{index}"
        run_dir(root, "v2_open_yard_nav")
        run_dir(root, "v2_door_105_nav", **change)
        manifest_of(root)
        with pytest.raises(ValueError, match=word):
            timing.table([root])
    root = tmp_path / "t_noload"
    (run_dir(root, "v2_open_yard_nav") / "load.json").unlink()
    manifest_of(root)
    with pytest.raises(ValueError, match="load.json"):
        timing.table([root])


def test_table_refuses_a_run_set_with_jobs_above_one(tmp_path):
    root = tmp_path / "t_f2_25_1_perc"
    run_dir(root, "v2_open_yard_nav")
    manifest_of(root, jobs=4)
    with pytest.raises(ValueError, match="jobs"):
        timing.table([root])


def test_table_refuses_a_run_set_without_pinning(tmp_path):
    for pinning in (None, "none"):
        root = tmp_path / f"t_{pinning}"
        run_dir(root, "v2_open_yard_nav", pin=None)
        run_dir(root, "v2_door_105_nav", pin=None)
        manifest_of(root, pinning=pinning)
        with pytest.raises(ValueError, match="pinn"):
            timing.table([root])
        text, _ = timing.table([root], allow_unpinned=True)  # the Mac's dry run: shown, and marked
        assert "not pinned: no result" in text


def test_table_refuses_a_run_without_samples(tmp_path):
    root = tmp_path / "t_f2_25_1_perc"
    run_dir(root, "v2_open_yard_nav")
    (run_dir(root, "v2_door_105_nav") / "timing.json").unlink()
    manifest_of(root)
    with pytest.raises(ValueError, match="v2_door_105_nav"):
        timing.table([root])
