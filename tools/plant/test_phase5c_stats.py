"""Tests of phase5c_stats.py (phase 5C plan Task 1: docs/superpowers/plans/2026-12-07-phase5c-workers.md)."""
import json

import phase5c_stats as p5


def write(root, name, cell, reached, held=0.0, moving=0, stopped=0, contacts=0, time_s=40.0, robot=0.5, panel=0.6,
          worker_stats=True):
    d = root / name
    d.mkdir(parents=True)
    summary = {"cell": cell, "reached": reached, "plant_contacts": contacts, "plant_substep_contacts": contacts,
               "time_s": time_s, "mover_status": [{"name": "w", "blocked_s": held, "walked_m": 3.0, "finished": True}]}
    if worker_stats:
        summary["worker_stats"] = [{"name": "w", "min_robot_m": robot, "min_panel_m": panel, "median_robot_m": robot + 1,
                                    "contact_ticks_moving": moving, "contact_ticks_stopped": stopped,
                                    "stopped_near_s": 0.0}]
    (d / "summary.json").write_text(json.dumps(summary))


def test_table_counts_deadlocks_and_contacts(tmp_path):
    base, new = tmp_path / "base", tmp_path / "new"
    write(base, "c-s1", "c", True)
    write(new, "c-s1", "c", False, held=25.0)  # held over 20 s, not reached: a deadlock
    write(new, "c-s2", "c", True, held=3.0, stopped=4, contacts=4, robot=-0.01)  # walked into the stopped robot only
    rows = p5.rows(base, new)
    assert len(rows) == 1
    row = rows[0]
    assert row["cell"] == "c"
    assert row["base"] == (1, 1) and row["new"] == (1, 2)
    assert row["deadlock_runs"] == 1
    assert row["contact_runs"] == 1
    assert row["contact_moving_runs"] == 0 and row["contact_stopped_runs"] == 1
    assert row["held_median_s"] == 14.0 and row["held_max_s"] == 25.0
    assert row["min_robot_m"] == -0.01 and row["min_panel_m"] == 0.6
    assert row["time_new"] == 40.0
    assert "c" in p5.markdown(rows)


def test_old_runs_without_worker_stats_count_contacts_unsplit(tmp_path):
    # perception's kept sets carry no worker_stats: a contact run is counted, its split is unknown (None)
    base, new = tmp_path / "base", tmp_path / "new"
    write(base, "c-s1", "c", True, contacts=3, worker_stats=False)
    write(new, "c-s1", "c", True)
    row = p5.rows(base, new)[0]
    assert row["base_contact_runs"] == 1
    assert row["base_contact_moving_runs"] is None
    assert row["base_min_robot_m"] is None


def test_fisher_flags_a_drop(tmp_path):
    base, new = tmp_path / "base", tmp_path / "new"
    for seed in range(1, 21):
        write(base, f"c-s{seed}", "c", True)
        write(new, f"c-s{seed}", "c", seed <= 12)
    rows = p5.rows(base, new)
    assert rows[0]["p"] < 0.05
    failures = p5.gate(rows)
    assert any("c" in f and "p" in f for f in failures)
    assert p5.main(["table", "--base", str(base), "--new", str(new), "--gate"]) == 1


def test_gate_passes_equal_sets(tmp_path):
    base, new = tmp_path / "base", tmp_path / "new"
    for seed in range(1, 6):
        write(base, f"c-s{seed}", "c", True)
        write(new, f"c-s{seed}", "c", True)
    assert p5.gate(p5.rows(base, new)) == []
    assert p5.main(["table", "--base", str(base), "--new", str(new), "--gate"]) == 0
