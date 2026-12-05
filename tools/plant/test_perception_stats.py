"""Tests of perception_stats.py (perception plan Task 5: docs/superpowers/plans/2026-12-01-perception.md)."""
import json

import perception_stats as pst


def write(root, name, cell, reached, contacts=0, stalled=False, timed_out=False, time_s=40.0, stats=None, audit=None,
          script_success=None, substep_contacts=0, stop_check=None):
    d = root / name
    d.mkdir(parents=True)
    summary = {"cell": cell, "reached": reached, "plant_contacts": contacts, "stalled": stalled, "timed_out": timed_out,
               "time_s": time_s, "plant_min_clearance_m": 0.05}
    if substep_contacts is not None:  # None: a run from before the substep count (perception plan Task 6b)
        summary["plant_substep_contacts"] = substep_contacts
    if script_success is not None:
        summary["script_success"] = script_success
    if stats:
        summary["perception_stats"] = stats
    if audit:
        summary["perception_audit"] = audit
    if stop_check:
        summary["stop_check"] = stop_check
    (d / "summary.json").write_text(json.dumps(summary))


def test_table_compares_the_conditions_per_cell(tmp_path):
    given, perceived = tmp_path / "given", tmp_path / "perceived"
    for seed in range(1, 11):
        write(given, f"a-s{seed}", "a", True)
        write(perceived, f"a-s{seed}", "a", seed <= 4, timed_out=seed > 4,
              stats={"scans": 400, "ms_p99": 2.0 + seed, "boxes_max": 3, "routes_invalidated": 1},
              audit={"phantom_boxes": 0, "detection_delay_s": {"pallet": 2.2}})
    rows = pst.rows(given, perceived)
    assert len(rows) == 1
    row = rows[0]
    assert (row["cell"], row["given"], row["perceived"]) == ("a", (10, 10), (4, 10))
    assert row["p"] < 0.01  # 10/10 against 4/10: perceived lower
    assert row["contact_runs"] == 0
    assert row["not_reached"] == {"timeout": 6}
    assert row["ms_p99"] == 12.0  # the worst run's
    assert row["boxes_max"] == 3
    assert row["routes_invalidated"] == 10
    assert row["phantom_boxes"] == 0
    assert row["detection_delay_s"] == 2.2
    text = pst.markdown(rows)
    assert "| a | 10/10 | 4/10 |" in text and "timeout 6" in text


def test_table_marks_a_contact_run(tmp_path):
    given, perceived = tmp_path / "given", tmp_path / "perceived"
    write(given, "a-s1", "a", True)
    write(given, "a-s2", "a", True)
    write(perceived, "a-s1", "a", True, contacts=3)
    write(perceived, "a-s2", "a", True)
    row = pst.rows(given, perceived)[0]
    assert row["contact_runs"] == 1
    assert pst.gate(pst.rows(given, perceived)) == ["a: 1 contact run(s) in the perceived condition"]


def test_gate_flags_a_significant_loss_and_phantoms(tmp_path):
    given, perceived = tmp_path / "given", tmp_path / "perceived"
    for seed in range(1, 21):
        write(given, f"door-s{seed}", "door", True)
        write(perceived, f"door-s{seed}", "door", seed <= 12, stalled=seed > 12, audit={"phantom_boxes": 1 if seed == 3 else 0})
        write(given, f"gap-s{seed}", "gap", seed <= 18)
        write(perceived, f"gap-s{seed}", "gap", seed <= 17)
    problems = pst.gate(pst.rows(given, perceived))
    assert any(p.startswith("door: reached 12/20 against 20/20") for p in problems)
    assert any("phantom" in p for p in problems)
    assert not any(p.startswith("gap") for p in problems)  # 17/20 against 18/20 is no significant loss


def test_p99_over_scans_and_the_script_counts(tmp_path):
    given, perceived = tmp_path / "given", tmp_path / "perceived"
    write(given, "d-s1", "d", True, script_success=True)
    write(perceived, "d-s1", "d", True, script_success=False, stats={"scans": 10, "ms_p99": 31.5, "boxes_max": 0})
    row = pst.rows(given, perceived)[0]
    assert row["perceived"] == (0, 1) and row["not_reached"] == {"script": 1}
    assert pst.timing(perceived) == {"runs": 1, "ms_p99_worst": 31.5, "over_budget_runs": 1}


def test_a_cell_missing_on_one_side_is_reported(tmp_path):
    given, perceived = tmp_path / "given", tmp_path / "perceived"
    write(given, "a-s1", "a", True)
    write(perceived, "b-s1", "b", True)
    cells = {r["cell"]: r for r in pst.rows(given, perceived)}
    assert cells["a"]["perceived"] == (0, 0) and cells["b"]["given"] == (0, 0)
    assert cells["a"]["p"] is None


# Task 4-5 review I3: the gate must not pass a set whose runs died (no summary.json) or whose cells differ.
def test_a_run_without_a_summary_counts_and_fails_the_gate(tmp_path):
    given, perceived = tmp_path / "given", tmp_path / "perceived"
    for seed in range(1, 21):
        write(given, f"a-f2-realistic-s{seed}", "a", True)
        if seed <= 15:
            write(perceived, f"a-f2-realistic-s{seed}", "a", True)
        else:
            (perceived / f"a-f2-realistic-s{seed}").mkdir(parents=True)  # the run died: a directory, no summary
    row = pst.rows(given, perceived)[0]
    assert row["perceived"] == (15, 20)
    assert row["not_reached"] == {"no summary": 5}
    problems = pst.gate(pst.rows(given, perceived))
    assert any("5 run(s) without a summary" in p for p in problems)


def test_unequal_run_counts_and_one_sided_cells_fail_the_gate(tmp_path):
    given, perceived = tmp_path / "given", tmp_path / "perceived"
    for seed in range(1, 21):
        write(given, f"a-s{seed}", "a", True)
    for seed in range(1, 11):
        write(perceived, f"a-s{seed}", "a", True)
    write(given, "b-s1", "b", True)
    problems = pst.gate(pst.rows(given, perceived))
    assert any(p.startswith("a: 10 perceived runs against 20 given") for p in problems)
    assert any(p.startswith("b: no perceived runs") for p in problems)


def test_a_given_contact_run_is_reported(tmp_path):
    given, perceived = tmp_path / "given", tmp_path / "perceived"
    write(given, "a-s1", "a", True, contacts=2)
    write(perceived, "a-s1", "a", True)
    assert any("given" in p and "contact" in p for p in pst.gate(pst.rows(given, perceived)))


# Perception plan Task 6b step 3b: a contact between two 50 Hz samples (the plant's substep count) is a contact run, and
# a run that did not record the substep count cannot pass the gate (its "no contact" is blind between the samples).
def test_a_contact_between_the_samples_is_a_contact_run(tmp_path):
    # mutant caught: the contact columns reading plant_contacts only
    given, perceived = tmp_path / "given", tmp_path / "perceived"
    write(given, "a-s1", "a", True, substep_contacts=2)
    write(perceived, "a-s1", "a", True, substep_contacts=5)
    row = pst.rows(given, perceived)[0]
    assert (row["contact_runs"], row["given_contact_runs"]) == (1, 1)
    problems = pst.gate([row])
    assert "a: 1 contact run(s) in the perceived condition" in problems
    assert "a: 1 contact run(s) in the given condition" in problems


def test_a_run_without_the_substep_count_fails_the_gate(tmp_path):
    # mutant caught: a missing count read as zero (the gate passing runs whose substeps were never looked at)
    given, perceived = tmp_path / "given", tmp_path / "perceived"
    for seed in (1, 2):
        write(given, f"a-s{seed}", "a", True, substep_contacts=None)
        write(perceived, f"a-s{seed}", "a", True, substep_contacts=None if seed == 1 else 0)
    problems = pst.gate(pst.rows(given, perceived))
    assert "a: 2 run(s) without the substep contact count (given)" in problems
    assert "a: 1 run(s) without the substep contact count (perceived)" in problems
    # run-evidence review M-1: the table does not show such a cell as free of contacts
    text = pst.markdown(pst.rows(given, perceived))
    columns = lambda line: [c.strip() for c in line.split("|")]
    row = next(line for line in text.splitlines() if line.startswith("| a |"))
    assert columns(row)[5] == "n/a" and columns(text.splitlines()[-1])[5] == "n/a"  # the contact runs: the cell's and all


def test_the_stop_checks_episodes_and_incidents_per_cell(tmp_path):
    # perception plan Task 7: holds and incidents per cell, from the runs' summaries; a set without the check shows "-"
    # mutant caught: the counts of one run only
    given, checked = tmp_path / "given", tmp_path / "checked"
    for seed, (episodes, incidents) in enumerate(((2, 0), (1, 1)), start=1):
        write(given, f"a-s{seed}", "a", True)
        write(checked, f"a-s{seed}", "a", True, stop_check={"checks": 900, "holds": 30, "episodes": episodes,
                                                            "incidents": incidents, "replans": 1, "ms_p99": 2.5 + seed})
    row = pst.rows(given, checked)[0]
    assert row["stop"] == {"episodes": 3, "incidents": 1, "holds": 60, "replans": 2}
    assert row["stop_ms_p99"] == 4.5
    text = pst.markdown([row])
    assert text.splitlines()[2].rstrip().endswith("| 3 / 1 |") and text.splitlines()[-1].rstrip().endswith("| 3 / 1 |")
    assert pst.rows(given, given)[0]["stop"] is None
