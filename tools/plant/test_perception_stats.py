"""Tests of perception_stats.py (perception plan Task 5: docs/superpowers/plans/2026-12-01-perception.md)."""
import json
import struct
import zlib

import pytest

import perception_stats as pst
import plant_stream as ps


def write(root, name, cell, reached, contacts=0, stalled=False, timed_out=False, time_s=40.0, stats=None, audit=None,
          script_success=None, substep_contacts=0, stop_check=None, clearance=0.05):
    d = root / name
    d.mkdir(parents=True)
    summary = {"cell": cell, "reached": reached, "plant_contacts": contacts, "stalled": stalled, "timed_out": timed_out,
               "time_s": time_s, "plant_min_clearance_m": clearance}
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


def test_the_stress_set_gates_contacts_in_the_given_condition_only(tmp_path):
    # checkpoint 3 (the user 2026-12-06): in the stress set the perceived condition's contacts are perception's measured
    # latency limit, reported; a contact with ground-truth workers still fails. Mutants: stress ignored; given not gated
    given, perceived = tmp_path / "given", tmp_path / "perceived"
    write(given, "a-s1", "a", True)
    write(perceived, "a-s1", "a", True, contacts=3)
    assert pst.gate(pst.rows(given, perceived), stress=True) == []
    given_touch = tmp_path / "given_touch"
    write(given_touch, "a-s1", "a", True, contacts=2)
    assert pst.gate(pst.rows(given_touch, perceived), stress=True) == ["a: 1 contact run(s) in the given condition"]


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
    t = pst.timing(perceived)
    assert (t["runs"], t["ms_p99_worst"], t["over_budget_runs"]) == (1, 31.5, 1)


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
    # perception plan Task 7: the episodes and those with an incident per cell, from the runs' summaries; a set without
    # the check shows "-". Mutants caught: the counts of one run only; the incident cycles shown as episodes
    given, checked = tmp_path / "given", tmp_path / "checked"
    for seed, (episodes, incident_episodes) in enumerate(((2, 0), (1, 1)), start=1):
        write(given, f"a-s{seed}", "a", True)
        write(checked, f"a-s{seed}", "a", True, stop_check={"checks": 900, "holds": 30, "episodes": episodes,
                                                            "incident_episodes": incident_episodes,
                                                            "incident_cycles": 7 * incident_episodes, "replans": 1,
                                                            "ms_p99": 2.5 + seed})
    row = pst.rows(given, checked)[0]
    assert row["stop"] == {"episodes": 3, "incident_episodes": 1, "holds": 60, "incident_cycles": 7, "replans": 2}
    assert row["stop_ms_p99"] == 4.5
    text = pst.markdown([row])
    assert text.splitlines()[2].rstrip().endswith("| 3 / 1 |") and text.splitlines()[-1].rstrip().endswith("| 3 / 1 |")
    assert pst.rows(given, given)[0]["stop"] is None


def write_events(path, events):
    """A run log of a Hello and the given events."""
    raw = ps.encode(ps.HELLO, {"schema": 3}, [])
    for event in events:
        raw += ps.encode(ps.EVENT, event, [])
    packed = zlib.compress(raw)
    path.write_bytes(b"MMRUNLG1" + struct.pack("<II", len(raw), len(packed)) + packed)


def test_a_run_from_before_the_split_takes_its_incident_episodes_from_the_log(tmp_path):
    # a summary that counted only the incident cycles (its "incidents"): the episodes with an incident are the log's
    # stop_check events with incident true (one per such episode). Mutants caught: the legacy count taken as episodes;
    # every stop_check event counted
    given, checked = tmp_path / "given", tmp_path / "checked"
    write(given, "a-s1", "a", True)
    write(checked, "a-s1", "a", True, stop_check={"checks": 900, "holds": 40, "episodes": 2, "incidents": 35,
                                                  "replans": 0, "ms_p99": 3.0})
    write_events(checked / "a-s1" / "run.mmlog", [
        {"t": 1.0, "event": "stop_check", "incident": False}, {"t": 1.1, "event": "stop_check", "incident": True},
        {"t": 9.0, "event": "stop_check", "incident": False}, {"t": 9.5, "event": "goal_reached"}])
    row = pst.rows(given, checked)[0]
    assert row["stop"] == {"episodes": 2, "incident_episodes": 1, "holds": 40, "incident_cycles": 35, "replans": 0}


def test_the_workers_table_and_the_ghost_gate(tmp_path):
    # perception plan Task 9: per cell the worst run's p95 track errors, the mean position error over the runs, the
    # median detection delay over every worker, the workers seen but never tracked, the ghosts summed and the longest
    # untracked time near the robot; a ghost hold fails the gate, ghost boxes are reported with their longest lifetime
    # (checkpoint 3). Mutants caught: the errors of one run only; ghost holds not in the gate
    given, perceived = tmp_path / "given", tmp_path / "perceived"
    audits = [
        {"phantom_boxes": 0, "workers": {"worker": {"first_return_s": 5.0, "first_track_s": 5.6, "detection_delay_s": 0.6}},
         "track_position_error_m": {"mean": 0.04, "p95": 0.08, "samples": 300},
         "track_velocity_error_mps": {"mean": 0.05, "p95": 0.12, "samples": 300},
         "ghost_tracks": 0, "ghost_boxes": 0, "ghost_holds": 0, "ghost_box_longest_s": 0.0, "untracked_near_s": 0.3},
        {"phantom_boxes": 0, "workers": {"worker": {"first_return_s": 4.0, "first_track_s": None, "detection_delay_s": None}},
         "track_position_error_m": {"mean": 0.06, "p95": 0.11, "samples": 200},
         "track_velocity_error_mps": {"mean": 0.07, "p95": 0.09, "samples": 200},
         "ghost_tracks": 1, "ghost_boxes": 2, "ghost_holds": 1, "ghost_box_longest_s": 0.8, "untracked_near_s": 1.2},
    ]
    for seed, audit in enumerate(audits, start=1):
        write(given, f"w-s{seed}", "w", True)
        write(perceived, f"w-s{seed}", "w", True, audit=audit)
    row = pst.rows(given, perceived)[0]
    w = row["workers"]
    assert abs(w["pos_err_mean"] - 0.05) < 1e-12 and w["pos_err_p95"] == 0.11 and w["vel_err_p95"] == 0.12
    assert w["delay_median"] == 0.6 and w["undetected"] == 1
    assert (w["ghost_tracks"], w["ghost_boxes"], w["ghost_holds"], w["untracked_near_s"]) == (1, 2, 1, 1.2)
    problems = pst.gate([row])
    assert any("ghost hold" in p for p in problems) and not any("ghost box" in p for p in problems)
    assert "| w | 0.050 / 0.110 | 0.12 | 0.60 | 1 | 1 | 2, 0.80 | 1 | 1.20 |" in pst.markdown([row])
    write(perceived / "static", "s-s1", "s", True, audit={"phantom_boxes": 0})
    assert pst.rows(given, perceived / "static")[0]["workers"] is None


def test_the_map_error_curve_by_offset_and_condition(tmp_path):
    # perception plan Task 10: per offset (the cells' _me<cm>) and condition, in the labels' order, with the 0 cm runs
    # of the gap set; a contact between the samples counts; the runs where the moved box got a perceived box (none for
    # the given condition, which has no audit). Mutants: substep contacts not counted; offsets mixed; the boxed count
    # from any run
    given, perceived, zero = tmp_path / "given", tmp_path / "perceived", tmp_path / "zero"
    write(zero, "gap_straight_1-s1", "gap_straight_1", True, clearance=0.03)
    write(given, "gap_straight_1_me05-s1", "gap_straight_1_me05", True, contacts=4, clearance=-0.002)
    write(given, "gap_turn_1_me05-s1", "gap_turn_1_me05", True, substep_contacts=2, clearance=0.0)
    write(given, "gap_straight_1_me08-s1", "gap_straight_1_me08", False, contacts=9, clearance=-0.007)
    write(perceived, "gap_straight_1_me05-s1", "gap_straight_1_me05", True, contacts=1, clearance=-0.001,
          audit={"first_box_s": {"brace_left": None}}, stop_check={"episodes": 1, "incident_episodes": 0})
    write(perceived, "gap_turn_1_me05-s1", "gap_turn_1_me05", False, clearance=0.021,
          audit={"first_box_s": {"brace_left": 19.9}}, stop_check={"episodes": 3, "incident_episodes": 0})
    write(perceived, "gap_straight_1_me08-s1", "gap_straight_1_me08", False, clearance=0.02,
          audit={"first_box_s": {"brace_left": 2.3}}, stop_check={"episodes": 5, "incident_episodes": 0})
    rows = pst.map_error_rows({"given": given, "perceived": perceived}, {"given": zero})
    assert [(r["cm"], r["condition"]) for r in rows] == [(0, "given"), (5, "given"), (5, "perceived"), (8, "given"),
                                                        (8, "perceived")]
    five_given, five_perceived = rows[1], rows[2]
    assert (five_given["contact_runs"], five_given["contact_straight"], five_given["boxed"]) == (2, 1, None)
    assert (five_perceived["reached"], five_perceived["contact_runs"], five_perceived["boxed"]) == (1, 1, 1)
    assert five_perceived["clearance_min"] == -0.001 and five_perceived["stop_episodes"] == 4
    assert "| 5 | perceived | 1/2 | 1 (1) | -0.001, 0.010 | 4 | 1 |" in pst.map_error_markdown(rows)


def test_the_shadow_counts_per_set_and_the_objects_hidden_whole(tmp_path):
    # Task 10: object-scans summed over the runs' audits, and per (cell, object) the runs and object-scans hidden whole.
    # Mutants: the every-corner count from the any-corner one; the whole list not per object
    d = tmp_path / "set"
    write(d, "a-s1", "a", True, audit={"occlusion": {"brace": {"scans": 100, "any_corner": 20, "all_corners": 3},
                                                     "worker": {"scans": 50, "any_corner": 5, "all_corners": 1}}})
    write(d, "a-s2", "a", True, audit={"occlusion": {"brace": {"scans": 100, "any_corner": 10, "all_corners": 0}}})
    row = pst.occlusion_rows({"maperror": d})[0]
    assert (row["runs"], row["objects"], row["scans"], row["any"], row["all"]) == (2, 3, 250, 35, 4)
    assert row["whole"] == [("a", "brace", 1, 3), ("a", "worker", 1, 1)]
    text = pst.occlusion_markdown([row])
    assert "| maperror | 2 | 3 | 250 | 35 (14.0%) | 4 |" in text and "hidden whole (maperror): a brace: 1 run(s), 3" in text


def test_timing_reports_the_slowest_single_scan(tmp_path):
    # Task 10 review M7: a run whose p99 is in budget can still have single scans over it. Mutant: ms_max not read
    d = tmp_path / "set"
    write(d, "a-s1", "a", True, stats={"ms_p99": 4.0, "ms_max": 59.7})
    write(d, "a-s2", "a", True, stats={"ms_p99": 6.0, "ms_max": 9.0})
    t = pst.timing(d)
    assert (t["ms_p99_worst"], t["over_budget_runs"], t["ms_max_worst"], t["slow_scan_runs"]) == (6.0, 0, 59.7, 1)
    assert t["ms_p99_median"] == 5.0


def test_a_legacy_run_without_its_log_is_no_crash_and_the_curve_counts_a_script(tmp_path):
    # the whole-branch review's I8: a run from before the incident split whose log is gone reads as no incident (marked
    # unknown), not a crash; the map-error curve counts a run whose goal script failed as not reached, as the table does.
    # Mutants caught: the log read unguarded; r["reached"] in the curve
    d = tmp_path / "set"
    write(d, "a_me05-s1", "a_me05", True, stop_check={"episodes": 2, "incidents": 1}, script_success=False)
    cells = pst.summaries(d)
    check = cells["a_me05"][0]["stop_check"]
    assert check["incident_episodes"] == 0 and check["incident_episodes_unknown"]
    assert pst.map_error_rows({"perceived": d})[0]["reached"] == 0


def test_a_directory_with_both_kinds_of_one_cell_is_refused(tmp_path):
    # the campaign revision's whole-branch review (Task 11's ruling M3): B5 alone now runs where F2 runs, and the
    # statistics are by cell: F2's and B5's runs of a cell in one directory would be pooled without a word. Mutants
    # caught: the kind not read from the summary; a dead run's kind not read from its name
    def runs(d):
        for seed in (1, 2):
            write(d, f"a-f2-realistic-lattice-s{seed}", "a", True)
            write(d, f"b-b5-realistic-lattice-s{seed}", "b", True)  # another cell's kind is no clash
        for run in d.iterdir():
            summary = json.loads((run / "summary.json").read_text())
            (run / "summary.json").write_text(json.dumps({**summary, "kind": run.name.split("-")[1]}))
        return d

    dead = runs(tmp_path / "dead")
    assert sorted(pst.summaries(dead)) == ["a", "b"]
    (dead / "a-b5-realistic-lattice-s1").mkdir()  # a run that died: no summary, its name gives the cell and the kind
    with pytest.raises(ValueError, match="a: kind b5 and f2"):
        pst.summaries(dead)
    named = runs(tmp_path / "named")
    write(named, "a-s3", "a", True)  # a run whose name says nothing: no kind known, no clash
    assert len(pst.summaries(named)["a"]) == 3
    summary = json.loads((named / "a-s3" / "summary.json").read_text())
    (named / "a-s3" / "summary.json").write_text(json.dumps({**summary, "kind": "b5"}))
    with pytest.raises(ValueError, match="a: kind b5 and f2"):
        pst.summaries(named)


def test_a_directory_with_two_conditions_of_one_cell_is_refused(tmp_path):
    # the second whole-branch review's I2: the four-joint runs (tag j4) are of kind f2 too, and so are runs on other
    # routes or with another configuration: one directory holds one condition per cell. Mutants caught: a summary's
    # medium configuration, its routes not compared; a dead run's routes not read from its name
    def conditions(d, **second):
        for seed, extra in ((1, {}), (2, second)):
            write(d, f"a-f2-realistic-s{seed}", "a", True)
            summary = json.loads((d / f"a-f2-realistic-s{seed}" / "summary.json").read_text())
            (d / f"a-f2-realistic-s{seed}" / "summary.json").write_text(json.dumps(
                {**summary, "kind": "f2", "routes": "recorded", "b5_config_sha256": "975b", **extra}))
        return d

    assert len(pst.summaries(conditions(tmp_path / "same"))["a"]) == 2
    with pytest.raises(ValueError, match="a: medium configuration"):  # the installed file against medium_4joint.yaml
        pst.summaries(conditions(tmp_path / "j4", medium_config_sha256="58b5"))
    with pytest.raises(ValueError, match="a: routes lattice and recorded"):
        pst.summaries(conditions(tmp_path / "routes", routes="lattice"))
    with pytest.raises(ValueError, match="a: B5 configuration"):
        pst.summaries(conditions(tmp_path / "b5", b5_config_sha256="1234"))
    with pytest.raises(ValueError, match="a: perception given and perceived"):
        pst.summaries(perceptions(tmp_path / "perception"))


def perceptions(d):
    for seed, perception in ((1, "given"), (2, "perceived")):
        write(d, f"a-f2-realistic-s{seed}", "a", True)
        summary = json.loads((d / f"a-f2-realistic-s{seed}" / "summary.json").read_text())
        (d / f"a-f2-realistic-s{seed}" / "summary.json").write_text(json.dumps({**summary, "perception": perception}))
    return d


def test_a_dead_runs_routes_are_read_from_its_name(tmp_path):
    d = tmp_path / "set"
    write(d, "a-f2-realistic-s1", "a", True)
    summary = json.loads((d / "a-f2-realistic-s1" / "summary.json").read_text())
    (d / "a-f2-realistic-s1" / "summary.json").write_text(json.dumps({**summary, "kind": "f2", "routes": "recorded"}))
    (d / "a-f2-realistic-lattice-s2").mkdir()
    with pytest.raises(ValueError, match="a: routes lattice and recorded"):
        pst.summaries(d)
