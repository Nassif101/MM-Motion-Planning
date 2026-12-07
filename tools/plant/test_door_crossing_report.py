"""Tests of door_crossing_report.py (passage approach slice 1, Task 6)."""
import json
import math

import pytest

import door_crossing_report as rep

NORTH = math.pi / 2


def states(points, t0=100.0, dt=1.0, fallback=""):
    """States along (x, y, yaw) points."""
    return [{"t": t0 + i * dt, "x": x, "y": y, "yaw": yaw, "fallback": fallback, "execution": "tracking"}
            for i, (x, y, yaw) in enumerate(points)]


def summary(cell="r4_from_c1", seed=1, ok=True, contacts=0, ends=("goal_reached", "goal_reached"), **second):
    goals = [{"end_status": ends[0], "duration_s": 50.0, "accepted_at": 0.0, "fallbacks": {}, "following_cycles": 100},
             {"end_status": ends[1], "duration_s": 15.0, "accepted_at": 60.0, "fallbacks": {"no_plan": 3, "gate": 7},
              "following_cycles": 700, **second}]
    return {"cell": cell, "seed": seed, "script_success": ok, "plant_contacts": contacts, "plant_min_clearance_m": 0.04,
            "goals": goals, "args": ["--seed", str(seed)]}


def route(goal_id=2, applied=True, run_in=0.65, run_out=0.5, reason=""):
    return {"goal_id": goal_id, "approach": [{"applied": applied, "exit_pose": applied, "run_in_m": run_in if applied else 0.0,
                                              "run_out_m": run_out if applied else 0.0, "reason": reason}]}


def test_the_first_crossing_northwards_on_the_axis():
    path = states([(6.0, 13.0, 0.0), (6.0, 13.4, NORTH), (7.8, 13.0, NORTH), (7.8, 13.10, NORTH), (7.85, 13.20, NORTH - 0.2),
                   (7.83, 13.6, NORTH), (7.82, 13.9, NORTH + 0.1)])
    # the rise at x = 6.0 is not at the door; linear between the two states
    x, yaw, t = rep.crossing(path, 13.15)
    assert (x, yaw, t) == (pytest.approx(0.0), pytest.approx(-0.1), pytest.approx(103.5))
    assert rep.crossing(path, 13.75)[1] == pytest.approx(0.05)
    assert rep.crossing(path, 14.5) is None
    assert rep.crossing(path, 13.15, after=104.0) is None  # later than the crossing
    # southwards through it first: not a crossing
    out_and_in = states([(7.9, 13.3, -NORTH), (7.9, 13.0, -NORTH), (7.8, 13.1, NORTH), (7.8, 13.2, NORTH)])
    assert rep.crossing(out_and_in, 13.15)[0] == pytest.approx(-0.025)
    # a yaw across the wrap
    turn = states([(7.8, 13.1, NORTH - 2 * math.pi), (7.8, 13.2, NORTH)])
    assert rep.crossing(turn, 13.15)[1] == pytest.approx(0.0, abs=1e-9)


def test_a_reached_run():
    path = states([(7.8, 12.0, NORTH), (7.8, 13.10, NORTH), (7.85, 13.20, NORTH), (7.83, 13.70, NORTH), (7.83, 13.80, NORTH)])
    row = rep.run_row(summary(), path, [route(1), route(), route(run_in=0.55, reason="pose blocked")])
    assert row["ok"] and row["r4"] and row["cell"] == "r4_from_c1" and row["contacts"] == 0
    assert row["failed_goal"] is None
    assert (row["run_in"], row["run_out"], row["note"]) == (0.55, 0.5, "pose blocked")  # the last route of the second goal
    assert row["replans"] == 1
    assert row["applied_routes"] == 2
    assert row["time_s"] == 15.0
    assert row["holds"] == 10 and row["hold_kinds"] == {"no_plan": 3, "gate": 7}
    assert row["mouth"] == (pytest.approx(0.0), pytest.approx(0.0), pytest.approx(101.5))
    assert row["plane"][0] == pytest.approx(0.005)
    assert row["clearance_m"] == 0.04


def test_a_failed_run_says_which_goal_and_where_it_stopped():
    path = states([(7.8, 12.9, 1.2)] * 3 + [(7.80, 13.12, 1.3)] * 40, dt=1.0)
    row = rep.run_row(summary(ok=False, ends=("goal_reached", "stalled")), path, [route(applied=False, reason="detour")])
    assert not row["ok"] and row["failed_goal"] == 2 and row["end"] == "stalled"
    assert row["run_in"] is None and row["note"] == "detour" and row["applied_routes"] == 0
    assert row["mouth"] is None and row["plane"] is None
    assert row["stop"] == (pytest.approx(-0.025), pytest.approx(13.12), pytest.approx(1.3 - NORTH))
    first = rep.run_row(summary(ok=False, ends=("goal_timed_out", "not_started")), path, [])
    assert first["failed_goal"] == 1 and first["replans"] is None and first["note"] == "no route" and not first["r4"]
    # goal 1 timed out, R4 reached all the same: no script success, but the door was passed (Task 6)
    late = rep.run_row(summary(ok=False, ends=("goal_timed_out", "goal_reached")), path, [route()])
    assert not late["ok"] and late["r4"] and late["failed_goal"] == 1 and late["stop"] is None
    # a run of the baseline: routes without the approach
    old = rep.run_row(summary(), path, [{"goal_id": 2}])
    assert old["run_in"] is None and old["note"] == "off"


def test_table_and_gate():
    def rows(n, ok, cell="r4_from_c1", contacts=0, r4=None):
        r4 = ok if r4 is None else r4
        return [{"cell": cell, "ok": i < ok, "r4": i < r4, "contacts": contacts, "contact": contacts > 0, "time_s": 20.0 + (i >= ok), "holds": 5, "run_in": 0.65, "run_out": 0.5,
                 "note": "", "replans": 0, "mouth": (0.01, -0.02, 1.0), "plane": (0.02, 0.03, 2.0), "clearance_m": 0.05}
                for i in range(n)]
    good = rows(20, 20) + rows(20, 20, "r4_from_west") + rows(20, 19, "r4_from_east")
    t = rep.table(good)
    assert t["r4_from_east"]["ok"] == 19 and t["all"]["ok"] == 59 and t["all"]["runs"] == 60
    assert t["all"]["plane_x"] == (pytest.approx(0.02),) * 3 and t["all"]["plane_yaw"][2] == pytest.approx(0.03)
    assert t["all"]["mouth_yaw"] == (pytest.approx(0.02),) * 3  # magnitudes
    assert t["all"]["run_ins"] == {0.65: 60}
    assert rep.gate(good) == [] and rep.gate_r4(good) == []
    assert (t["r4_from_east"]["r4"], t["all"]["r4"]) == (19, 59)
    # by the R4 goal: the time over those runs, 58 of 60, no cell under 19, no contact
    g1 = rows(20, 20) + rows(20, 20, "r4_from_west") + rows(20, 5, "r4_from_east", r4=20)
    assert rep.table(g1)["r4_from_east"]["time_s"] == 21.0 and rep.table(g1)["r4_from_east"]["r4"] == 20
    assert rep.gate_r4(g1) == [] and any("script" in p for p in rep.gate(g1))
    assert any("r4_from_west" in p for p in rep.gate_r4(rows(20, 20) + rows(20, 18, "r4_from_west") + rows(20, 20, "r4_from_east")))
    assert any("58" in p for p in rep.gate_r4(rows(20, 19) + rows(20, 19, "r4_from_west") + rows(20, 19, "r4_from_east")))
    assert any("contact" in p for p in rep.gate_r4(rows(20, 20, contacts=1) + rows(20, 20, "r4_from_west") + rows(20, 20, "r4_from_east")))
    assert any("60" in p for p in rep.gate_r4(good[:59]))
    assert any("east" in p for p in rep.gate(rows(20, 20) + rows(20, 20, "r4_from_west") + rows(20, 18, "r4_from_east")))
    assert any("58" in p for p in rep.gate(rows(20, 18) + rows(20, 20, "r4_from_west") + rows(20, 19, "r4_from_east")))
    assert any("contact" in p for p in rep.gate(rows(20, 20, contacts=1) + rows(20, 20, "r4_from_west") + rows(20, 20, "r4_from_east")))
    assert any("60" in p for p in rep.gate(good[:59]))


def test_load_reads_a_set(tmp_path, monkeypatch):
    d = tmp_path / "r4_from_c1-f2-s1"
    d.mkdir()
    (d / "summary.json").write_text(json.dumps(summary()))
    (d / "run.mmlog").write_text("x")
    monkeypatch.setattr(rep.md, "frames_of", lambda path: [(rep.ps.ROUTE, route(), []), (99, {}, [])])
    monkeypatch.setattr(rep.md, "states", lambda frames: states([(7.8, 13.0, NORTH), (7.8, 14.0, NORTH)]))
    rows = rep.load(tmp_path)
    assert [r["name"] for r in rows] == ["r4_from_c1-f2-s1"] and rows[0]["run_in"] == 0.65
    (d / "run.mmlog").unlink()  # a run without its log has no crossing
    assert rep.load(tmp_path)[0]["plane"] is None


def test_a_contact_between_the_samples_counts():
    # the whole-branch review's I8: a run touching only between the 50 Hz samples (plant_substep_contacts) is a contact
    # run in the table and the gate. Mutant caught: the samples' count alone
    s = summary()
    s["plant_substep_contacts"] = 4
    path = states([(7.8, 12.0, NORTH), (7.8, 13.10, NORTH), (7.85, 13.20, NORTH), (7.83, 13.70, NORTH), (7.83, 13.80, NORTH)])
    row = rep.run_row(s, path, [route(1), route(), route(run_in=0.55, reason="pose blocked")])
    assert row["contacts"] == 0 and row["contact"]
    assert rep.table([row])["all"]["contact_runs"] == 1
