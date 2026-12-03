"""Tests of route_approach_report.py (passage approach slice 1, Task 5:
docs/superpowers/plans/2026-12-03-passage-approach-slice1.md)."""
import json
import math

import pytest

import route_approach_report as rep

NORTH = math.pi / 2
# a door at y = 13.75 on x = 7.825, crossed northwards
PASSAGE = {"entry": [7.825, 13.60], "far": [7.825, 13.90], "yaw": NORTH, "width_m": 1.05, "applied": True, "exit_pose": True,
           "run_in_m": 0.65, "run_out_m": 0.5, "reason": ""}
NOT_APPLIED = dict(PASSAGE, applied=False, exit_pose=False, run_in_m=0.0, run_out_m=0.0, reason="detour")


def poses(points, turns=()):
    """The polyline's poses, headings along it; `turns`: indices at which the pose is repeated with another heading."""
    out = []
    for i, (x, y) in enumerate(points):
        a, b = (points[i], points[i + 1]) if i + 1 < len(points) else (points[i - 1], points[i])
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        if i in turns:
            out.append([x, y, yaw - 0.4])
        out.append([x, y, yaw])
    return out


STRAIGHT = [(6.5, 12.5), (7.3, 12.5), (7.825, 12.95), (7.825, 14.40), (7.825, 15.2)]
# through the plane on the axis but crooked: 0.6 rad off it up to 0.2 m before the plane
CROOKED = [(7.825 - 1.3 * math.tan(0.6), 12.25), (7.825, 13.55), (7.825, 15.2)]


def result(points, passages=(), status="found", turns=(), expansions=200, cells=2000, first=(100, 1000), calls=(1.0, 2.0)):
    p = poses(points, turns) if status == "found" else []
    length = sum(math.dist(a[:2], b[:2]) for a, b in zip(p, p[1:]))
    return {"status": status, "reason": "", "smoothed": True, "length_m": length, "poses": p, "passages": list(passages),
            "expansions": expansions, "cell_tests": cells, "first_pass_expansions": first[0],
            "first_pass_cell_tests": first[1], "legs": 3 if passages else 0, "calls_ms": list(calls)}


def requests(n):
    return [{"set": "door", "start": [6.5, 12.5, 0.0], "goal": [7.825, 15.2, NORTH]} for _ in range(n)]


def test_heading_errors_at_distances_before_the_passage():
    assert rep.heading_errors(poses(STRAIGHT), PASSAGE) == pytest.approx({0.6: 0.0, 0.45: 0.0, 0.3: 0.0}, abs=1e-9)
    crooked = rep.heading_errors(poses(CROOKED), PASSAGE)
    assert crooked == pytest.approx({0.6: 0.6, 0.45: 0.6, 0.3: 0.6}, abs=1e-9)
    # southwards: the same polyline reversed, entry and far side swapped
    south = dict(PASSAGE, entry=[7.825, 13.90], far=[7.825, 13.60], yaw=-NORTH)
    assert rep.heading_errors(poses(STRAIGHT[::-1]), south)[0.6] == pytest.approx(0.0, abs=1e-9)
    assert rep.heading_errors(poses([(8.825, 15.0), (7.825, 13.75), (7.825, 12.0)]), south)[0.3] == pytest.approx(
        math.atan2(1.0, 1.25), abs=1e-9)
    # the passage's line crossed beside it first (another door): the crossing is the one through the passage
    around = [(4.0, 12.0), (5.0, 14.5), (6.0, 14.5), (6.5, 12.5)] + STRAIGHT[1:]
    assert rep.heading_errors(poses(around), PASSAGE)[0.6] == pytest.approx(0.0, abs=1e-9)
    assert rep.heading_errors(poses([(4.0, 12.0), (5.0, 14.5)]), PASSAGE) == {0.6: None, 0.45: None, 0.3: None}
    # the passage's plane touched and left again is no crossing (Task 5 review M1)
    touched = [(7.0, 12.0), (7.825, 13.75), (7.0, 12.0), (6.5, 12.5)] + STRAIGHT[1:]
    assert rep.heading_errors(poses(touched), PASSAGE)[0.6] == pytest.approx(0.0, abs=1e-9)
    assert rep.crossings(poses(touched), PASSAGE) == [1]
    assert rep.crossings(poses(STRAIGHT[::-1]), PASSAGE) == [-1]
    assert rep.crossings(poses(STRAIGHT + [(9.5, 15.2), (9.5, 12.0)]), PASSAGE) == [1]  # back beside it
    # a route that starts 0.5 m before the passage has no heading farther out
    assert rep.heading_errors(poses([(7.825, 13.25), (7.825, 15.2)]), PASSAGE) == {0.6: None, 0.45: pytest.approx(0.0), 0.3: pytest.approx(0.0)}


def test_turns_in_place_inside_the_route_and_near_the_approach_pose():
    assert rep.inner_turns(poses(STRAIGHT)) == []
    assert rep.inner_turns(poses(STRAIGHT, turns=(0,))) == []  # at the route's start
    assert rep.inner_turns(poses(STRAIGHT, turns=(4,))) == []  # and goal
    places = rep.inner_turns(poses(STRAIGHT, turns=(1, 3)))
    assert places == pytest.approx([0.8, 0.8 + math.hypot(0.525, 0.45) + 1.45])
    # 0.69 m of route before the approach pose (7.825, 12.95); 1.49 m: the first pose, not counted inside
    assert rep.turns_near_approach(poses(STRAIGHT, turns=(1,)), PASSAGE) == 1
    far = [(5.0, 12.5), (6.0, 12.5), (7.3, 12.5)] + STRAIGHT[2:]
    assert rep.turns_near_approach(poses(far, turns=(1,)), PASSAGE) == 0
    assert rep.turns_near_approach(poses(far, turns=(2,)), PASSAGE) == 1
    assert rep.turns_near_approach(poses(STRAIGHT), NOT_APPLIED) == 0


def test_summary_counts_per_set():
    off = [result(CROOKED), result(CROOKED), result(CROOKED, status="no_path")]
    on = [result(STRAIGHT, [PASSAGE]), result(CROOKED, [NOT_APPLIED]), result(CROOKED, status="no_path")]
    rows = rep.summarize(requests(3), off, on)
    assert list(rows) == ["door", "all"]
    row = rows["door"]
    assert (row["requests"], row["found_off"], row["found_on"], row["applied"]) == (3, 2, 2, 1)
    assert row["run_ins"] == {0.65: 1}
    assert row["run_outs"] == {0.5: 1}
    assert row["reasons"] == {"detour": 1}
    assert row["heading_off"][0.6] == pytest.approx((0.6, 0.6, 0.6))
    assert row["heading_applied"][0.6] == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
    assert row["expansions_ratio"] == pytest.approx((2.0, 2.0))
    assert row["cells_ratio"] == pytest.approx((2.0, 2.0))
    assert row["over_work"] == 0
    assert row["calls_off"] == (2, 2)
    assert row["call_ms_on"] == (2.0, 2.0)  # the requests' slowest ticks: p99, maximum (Task 5 review I1)
    assert row["length_diff"][1] == pytest.approx(on[0]["length_m"] - off[0]["length_m"])
    slow = [result(CROOKED, calls=(0.1,) * 500 + (9.0,))]  # one slow tick among fast ones is the request's
    assert rep.summarize(requests(1), slow, slow)["all"]["call_ms_off"] == (9.0, 9.0)
    over = rep.summarize(requests(1), [result(CROOKED)], [result(STRAIGHT, [PASSAGE], expansions=5000)])
    assert over["all"]["over_work"] == 1
    none = dict(PASSAGE, exit_pose=False, run_out_m=0.0)
    assert rep.summarize(requests(1), [result(CROOKED)], [result(STRAIGHT, [none])])["all"]["run_outs"] == {"none": 1}


def test_gate():
    good = [result(STRAIGHT, [PASSAGE]) for _ in range(20)]
    off = [result(CROOKED) for _ in range(20)]
    assert rep.gate(requests(20), off, good) == []
    # one of twenty not applied is 95 %, two are not
    one = good[:19] + [result(CROOKED, [NOT_APPLIED])]
    assert rep.gate(requests(20), off, one) == []
    two = good[:18] + [result(CROOKED, [NOT_APPLIED])] * 2
    assert any("applied" in p for p in rep.gate(requests(20), off, two))
    assert any("found" in p for p in rep.gate(requests(20), off, good[:19] + [result(STRAIGHT, status="rejected")]))
    # a request without a route with the approach off is not counted
    assert rep.gate(requests(20), off[:19] + [result(CROOKED, status="rejected")],
                    good[:19] + [result(CROOKED, status="rejected")]) == []
    crooked = rep.gate(requests(20), off, good[:19] + [result(CROOKED, [PASSAGE])])
    assert any("heading" in p for p in crooked) and any("not on" in p for p in crooked)  # nor through the approach pose
    # through the approach pose, then 0.15 rad off the axis: the heading alone
    bent = STRAIGHT[:3] + [(7.825 + 0.2 * math.tan(0.15), 13.15), (7.825, 13.55), (7.825, 14.40), (7.825, 15.2)]
    assert [("heading" in p) for p in rep.gate(requests(20), off, good[:19] + [result(bent, [PASSAGE])])] == [True]
    # through the approach pose and then beside the passage: no heading to show
    beside = STRAIGHT[:3] + [(9.5, 12.95), (9.5, 15.2)]
    assert any("heading" in p for p in rep.gate(requests(20), off, good[:19] + [result(beside, [PASSAGE])]))
    # a shorter run-in answers for its own stretch: 0.45 m before the entry is 0.6 m before the middle, its arc ends there
    short = dict(PASSAGE, run_in_m=0.45)
    late = [(6.5, 12.6), (7.3, 12.6), (7.825, 13.15), (7.825, 14.40), (7.825, 15.2)]
    assert rep.gate(requests(20), off, good[:19] + [result(late, [short])]) == []
    assert rep.gate(requests(20), off, good[:19] + [result(late, [dict(PASSAGE)])]) != []
    assert any("approach pose" in p for p in rep.gate(requests(20), [result(CROOKED, turns=(1,))] * 20,
                                                      good[:19] + [result(STRAIGHT, [PASSAGE], turns=(1,))]))
    far = [(5.0, 12.5), (6.0, 12.5), (7.3, 12.5)] + STRAIGHT[2:]
    # Task 5 review I2: along the axis but beside it, through the approach pose first
    swerved = [(6.5, 12.5), (7.3, 12.5), (7.825, 12.95), (8.225, 13.0), (8.225, 14.4), (7.825, 14.4), (7.825, 15.2)]
    assert any("beside" in p for p in rep.gate(requests(20), off, good[:19] + [result(swerved, [PASSAGE])]))
    # straight up to the passage, bent inside it or before the exit pose, or without the exit pose on it
    inside = STRAIGHT[:3] + [(7.825, 13.80), (7.95, 14.0), (7.95, 14.2), (7.825, 14.40), (7.825, 15.2)]
    assert any("heading" in p for p in rep.gate(requests(20), off, good[:19] + [result(inside, [PASSAGE])]))
    missed = STRAIGHT[:3] + [(7.825, 13.95), (8.4, 15.2)]
    assert any("exit pose" in p for p in rep.gate(requests(20), off, good[:19] + [result(missed, [PASSAGE])]))
    no_exit = dict(PASSAGE, exit_pose=False, run_out_m=0.0)
    assert rep.gate(requests(20), off, good[:19] + [result(missed, [no_exit])]) == []
    # a turn in place behind the door, near the exit pose
    behind = STRAIGHT[:4] + [(7.825, 14.8), (7.2, 15.2)]
    turning = [result(CROOKED, turns=(1,))] * 20
    assert any("exit pose" in p for p in rep.gate(requests(20), turning, good[:19] + [result(behind, [PASSAGE], turns=(4,))]))
    # the same passages as off, as often and in the same direction
    twice = STRAIGHT + [(8.0, 15.2), (8.0, 12.0)]
    assert any("crosses" in p for p in rep.gate(requests(20), off, good[:19] + [result(twice, [PASSAGE])]))
    # an exit pose alone (the start in the run-in): its stretch is checked as well
    alone = dict(PASSAGE, run_in_m=0.0, reason="start inside the run-in")
    inner = [(7.825, 13.2), (7.825, 14.4), (7.825, 15.2)]
    assert rep.gate(requests(20), off, good[:19] + [result(inner, [alone])]) == []
    bowed = [(7.825, 13.2), (7.95, 13.7), (7.95, 14.0), (7.825, 14.4), (7.825, 15.2)]
    assert rep.gate(requests(20), off, good[:19] + [result(bowed, [alone])]) != []
    assert any("more often" in p for p in rep.gate(requests(20), off, good[:19] + [result(far, [PASSAGE], turns=(1,))]))
    assert rep.gate(requests(20), [result(CROOKED, turns=(1,))] * 20, good[:19] + [result(far, [PASSAGE], turns=(1,))]) == []


def test_counts_must_match():
    with pytest.raises(ValueError, match="3 requests"):
        rep.summarize(requests(3), [result(CROOKED)] * 3, [result(STRAIGHT, [PASSAGE])] * 2)
    with pytest.raises(ValueError, match="requests"):
        rep.gate(requests(1), [], [result(STRAIGHT, [PASSAGE])])


def test_main_prints_and_gates(tmp_path, capsys):
    def write(name, rows):
        path = tmp_path / name
        path.write_text("".join(json.dumps(r) + "\n" for r in rows))
        return str(path)
    req = tmp_path / "requests.json"
    req.write_text(json.dumps({"description": "x", "requests": requests(2)}))
    off, on = write("off.jsonl", [result(CROOKED)] * 2), write("on.jsonl", [result(STRAIGHT, [PASSAGE])] * 2)
    assert rep.main(["--requests", str(req), "--off", off, "--on", on, "--gate"]) == 0
    assert "applied 2" in capsys.readouterr().out
    bad = write("bad.jsonl", [result(CROOKED, [PASSAGE])] * 2)
    assert rep.main(["--requests", str(req), "--off", off, "--on", bad, "--gate"]) == 1
    assert "GATE" in capsys.readouterr().out
    assert rep.main(["--requests", str(req), "--off", off, "--on", bad]) == 0
