"""Tests of medium_diag.py (the medium-planner diagnosis, plan docs/superpowers/plans/2026-11-22-medium-diagnosis.md)."""
import json
import struct
import zlib

import pytest

import medium_diag as md
import plant_stream as ps


def write_log(path, frames, split=None):
    """A run log of encoded frames, in two chunks when `split` (the index of the second chunk's first frame)."""
    parts = [frames] if split is None else [frames[:split], frames[split:]]
    data = b"MMRUNLG1"
    for part in parts:
        raw = b"".join(part)
        packed = zlib.compress(raw)
        data += struct.pack("<II", len(raw), len(packed)) + packed
    path.write_bytes(data)
    return path


def hello(**extra):
    return ps.encode(ps.HELLO, {"schema": 3, **extra}, [])


def state(t, x=0.0):
    return ps.encode(ps.STATE, {"t": t}, [[x, 0.0, 0.0]])


def test_fingerprint_ignores_the_hello_only(tmp_path):
    body = [state(0.02), state(0.04, 0.1), state(0.06, 0.2)]
    a = write_log(tmp_path / "a.mmlog", [hello(provenance={"git_commit": "aaa"})] + body)
    b = write_log(tmp_path / "b.mmlog", [hello(provenance={"git_commit": "bbb"}, config={"seed_detail": False})] + body,
                  split=2)
    c = write_log(tmp_path / "c.mmlog", [hello()] + body[:2] + [state(0.06, 0.3)])
    assert md.log_fingerprint(a) == md.log_fingerprint(b)  # another Hello, another chunking: the same frames
    assert md.log_fingerprint(a) != md.log_fingerprint(c)  # one frame changed


def test_the_fingerprint_without_a_header_field_sets_logs_with_and_without_it_equal(tmp_path, capsys):
    # Phase 6 (the whole-branch review's I2): four seed workers write `lanes` into every Plans header; the plans are
    # the serial run's at the round's budget, and the check of that must leave the field out
    def plans(t, x, **extra):
        return ps.encode(ps.PLANS, {"t": t, "status": "ok", **extra}, [[x, 0.0]])
    serial = write_log(tmp_path / "serial.mmlog", [hello(), state(0.02), plans(0.4, 1.0), plans(0.8, 2.0)])
    workers = write_log(tmp_path / "workers.mmlog", [hello(), state(0.02), plans(0.4, 1.0, lanes=[[0, 1], [2, 3]]),
                                                     plans(0.8, 2.0, lanes=[[0], [1]])], split=2)
    other = write_log(tmp_path / "other.mmlog", [hello(), state(0.02), plans(0.4, 1.0, lanes=[[0, 1]]), plans(0.8, 2.5)])
    assert md.log_fingerprint(serial) != md.log_fingerprint(workers)
    assert md.log_fingerprint(serial, drop=("lanes",)) == md.log_fingerprint(workers, drop=("lanes",))
    assert md.log_fingerprint(serial, drop=("lanes",)) != md.log_fingerprint(other, drop=("lanes",))
    assert md.main(["fingerprint", str(serial), str(workers), "--drop", "lanes"]) == 0
    assert "EQUAL" in capsys.readouterr().out
    assert md.main(["fingerprint", str(serial), str(workers)]) == 1
    assert md.main(["fingerprint", str(serial), str(other), "--drop", "lanes"]) == 1
    assert "DIFFERENT" in capsys.readouterr().out


# --- Task 2: cycles, states, stall onset, fork point, classes, report ---

def plan(t, status="ok", seeds=None, seed="previous", waiting=False, feasible_b5=None):
    rows = seeds if seeds is not None else [["previous", 1.0, 1 if status == "ok" else 0, 1.0, 0]]
    header = {"t": t, "status": status, "seed": seed, "full_multistart": False, "waiting": waiting, "seeds": rows}
    if feasible_b5 is not None:  # the plans header carries it only with a planning extra (Phase 5B slice 2)
        header["feasible_b5"] = feasible_b5
    return ps.encode(ps.PLANS, header, [[], []])


def pose_state(t, x, status="ok", fallback="", gate=(0.0, 0.0, 0), q0=0.0):
    return ps.encode(ps.STATE, {"t": t, "status": status, "fallback": fallback, "gate": list(gate)},
                     [[x, 0.0, 0.0, q0] + [0.0] * 5, [0.0] * 9, [0.0] * 8])


def run_frames(t_end, x_of, plans):
    """States every 0.1 s to t_end with x = x_of(t); `plans` are (t, status) pairs."""
    frames, k = [hello()], 0
    while k * 0.1 <= t_end + 1e-9:
        t = round(k * 0.1, 6)
        frames.append(pose_state(t, x_of(t)))
        frames += [plan(*p[:2], feasible_b5=p[2] if len(p) > 2 else None) for p in plans if abs(p[0] - t) < 1e-9]
        k += 1
    return frames


def moving_until(t_stop):
    return lambda t: 0.5 * min(t, t_stop)  # 0.5 m/s, then still


def plans_every(t0, t1, status):
    return [(round(t0 + 0.4 * i, 6), status) for i in range(int(round((t1 - t0) / 0.4)) + 1)]


def load_frames(tmp_path, frames, name="run.mmlog"):
    return md.frames_of(write_log(tmp_path / name, frames))


def test_persistent_infeasibility_is_the_fork(tmp_path):
    frames = load_frames(tmp_path, run_frames(30.0, moving_until(12.4), plans_every(0.0, 11.6, "ok") + plans_every(12.0, 30.0, "infeasible")))
    fork = md.fork_point(md.cycles(frames), md.states(frames), reached=False)
    assert fork == {"kind": "infeasible", "t": 12.0}


def test_a_late_recovery_is_not_persistent(tmp_path):
    plans = plans_every(0.0, 11.6, "ok") + plans_every(12.0, 14.0, "infeasible") + [(14.4, "ok"), (14.8, "ok"),
             (15.2, "ok"), (15.6, "ok")] + plans_every(16.0, 30.0, "infeasible")
    frames = load_frames(tmp_path, run_frames(30.0, moving_until(16.0), plans))
    assert md.fork_point(md.cycles(frames), md.states(frames), reached=False) == {"kind": "infeasible", "t": 16.0}


def test_no_infeasibility_forks_at_the_stall_onset(tmp_path):
    frames = load_frames(tmp_path, run_frames(60.0, moving_until(20.0), plans_every(0.0, 60.0, "ok")))
    onset = md.stall_onset(md.states(frames))
    assert onset == pytest.approx(19.9, abs=0.11)  # the last 0.05 m step before the robot stops at x 10
    assert md.fork_point(md.cycles(frames), md.states(frames), reached=False) == {"kind": "stall_onset", "t": onset}


def test_an_infeasible_streak_long_after_the_stall_is_not_the_cause(tmp_path):
    # the robot stops at 20 s on ok plans; F2 goes infeasible only at 30 s: the stall's onset is the fork
    frames = load_frames(tmp_path, run_frames(60.0, moving_until(20.0), plans_every(0.0, 29.6, "ok") + plans_every(30.0, 60.0, "infeasible")))
    assert md.fork_point(md.cycles(frames), md.states(frames), reached=False)["kind"] == "stall_onset"


def test_plans_infeasible_at_f2s_margin_but_feasible_for_b5_are_not_the_fork(tmp_path):
    # Phase 5B slice 2 (Task 4 review I3): with a planning extra, a plan infeasible at F2's margin that B5 can follow
    # (feasible_b5) is followed under medium_feasibility b5: the stall is not F2's infeasibility, and B5 did not fall
    # back; the run counts those cycles
    followed = [(t, "infeasible", True) for t, _ in plans_every(12.0, 60.0, "infeasible")]
    frames = load_frames(tmp_path, run_frames(60.0, moving_until(12.4), plans_every(0.0, 11.6, "ok") + followed))
    cs, xs = md.cycles(frames), md.states(frames)
    fork = md.fork_point(cs, xs, reached=False)
    assert fork["kind"] == "stall_onset"
    assert md.classify(cs, xs, fork) == "ok_plan_b5_creep"
    assert md.infeasible_followed(cs) == len(followed)
    # the same streak not feasible for B5 is the fork, as without the extra
    refused = [(t, "infeasible", False) for t, _ in plans_every(12.0, 60.0, "infeasible")]
    frames = load_frames(tmp_path, run_frames(60.0, moving_until(12.4), plans_every(0.0, 11.6, "ok") + refused), "b.mmlog")
    assert md.fork_point(md.cycles(frames), md.states(frames), reached=False) == {"kind": "infeasible", "t": 12.0}
    assert md.infeasible_followed(md.cycles(frames)) == 0


def passage_plan(t, s0, passage, winner_passable, seed="previous", status="ok"):
    """A Plans frame with Phase 5B slice 3a's passage fields: the winner `seed` and one other seed."""
    rows = [[seed, 1.0, 1, 1.0, 0], ["fold", 2.0, 1, 0.5, 0]]
    return ps.encode(ps.PLANS, {"t": t, "status": status, "seed": seed, "full_multistart": False, "waiting": False,
                                "seeds": rows, "s0": s0, "passage": list(passage),
                                "passable": [winner_passable, not winner_passable]}, [[], []])


def test_passage_posture_is_whether_the_winner_was_passable_near_the_passage(tmp_path):
    # Phase 5B slice 3a: the winner's posture class on the last judged cycle with the base from commit_m before the
    # passage to its narrowest point; a winner that turns passable only once the base is inside the passage counts
    far = [passage_plan(0.4 * i, 0.3 * i, (4.3, 5.9, 5.0), False) for i in range(5)]  # s0 up to 1.2: not yet near
    turning = [passage_plan(10.0 + 0.4 * i, 3.5 + 0.2 * i, (4.3, 5.9, 5.0), i >= 5) for i in range(8)]
    stuck = [passage_plan(10.0 + 0.4 * i, 3.5 + 0.2 * i, (4.3, 5.9, 5.0), False) for i in range(8)]
    assert md.passage_posture(load_frames(tmp_path, [hello()] + far + turning, "a.mmlog")) is True
    assert md.passage_posture(load_frames(tmp_path, [hello()] + far + stuck, "b.mmlog")) is False
    # a passable winner only far before the passage does not count
    early = [passage_plan(0.4 * i, 0.3 * i, (4.3, 5.9, 5.0), True) for i in range(5)]
    assert md.passage_posture(load_frames(tmp_path, [hello()] + early + stuck, "c.mmlog")) is False
    # a brief passable winner that falls back to blocked (the stalled straight_4 s1: 2 cycles of 151) is blocked
    flicker = [passage_plan(10.0 + 0.4 * i, 3.5 + 0.2 * i, (4.3, 5.9, 5.0), i in (1, 2)) for i in range(8)]
    assert md.passage_posture(load_frames(tmp_path, [hello()] + far + flicker, "e.mmlog")) is False
    # passable before the narrowest point and blocked at the exit (Task 6 review: the exit flicker) is passable
    exit_flicker = [passage_plan(10.0 + 0.4 * i, 4.3 + 0.2 * i, (4.3, 5.9, 5.0), i < 4) for i in range(6)]
    assert md.passage_posture(load_frames(tmp_path, [hello()] + far + exit_flicker, "f.mmlog")) is True
    # a robot stuck just before the narrowest point: its later infeasible winners do not count (e3_gap_straight_4 s1
    # with the passage scanned from the robot on: the passage's start and narrowest point move with a robot inside it)
    stuck_inside = [passage_plan(10.0 + 0.4 * i, 4.4 + 0.1 * i, (4.4 + 0.1 * i, 5.9, 5.2), False) for i in range(5)]
    late = [passage_plan(12.0 + 0.4 * i, 4.9, (4.9, 5.9, 5.3), True, status="infeasible") for i in range(5)]
    assert md.passage_posture(load_frames(tmp_path, [hello()] + far + stuck + stuck_inside + late, "g.mmlog")) is False
    # no passage fields (the switch off): None
    assert md.passage_posture(load_frames(tmp_path, [hello(), plan(0.0), plan(0.4)], "d.mmlog")) is None


def test_reached_run_has_no_fork(tmp_path):
    frames = load_frames(tmp_path, run_frames(20.0, moving_until(20.0), plans_every(0.0, 20.0, "ok")))
    assert md.fork_point(md.cycles(frames), md.states(frames), reached=True) is None


def test_short_and_detailed_rows_parse(tmp_path):
    detailed = ["fold", 2.0, 0, 0.5, 0, 0.03, 0.03, 0.0, 0.0, 0.0, 15, 0, 1, "left", "panel", "brace", 0.02, 1.28, 1,
                {"progress": 1.5, "comfort": 0.2}]
    frames = load_frames(tmp_path, [hello(), plan(0.4, "infeasible", seeds=[["previous", 1.0, 0, 1.0, 0], detailed])])
    seeds = md.cycles(frames)[0]["seeds"]
    assert seeds[0]["name"] == "previous" and seeds[0]["collision_m"] is None and seeds[0]["interrupted"] is None
    assert seeds[0]["cost_terms"] is None
    assert seeds[1] == {"name": "fold", "merit": 2.0, "feasible": False, "progress_m": 0.5, "merged": False,
                        "slack": 0.03, "collision_m": 0.03, "torque": 0.0, "speed_mps": 0.0, "hull": 0.0,
                        "iterations": 15, "converged": False, "resumed": True, "homotopy": "left",
                        "deepest_link": "panel", "deepest_obstacle": "brace", "deepest_distance": 0.02,
                        "deepest_t": 1.28, "interrupted": True, "cost_terms": {"progress": 1.5, "comfort": 0.2}}


def write_run(root, name, frames, summary):
    d = root / name
    d.mkdir(parents=True)
    write_log(d / "run.mmlog", frames)
    (d / "summary.json").write_text(json.dumps(summary))
    return d


def test_unreadable_and_b5_only_logs_are_classified(tmp_path):
    runs = tmp_path / "runs"
    write_run(runs, "c1-f2-realistic-s1", run_frames(20.0, moving_until(20.0), plans_every(0.0, 20.0, "ok")),
              {"cell": "c1", "seed": 1, "reached": True})
    bad = write_run(runs, "c1-f2-realistic-s2", run_frames(20.0, moving_until(5.0), []), {"cell": "c1", "seed": 2, "reached": False})
    (bad / "run.mmlog").write_bytes(b"MMRUNLG1" + b"\x00" * 3)  # no whole chunk: no Hello
    write_run(runs, "c1-b5-realistic-s3", run_frames(30.0, moving_until(5.0), []), {"cell": "c1", "seed": 3, "reached": False})
    records = md.diagnose_runs(runs)
    assert {r["run"]: r["class"] for r in records} == {"c1-f2-realistic-s1": "reached", "c1-f2-realistic-s2": "unreadable",
                                                       "c1-b5-realistic-s3": "no_medium"}


def stalled_run(stop, plan_status, b5_status="ok", fallback="", t_end=60.0, plan_waiting=False):
    """The base moves at 0.5 m/s until `stop`; afterwards B5 reports `b5_status`/`fallback`; F2's plans before the stop
    are ok and from 1.0 s before it `plan_status` (with `plan_waiting`)."""
    frames = [hello()]
    for k in range(int(round(t_end / 0.1)) + 1):
        t = round(k * 0.1, 6)
        after = t > stop
        frames.append(pose_state(t, 0.5 * min(t, stop), status=b5_status if after else "ok",
                                 fallback=fallback if after else "", gate=(0.01, 0.0, 1) if after and b5_status == "holding" else (0.0, 0.0, 0)))
        if k % 4 == 0:
            st = plan_status if t >= stop - 1.0 else "ok"
            frames.append(plan(t, st, waiting=plan_waiting and t >= stop - 1.0))
    return frames


def test_classes_of_stalls(tmp_path):
    # Task 2 review I2: the classes name the layer that stopped (F2 infeasible with B5's gate holding or on its
    # fallback; F2 ok with B5 held, B5 creeping, or F2 waiting); B5's "infeasible" fallback is not a hold
    root = tmp_path / "runs"
    cases = {1: stalled_run(20.0, "infeasible", "holding"), 2: stalled_run(20.0, "infeasible", "ok", "infeasible"),
             3: stalled_run(20.0, "ok", "holding"), 4: stalled_run(20.0, "ok", "ok"),
             5: stalled_run(20.0, "ok", "ok", plan_waiting=True), 6: stalled_run(58.0, "ok", "ok"),
             7: stalled_run(20.0, "ok", "ok", "infeasible")}
    for seed, frames in cases.items():
        write_run(root, f"c-f2-realistic-s{seed}", frames, {"cell": "c", "seed": seed, "reached": False})
    classes = {r["seed"]: r["class"] for r in md.diagnose_runs(root)}
    assert classes == {1: "infeasible_gate_hold", 2: "infeasible_b5_fallback", 3: "ok_plan_b5_held",
                       4: "ok_plan_b5_creep", 5: "f2_waiting", 6: "timeout_moving", 7: "ok_plan_b5_creep"}


def test_arm_drift_is_not_progress(tmp_path):
    # Task 2 review C1: the base parks at 20 s while a joint drifts 0.06 rad every 5 s to the end: the robot stopped at
    # 20 s (not at the last drift), and the run did not time out moving
    frames = [hello()]
    for k in range(601):
        t = round(k * 0.1, 6)
        frames.append(pose_state(t, 0.5 * min(t, 20.0), q0=0.06 * int(t // 5.0)))
        if k % 4 == 0:
            frames.append(plan(t, "ok"))
    frames = load_frames(tmp_path, frames)
    assert md.stall_onset(md.states(frames)) == pytest.approx(19.9, abs=0.11)
    assert md.classify(md.cycles(frames), md.states(frames), md.fork_point(md.cycles(frames), md.states(frames), False)) \
        == "ok_plan_b5_creep"


def test_the_streak_counts_until_the_stop(tmp_path):
    # Task 2 review I1: F2 infeasible from 12 s to the stop (12.4 s), then ok and waiting cycles in the 45 s after it:
    # the streak runs to the stop, so the fork is 12.0 s
    plans = plans_every(0.0, 11.6, "ok") + plans_every(12.0, 12.4, "infeasible") + plans_every(12.8, 60.0, "ok")
    frames = load_frames(tmp_path, run_frames(60.0, moving_until(12.4), plans))
    assert md.fork_point(md.cycles(frames), md.states(frames), reached=False) == {"kind": "infeasible", "t": 12.0}


def test_bad_or_missing_summaries_are_reported_not_fatal(tmp_path):
    # Task 2 review M3: a bad summary, a directory without one, a summary without `reached` and a log without States
    root = tmp_path / "runs"
    write_run(root, "c-f2-realistic-s1", run_frames(20.0, moving_until(20.0), plans_every(0.0, 20.0, "ok")),
              {"cell": "c", "seed": 1, "reached": True})
    (write_run(root, "c-f2-realistic-s2", run_frames(5.0, moving_until(5.0), []), {}) / "summary.json").write_text("{")
    (root / "c-f2-realistic-s3").mkdir()
    write_run(root, "c-f2-realistic-s4", run_frames(20.0, moving_until(5.0), plans_every(0.0, 20.0, "ok")), {"cell": "c", "seed": 4})
    write_run(root, "c-f2-realistic-s5", [hello(), plan(0.4, "ok")], {"cell": "c", "seed": 5, "reached": False})
    classes = {r["run"]: r["class"] for r in md.diagnose_runs(root)}
    assert classes == {"c-f2-realistic-s1": "reached", "c-f2-realistic-s2": "unreadable", "c-f2-realistic-s3": "unreadable",
                       "c-f2-realistic-s4": "unreadable", "c-f2-realistic-s5": "unreadable"}


def test_report_counts_per_cell(tmp_path):
    root = tmp_path / "runs"
    write_run(root, "a-f2-realistic-s1", run_frames(20.0, moving_until(20.0), plans_every(0.0, 20.0, "ok")),
              {"cell": "a", "seed": 1, "reached": True})
    write_run(root, "a-f2-realistic-s2", run_frames(60.0, moving_until(12.4), plans_every(0.0, 11.6, "ok") + plans_every(12.0, 60.0, "infeasible")),
              {"cell": "a", "seed": 2, "reached": False})
    out = tmp_path / "out"
    md.write_report(md.diagnose_runs(root), out)
    text = (out / "report.md").read_text()
    assert "| a | 2 | 1 |" in text and "infeasible_b5_fallback 1" in text
    points = json.loads((out / "fork_points.json").read_text())
    # review M5: where the robot stopped, when, and B5's state there
    assert points == [{"run": "a-f2-realistic-s2", "cell": "a", "seed": 2, "kind": "infeasible", "t": 12.0,
                       "class": "infeasible_b5_fallback", "stop_t": pytest.approx(12.3, abs=0.11),
                       "stop_x": pytest.approx(6.15, abs=0.11), "stop_y": 0.0, "b5_status": "ok", "b5_fallback": ""}]


# --- Task 3: the seed table and the layer view ---

def test_seed_table_lists_only_seeds_tried(tmp_path):
    rows = [["previous", 1.0, 1, 1.0, 0], ["fold", 3.0, 0, 0.4, 0, 0.02, 0.02, 0.0, 0.0, 0.0, 15, 0, 0, "lowered",
                                            "panel", "beam", 0.03, 1.6, 0]]
    frames = load_frames(tmp_path, [hello(), plan(0.4, "ok", seeds=rows), plan(0.8, "ok"), plan(1.2, "ok")])
    table = md.seed_table(md.cycles(frames), 0.0, 1.0)
    assert [r["t"] for r in table] == [0.4, 0.8]
    assert table[0]["winner"] == "previous"
    assert set(table[0]["seeds"]) == {"previous", "fold"} and "fold_back" not in table[0]["seeds"]
    assert table[0]["seeds"]["fold"]["deepest_obstacle"] == "beam" and table[0]["seeds"]["fold"]["feasible"] is False


def test_layer_at_reports_b5_holding_on_a_feasible_plan(tmp_path):
    frames = [hello(), plan(10.0, "ok")]
    frames += [pose_state(10.0 + 0.1 * k, 5.0, status="holding", gate=(0.02, 0.01, 1)) for k in range(5)]
    frames = load_frames(tmp_path, frames)
    view = md.layer_at(md.cycles(frames), md.states(frames), 10.3)
    assert view == {"t": 10.3, "medium": "ok", "plan_feasible": True, "winner": "previous", "b5_status": "holding",
                    "fallback": "", "gate": [0.02, 0.01, 1], "x": 5.0, "y": 0.0}


# --- Phase 5B Task 0: the passage turn before the R4 door plane (door_turn) ---

def door_state(t, y, q):
    return ps.encode(ps.STATE, {"t": t, "status": "ok", "fallback": "", "gate": [0.0, 0.0, 0]},
                     [[7.8, y, 1.5708] + list(q), [0.0] * 9, [0.0] * 8])


def display_plan(t, samples):
    """A Plans frame whose display block holds `samples`: [t, x, y, yaw, q0..q5] each."""
    return ps.encode(ps.PLANS, {"t": t, "status": "ok", "seed": "previous", "full_multistart": False, "waiting": False,
                                "seeds": []}, [[], [v for s in samples for v in s]])


def ramp(t, t0, t1, top):
    return top * min(max((t - t0) / (t1 - t0), 0.0), 1.0)


def door_run(plans=()):
    """The base crosses y 13.75 at t 20.0 (0.2 m/s); joint 3 turns 0 -> 0.9 rad over t 17-19."""
    frames, k = [hello()], 0
    while k * 0.1 <= 24.0 + 1e-9:
        t = round(k * 0.1, 6)
        frames.append(door_state(t, 13.75 + 0.2 * (t - 20.0) + 1e-6, [0.0, 0.0, 0.0, ramp(t, 17.0, 19.0, 0.9), 0.0, 0.0]))
        frames += [display_plan(pt, s) for pt, s in plans if abs(pt - t) < 1e-9]
        k += 1
    return frames


def test_door_turn_measures_the_executed_half_turn(tmp_path):
    r = md.door_turn(load_frames(tmp_path, door_run()))
    assert r["joint"] == 3
    assert abs(r["t_cross"] - 20.0) < 0.05
    assert abs(r["exec_half_s"] - 2.0) < 0.05


def test_door_turn_reads_each_plans_own_turn_and_pose(tmp_path):
    # Made at t 16.0 (4 s before the crossing): its base crosses at plan time 4.0, joint 4 turns 1.0 rad over 3.0-3.6.
    samples = [[round(0.1 * i, 6), 7.8, 13.75 + 0.2 * (0.1 * i - 4.0) + 1e-6, 1.5708,
                0.0, 0.0, 0.0, 0.0, ramp(0.1 * i, 3.0, 3.6, 1.0), 0.0] for i in range(81)]
    r = md.door_turn(load_frames(tmp_path, door_run(plans=[(16.0, samples)])))
    entry = [p for p in r["plans"] if p["before_s"] == 4]
    assert len(entry) == 1
    assert abs(entry[0]["half_s"] - 0.7) < 0.05  # review M2: within half a 0.1 s sample
    assert entry[0]["pose_diff"] > 0.5  # it passes in another pose than the executed one


def test_door_turn_without_a_crossing_is_none(tmp_path):
    frames = [hello()] + [door_state(round(0.1 * k, 6), 12.0, [0.0] * 6) for k in range(50)]
    assert md.door_turn(load_frames(tmp_path, frames)) is None


# --- Phase 5B Task 0: the beam's side swings and fold_back wins (beam_swing) ---

def homotopy_plan(t, homotopy, seed="previous"):
    return ps.encode(ps.PLANS, {"t": t, "status": "ok", "seed": seed, "homotopy": homotopy, "full_multistart": False,
                                "waiting": False, "seeds": []}, [[], []])


def test_beam_swing_counts_side_swings_and_fold_back_wins(tmp_path):
    frames = load_frames(tmp_path, [hello(), homotopy_plan(0.4, "comfort"), homotopy_plan(0.8, "lowered", "fold_back"),
                                    homotopy_plan(1.2, "left+lowered", "vertical_carry"), homotopy_plan(1.6, "comfort")])
    assert md.beam_swing(frames) == {"side_swing": True, "fold_back_wins": 1}


def test_beam_swing_without_a_side_homotopy(tmp_path):
    frames = load_frames(tmp_path, [hello(), homotopy_plan(0.4, "comfort"), homotopy_plan(0.8, "lowered")])
    assert md.beam_swing(frames) == {"side_swing": False, "fold_back_wins": 0}


def test_fewer_stalls_is_a_one_sided_fisher_test():
    assert md.fewer_stalls_p(40, 160, 74, 160) < 0.05  # clearly fewer
    assert md.fewer_stalls_p(70, 160, 74, 160) > 0.05  # noise
    assert md.fewer_stalls_p(80, 160, 74, 160) > 0.5  # more is never "fewer"



# --- Task 0 review fixes (I1, I2, M1-M3) ---

def turning_plan_samples(cross_tau=4.0, joint=4, top=1.0, t0=3.0, t1=3.6):
    return [[round(0.1 * i, 6), 7.8, 13.75 + 0.2 * (0.1 * i - cross_tau) + 1e-6, 1.5708]
            + [ramp(0.1 * i, t0, t1, top) if j == joint else 0.0 for j in range(6)] for i in range(81)]


def test_set_summary_counts_a_door_run_by_its_whole_script(tmp_path):
    # I1: the last goal reached but an earlier one failed (script_success false): not reached.
    write_run(tmp_path, "r4_from_west-f2-realistic-lattice-s1", door_run(),
              {"cell": "r4_from_west", "seed": 1, "reached": True, "script_success": False, "plant_contacts": 0})
    assert md.set_summary(tmp_path)["reached"] == 0


def test_set_summary_classes_a_failed_goal_script_whose_last_goal_was_reached(tmp_path, monkeypatch):
    # Task 2 review M6: the run's last goal reached (diagnose_run: "reached"), an earlier one failed: not "reached"
    write_run(tmp_path, "r4_from_west-f2-realistic-lattice-s1", door_run(),
              {"cell": "r4_from_west", "seed": 1, "reached": True, "script_success": False, "plant_contacts": 0})
    real = md.diagnose_run
    monkeypatch.setattr(md, "diagnose_run", lambda d: {**real(d), "class": "reached", "reached": True})
    assert md.set_summary(tmp_path)["classes"] == {"goal_script_failed": 1}


def test_set_summary_counts_reached_per_cell(tmp_path):
    # Phase 5B Task 2 (the gate's "no passing cell failing more"): reached and runs per cell.
    for name, cell, ok in (("a-s1", "a", True), ("a-s2", "a", False), ("b-s1", "b", True)):
        write_run(tmp_path, name, door_run(), {"cell": cell, "seed": 1, "reached": ok, "script_success": ok,
                                               "plant_contacts": 0})
    assert md.set_summary(tmp_path)["cells"] == {"a": [1, 2], "b": [1, 1]}


def test_cell_regressions_flag_only_a_clear_rise_in_failures():
    # a cell failing in more runs, one-sided Fisher p < 0.05 against the baseline's cell; a cell new to the set is skipped
    base = {"a": [20, 20], "b": [18, 20], "c": [10, 20]}
    new = {"a": [14, 20], "b": [17, 20], "c": [12, 20], "d": [0, 20]}
    assert md.cell_regressions(new, base) == [("a", 14, 20, 20, 20)]


def test_door_turn_without_a_turn_has_no_half_time(tmp_path):
    # I2: an arm that never turns (or turns out and back) is not an early turn.
    frames = [hello()] + [door_state(round(0.1 * k, 6), 13.75 + 0.2 * (0.1 * k - 20.0) + 1e-6, [0.0] * 6)
                          for k in range(241)]
    flat = [[round(0.1 * i, 6), 7.8, 13.75 + 0.2 * (0.1 * i - 4.0) + 1e-6, 1.5708] + [0.0] * 6 for i in range(81)]
    frames.insert(161, display_plan(16.0, flat))
    r = md.door_turn(load_frames(tmp_path, frames))
    assert r["exec_half_s"] is None
    assert all(p["half_s"] is None for p in r["plans"])


def test_door_turn_skips_a_plan_much_older_than_its_lead(tmp_path):
    # M1: the only plan, made 8 s before the crossing, crosses within its 8 s; it is not the "4 s before" plan.
    r = md.door_turn(load_frames(tmp_path, door_run(plans=[(12.0, turning_plan_samples(cross_tau=7.9))])))
    assert [p for p in r["plans"] if p["before_s"] == 4] == []


def test_door_turn_ignores_infeasible_plans(tmp_path):
    frames = door_run()
    bad = ps.encode(ps.PLANS, {"t": 16.0, "status": "infeasible", "seed": "previous", "full_multistart": False,
                               "waiting": False, "seeds": []}, [[], [v for s in turning_plan_samples() for v in s]])
    frames.insert(162, bad)
    assert md.door_turn(load_frames(tmp_path, frames))["plans"] == []


def test_beam_swing_reads_only_ok_plans_and_both_sides(tmp_path):
    # M3: an infeasible cycle's winner and homotopy are not a choice the robot followed.
    bad = ps.encode(ps.PLANS, {"t": 0.8, "status": "infeasible", "seed": "fold_back", "homotopy": "left",
                               "full_multistart": False, "waiting": False, "seeds": []}, [[], []])
    frames = load_frames(tmp_path, [hello(), homotopy_plan(0.4, "comfort"), bad])
    assert md.beam_swing(frames) == {"side_swing": False, "fold_back_wins": 0}
    frames = load_frames(tmp_path, [hello(), homotopy_plan(0.4, "right")], name="b.mmlog")
    assert md.beam_swing(frames)["side_swing"] is True


# --- Phase 5B Task 11: the half-turn as a distance (the door bar since 2026-11-28) ---

def test_door_turn_measures_the_half_turn_distance_along_the_bases_path(tmp_path):
    # door_run: half the turn at t 18.0, the crossing at t 20.0, 0.2 m/s: 0.4 m of path before the plane.
    r = md.door_turn(load_frames(tmp_path, door_run()))
    assert abs(r["exec_half_m"] - 0.4) < 0.03


def test_door_turn_half_distance_is_path_length_not_the_distance_to_the_plane(tmp_path):
    # The base drives 0.3 m/s sideways (x) as well as 0.2 m/s north: the path from the half-turn is 2 s x 0.36 m/s.
    frames, k = [hello()], 0
    while k * 0.1 <= 24.0 + 1e-9:
        t = round(k * 0.1, 6)
        frames.append(ps.encode(ps.STATE, {"t": t, "status": "ok", "fallback": "", "gate": [0.0, 0.0, 0]},
                                [[2.0 + 0.3 * t, 13.75 + 0.2 * (t - 20.0) + 1e-6, 1.5708,
                                  0.0, 0.0, 0.0, ramp(t, 17.0, 19.0, 0.9), 0.0, 0.0], [0.0] * 9, [0.0] * 8]))
        k += 1
    r = md.door_turn(load_frames(tmp_path, frames))
    assert abs(r["exec_half_m"] - 2.0 * (0.2 ** 2 + 0.3 ** 2) ** 0.5) < 0.04


def test_door_turn_without_a_turn_has_no_half_distance(tmp_path):
    frames = [hello()] + [door_state(round(0.1 * k, 6), 13.75 + 0.2 * (0.1 * k - 20.0) + 1e-6, [0.0] * 6)
                          for k in range(241)]
    assert md.door_turn(load_frames(tmp_path, frames))["exec_half_m"] is None


def test_set_summary_reports_the_median_half_turn_distance(tmp_path):
    write_run(tmp_path, "r4_from_west-f2-realistic-lattice-s1", door_run(),
              {"cell": "r4_from_west", "seed": 1, "reached": True, "script_success": True, "plant_contacts": 0})
    assert abs(md.set_summary(tmp_path)["door_half_turn_m"] - 0.4) < 0.03


# --- Phase 5B Task 12: where the winner turns passable for good, and the passable winners lost (passable_commit) ---

def commit_plan(t, s0, narrowest, winner, seeds, status="ok"):
    """A Plans frame at the passage (narrowest point `narrowest`): `seeds` are (name, feasible, passable) rows."""
    rows = [[name, 1.0, 1 if feasible else 0, 1.0, 0] for name, feasible, _ in seeds]
    return ps.encode(ps.PLANS, {"t": t, "status": status, "seed": winner, "full_multistart": False, "waiting": False,
                                "seeds": rows, "s0": s0, "passage": [narrowest - 0.5, narrowest + 1.0, narrowest],
                                "passable": [p for _, _, p in seeds]}, [[], []])


def commit_run(cycles, cross=True):
    """An earlier passage (all passable, to be ignored), then `cycles` (winner, seeds) 0.4 s apart at the R4 passage
    (narrowest point at s 20.0) from s0 17.0 in 0.2 m steps; the base crosses the plane after them when `cross`."""
    frames = [hello()]
    frames += [commit_plan(0.4 * i, 1.0 + 0.2 * i, 5.0, "previous", [("previous", True, True)]) for i in range(5)]
    frames += [commit_plan(10.0 + 0.4 * i, 17.0 + 0.2 * i, 20.0, w, s) for i, (w, s) in enumerate(cycles)]
    frames.append(door_state(20.0, 13.80 if cross else 13.0, [0.0] * 6))
    return frames


def test_passable_commit_measures_first_good_and_each_kind_of_loss(tmp_path):
    cycles = [
        ("vertical_carry", [("previous", True, False), ("vertical_carry", True, True)]),  # d 3.0: first passable
        ("fold", [("previous", True, False), ("fold", True, False)]),  # relaxed; vertical_carry not retried
        ("fold_back", [("previous", True, False), ("fold_back", True, True)]),  # d 2.6
        ("fold", [("previous", False, None), ("fold", True, False)]),  # previous infeasible; fold_back not retried
        ("previous", [("previous", True, False), ("level_extension", True, False)]),
        ("vertical_carry", [("previous", True, False), ("vertical_carry", True, True)]),  # d 2.0: passable for good
        ("previous", [("previous", True, True), ("fold", True, False)]),
        ("previous", [("previous", True, None), ("fold", True, None)]),  # past the judged stretch: not a loss
    ]
    r = md.passable_commit(load_frames(tmp_path, commit_run(cycles)))
    assert r["first_m"] == pytest.approx(3.0)
    assert r["good_m"] == pytest.approx(2.0)
    assert r["lost"] == {"relaxed": 1, "infeasible": 1, "other": 0, "not_retried": 2}


def test_passable_commit_counts_an_infeasible_cycle_as_not_passable_and_needs_a_crossing(tmp_path):
    cycles = [("previous", [("previous", True, True)]), ("previous", [("previous", True, True)])]
    bad = cycles + [("previous", [("previous", True, True)])]
    frames = commit_run(cycles)
    frames.insert(-1, commit_plan(10.8, 17.4, 20.0, "previous", [("previous", False, True)], status="infeasible"))
    frames.insert(-1, commit_plan(11.2, 17.6, 20.0, "previous", [("previous", True, True)]))
    r = md.passable_commit(load_frames(tmp_path, frames))
    assert r["first_m"] == pytest.approx(3.0) and r["good_m"] == pytest.approx(2.4)  # good only after the infeasible one
    assert md.passable_commit(load_frames(tmp_path, commit_run(bad, cross=False), "b.mmlog")) is None


def test_set_summary_reports_the_passable_commit(tmp_path):
    cycles = [("fold", [("previous", True, False), ("fold", True, False)]),
              ("vertical_carry", [("previous", True, False), ("vertical_carry", True, True)])]
    write_run(tmp_path, "r4_from_west-f2-realistic-lattice-s1", commit_run(cycles),
              {"cell": "r4_from_west", "seed": 1, "reached": True, "script_success": True, "plant_contacts": 0})
    out = md.set_summary(tmp_path)
    assert out["passable_first_m"] == pytest.approx(2.8)
    assert out["passable_good_m"] == pytest.approx(2.8)
    assert out["passable_never"] == 0 and out["passable_lost"] == 0


def test_set_summary_counts_a_contact_between_the_samples(tmp_path):
    # the whole-branch review's I8: a run touching only between the 50 Hz samples is a contact run. Mutant caught: the
    # samples' count alone
    write_run(tmp_path, "r4_from_west-f2-realistic-lattice-s1", door_run(),
              {"cell": "r4_from_west", "seed": 1, "reached": True, "script_success": True, "plant_contacts": 0,
               "plant_substep_contacts": 3})
    assert md.set_summary(tmp_path)["contact_runs"] == 1
