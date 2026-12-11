"""The medium-planner diagnosis's log reading (plan docs/superpowers/plans/2026-11-22-medium-diagnosis.md; spec
docs/superpowers/specs/2026-11-22-medium-diagnosis-design.md). Standard library only, except `sets`' Fisher test (scipy).

log_fingerprint: a run log's frames after the Hello, hashed, so that two builds' logs compare without the Hello's
provenance (the commit) and its config keys.

Task 2: per run, the medium cycles (Plans) and the plant states (State), where the base stopped (the session's
base progress rule), the fork point (the first cycle of the infeasible streak that runs to the stop, or the stop) and
the class of the layer that stopped; `report` writes a per-cell table and the fork points.

  python3 tools/plant/medium_diag.py report --runs DIR --out DIR2
  python3 tools/plant/medium_diag.py seeds --run RUN_DIR [--from T0] [--to T1]

Phase 5B fixes (docs/superpowers/plans/2026-11-25-phase5b-fixes.md, Task 0): door_turn (how early the arm's passage
turn happens before the R4 door plane, executed and planned), beam_swing, set_summary and the gap stalls' Fisher test.

  python3 tools/plant/medium_diag.py turn --runs DIR [--out FILE]
  python3 tools/plant/medium_diag.py sets --root experiment_runs/phase5b/NAME [--against experiment_runs/phase5b/BASE]
"""
import argparse
import hashlib
import json
import math
import statistics
import struct
import sys
import zlib
from collections import Counter, defaultdict
from pathlib import Path

import plant_campaign
import plant_stream as ps


def _raw_frames(data):
    """The encoded frames of a run log's bytes, in order, across its zlib chunks; a truncated or corrupt last chunk ends
    them after the whole ones (as plant_stream.RunLog)."""
    if data[:8] != b"MMRUNLG1":
        raise ValueError("not a run log")
    at, buffer = 8, b""
    while at + 8 <= len(data):
        _, packed_len = struct.unpack_from("<II", data, at)
        at += 8
        if at + packed_len > len(data):
            return
        try:
            buffer += zlib.decompress(data[at:at + packed_len])
        except zlib.error:
            return
        at += packed_len
        pos = 0
        while pos + 4 <= len(buffer):
            (length,) = struct.unpack_from("<I", buffer, pos)
            if pos + 4 + length > len(buffer):
                break
            yield buffer[pos:pos + 4 + length]
            pos += 4 + length
        buffer = buffer[pos:]


def log_fingerprint(path, drop=()):
    """sha256 (hex) over the encoded bytes of every frame after the Hello, in order. `drop` (Phase 6): header fields
    left out of every frame, the headers written again in one form (key-sorted, compact) on the way: two logs that
    differ in those fields alone have one fingerprint (`lanes`: a Plans header's seed lanes, which only a run with
    several seed workers writes). With `drop` a fingerprint compares only with another of the same `drop`."""
    digest = hashlib.sha256()
    frames = _raw_frames(open(path, "rb").read())
    next(frames, None)  # the Hello
    for frame in frames:
        if drop:  # the frame: its length, the kind, the header's length, the header (JSON), the blocks
            kind, length = struct.unpack_from("<HI", frame, 4)
            header = {key: value for key, value in json.loads(frame[10:10 + length]).items() if key not in drop}
            text = json.dumps(header, separators=(",", ":"), sort_keys=True).encode()
            frame = struct.pack("<HI", kind, len(text)) + text + frame[10 + length:]
        digest.update(frame)
    return digest.hexdigest()


# The Plans seed row's fields: E1's five, then the medium diagnosis's (Task 1, --seed-detail; `interrupted` its review I1;
# `cost_terms`, an object of the solution's cost terms, Task 4b)
BASE_FIELDS = ("name", "merit", "feasible", "progress_m", "merged")
DETAIL_FIELDS = ("slack", "collision_m", "torque", "speed_mps", "hull", "iterations", "converged", "resumed", "homotopy",
                 "deepest_link", "deepest_obstacle", "deepest_distance", "deepest_t", "interrupted", "cost_terms")
FLAGS = {"feasible", "merged", "converged", "resumed", "interrupted"}

# Where the robot stopped: the base's progress rule of the session (session.cpp kStallBaseM, kStallYawRad) on the true
# pose; the joints are left out (Task 2 review C1: a parked base with a slowly drifting arm is stopped)
STALL_BASE_M, STALL_YAW_RAD = 0.05, 0.1
# The infeasible streak runs to the stop, give or take one medium period (B5 can stop a cycle before F2's status turns)
MEDIUM_PERIOD_S = 0.4
# A run whose base still made progress this close to its end timed out moving
MOVING_AT_END_S = 5.0


def frames_of(path):
    """A run log's frames, the Hello first, as (kind, header, blocks); ValueError when it has no readable Hello."""
    log = ps.RunLog(path)
    return [(ps.HELLO, log.header, [])] + list(log.frames())


def seed_row(row):
    """A Plans seed row as a dict; the detail fields None when the row has only the five base fields."""
    out = {}
    for i, key in enumerate(BASE_FIELDS + DETAIL_FIELDS):
        value = row[i] if i < len(row) else None
        out[key] = bool(value) if key in FLAGS and value is not None else value
    return out


def cycles(frames):
    """Per Plans frame: t, status, feasible_b5 (None: the header has none, no planning extra), the winner,
    full_multistart, waiting and the seed rows (seed_row)."""
    return [{"t": h["t"], "status": h.get("status"), "feasible_b5": h.get("feasible_b5"), "seed": h.get("seed"),
             "full_multistart": h.get("full_multistart"), "waiting": h.get("waiting"),
             "seeds": [seed_row(r) for r in h.get("seeds", [])]}
            for kind, h, _ in frames if kind == ps.PLANS]


def _followed_infeasible(c):
    """A plan infeasible at F2's planning margin that B5 can follow (Phase 5B slice 2: feasible_b5 in the header, which
    the session writes only with a planning extra; read as B5 judging by it, medium_feasibility b5)."""
    return c["status"] == "infeasible" and c.get("feasible_b5") is True


def _infeasible_for_b5(c):
    return c["status"] == "infeasible" and not _followed_infeasible(c)


def _followable(c):
    return c["status"] == "ok" or _followed_infeasible(c)


def infeasible_followed(cycles):
    """The cycles whose plan was infeasible at F2's margin but feasible for B5 (Task 4 review I3)."""
    return sum(1 for c in cycles if _followed_infeasible(c))


def states(frames):
    """Per State frame: t, the true pose (x, y, yaw, q), B5's status and fallback, the gate, the execution (lattice)."""
    out = []
    for kind, h, blocks in frames:
        if kind != ps.STATE:
            continue
        pose = blocks[0]
        out.append({"t": h["t"], "x": pose[0], "y": pose[1], "yaw": pose[2], "q": pose[3:9], "status": h.get("status"),
                    "fallback": h.get("fallback", ""), "gate": h.get("gate"), "execution": h.get("execution")})
    return out


def _moved(a, b, base_m, yaw_rad):
    yaw = math.remainder(a["yaw"] - b["yaw"], 2.0 * math.pi)
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"]) > base_m or abs(yaw) > yaw_rad


def stop_state(states, base_m=STALL_BASE_M, yaw_rad=STALL_YAW_RAD):
    """The state at which the base last made progress (its reference moved by more than base_m or yaw_rad); planning
    holds of a lattice run are skipped as the session skips them. None without states."""
    ref = None
    for x in states:
        if x["execution"] == "holding":
            continue
        if ref is None or _moved(x, ref, base_m, yaw_rad):
            ref = x
    return ref


def stall_onset(states, base_m=STALL_BASE_M, yaw_rad=STALL_YAW_RAD):
    """The time the base last made progress (stop_state); None without states."""
    x = stop_state(states, base_m, yaw_rad)
    return x["t"] if x else None


def fork_point(cycles, states, reached):
    """None for a reached run. Else {"kind": "infeasible", "t"}: the first cycle of the streak of cycles that are not ok
    (at least one infeasible) running to the last cycle at or before the stop (+ MEDIUM_PERIOD_S): F2 stayed
    infeasible until the robot stopped (Task 2 review I1: not to the log's end, which runs on past the stall);
    otherwise {"kind": "stall_onset", "t": the stop}. A plan B5 follows although infeasible at F2's planning margin
    (_followed_infeasible) counts as ok here and in classify."""
    if reached:
        return None
    onset = stall_onset(states)
    upto = [c for c in cycles if onset is None or c["t"] <= onset + MEDIUM_PERIOD_S]
    start = None
    for c in reversed(upto):
        if _followable(c):
            break
        start = c
    if start is not None and any(_infeasible_for_b5(c) for c in upto if c["t"] >= start["t"]):
        return {"kind": "infeasible", "t": start["t"]}
    return {"kind": "stall_onset", "t": onset}


def _share(items, test):
    items = list(items)
    return sum(1 for i in items if test(i)) / len(items) if items else None


def classify(cycles, states, fork):
    """The layer that stopped, from the cycles and states after the stop (majorities); B5's "infeasible" fallback (it
    drives the route on its own) is not a hold (Task 2 review I2).
    reached; timeout_moving (the base progressed within MOVING_AT_END_S of the end); F2 infeasible to the stop:
    infeasible_gate_hold (B5 holding) or infeasible_b5_fallback; F2 mostly ok after the stop: ok_plan_b5_held (B5
    holding), f2_waiting (the plans wait), ok_plan_b5_creep (B5 tracking, the base not moving); otherwise other_stall."""
    if fork is None:
        return "reached"
    stop = stop_state(states)
    if stop is None or states[-1]["t"] - stop["t"] < MOVING_AT_END_S:
        return "timeout_moving"
    after = [c for c in cycles if c["t"] >= stop["t"]]
    later = [x for x in states if x["t"] >= stop["t"]]
    held = (_share(later, lambda x: x["status"] == "holding") or 0.0) >= 0.5
    if fork["kind"] == "infeasible":
        return "infeasible_gate_hold" if held else "infeasible_b5_fallback"
    if (_share(after, _followable) or 0.0) >= 0.5:
        if held:
            return "ok_plan_b5_held"
        if (_share(after, lambda c: bool(c["waiting"])) or 0.0) >= 0.5:
            return "f2_waiting"
        return "ok_plan_b5_creep"
    return "other_stall"


def diagnose_run(run_dir):
    """One run directory (run.mmlog, summary.json) as a record: run, cell, seed, reached, class, the fork's kind and t,
    where and when the base stopped and B5's status and fallback there (review M5), the share of cycles not ok before
    the fork. A missing or bad summary, one without `reached`, a log without a Hello or without States: unreadable."""
    run_dir = Path(run_dir)
    record = {"run": run_dir.name, "cell": None, "seed": None, "reached": False, "kind": None, "t": None,
              "stop_t": None, "stop_x": None, "stop_y": None, "b5_status": None, "b5_fallback": None, "not_ok_before": None}
    try:
        summary = json.loads((run_dir / "summary.json").read_text())
        record.update(cell=summary.get("cell"), seed=summary.get("seed"))
        if "reached" not in summary:
            raise ValueError("no reached")
        record["reached"] = bool(summary["reached"])
        frames = frames_of(run_dir / "run.mmlog")
    except (ValueError, OSError, StopIteration):
        return {**record, "class": "unreadable"}
    cs, xs = cycles(frames), states(frames)
    if not cs:
        return {**record, "class": "no_medium"}
    if not xs:
        return {**record, "class": "unreadable"}
    fork = fork_point(cs, xs, record["reached"])
    if fork:
        stop = stop_state(xs)
        record.update(kind=fork["kind"], t=fork["t"], stop_t=stop["t"], stop_x=stop["x"], stop_y=stop["y"],
                      b5_status=stop["status"], b5_fallback=stop["fallback"])
        record["not_ok_before"] = _share([c for c in cs if c["t"] < fork["t"]], lambda c: c["status"] != "ok")
    if any(c["feasible_b5"] is not None for c in cs):
        record["infeasible_followed"] = infeasible_followed(cs)
    return {**record, "class": classify(cs, xs, fork)}


def diagnose_runs(root):
    """Every run directory under `root` (those without a summary are unreadable), in name order."""
    return [diagnose_run(d) for d in sorted(Path(root).iterdir()) if d.is_dir()]


def seed_table(cycles, t0, t1):
    """The cycles with t0 <= t < t1: t, status, the winner, full_multistart and the seeds tried by name (seed_row);
    a seed not tried in a cycle is absent from it."""
    return [{"t": c["t"], "status": c["status"], "winner": c["seed"], "full_multistart": c["full_multistart"],
             "seeds": {r["name"]: r for r in c["seeds"]}} for c in cycles if t0 <= c["t"] < t1]


def layer_at(cycles, states, t):
    """At time t, the last cycle and state at or before it: F2's status, whether its winner was feasible, B5's status,
    fallback and gate, and the base's position."""
    c = next((c for c in reversed(cycles) if c["t"] <= t + 1e-9), None)
    x = next((x for x in reversed(states) if x["t"] <= t + 1e-9), None)
    winner = next((r for r in c["seeds"] if r["name"] == c["seed"]), None) if c else None
    return {"t": t, "medium": c["status"] if c else None, "plan_feasible": winner["feasible"] if winner else None,
            "winner": c["seed"] if c else None, "b5_status": x["status"] if x else None,
            "fallback": x["fallback"] if x else None, "gate": x["gate"] if x else None,
            "x": x["x"] if x else None, "y": x["y"] if x else None}


def print_seed_table(table, out=sys.stdout):
    """One line per cycle: t, status, winner; then per seed: feasible, merit, collision_m, the deepest row."""
    for row in table:
        out.write(f"{row['t']:8.2f} {row['status']:<11} winner {row['winner']}{'  (full)' if row['full_multistart'] else ''}\n")
        for name, r in row["seeds"].items():
            detail = ""
            if r["collision_m"] is not None:
                detail = (f" coll {r['collision_m']:.3f} torque {r['torque']:.3f} it {r['iterations']}"
                          f"{' cut' if r['interrupted'] else ''} {r['homotopy']}")
                if r["deepest_obstacle"]:
                    detail += f" deepest {r['deepest_link']}/{r['deepest_obstacle']} {r['deepest_distance']:.3f} m at {r['deepest_t']:.2f} s"
            merit = "None" if r["merit"] is None else f"{r['merit']:.3f}"
            out.write(f"           {name:<22} {'feas' if r['feasible'] else 'INF '} merit {merit} prog {r['progress_m']:.2f}{detail}\n")


def write_report(records, out):
    """out/report.md (per cell: runs, reached, the classes, the median share of cycles not ok before the fork) and
    out/fork_points.json (the failed runs with a fork point)."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    by_cell = defaultdict(list)
    for r in records:
        by_cell[r["cell"]].append(r)
    lines = ["# Medium diagnosis: runs per cell", "",
             "| cell | runs | reached | classes | median share of cycles not ok before the fork |", "|---|---|---|---|---|"]
    for cell in sorted(by_cell, key=str):
        rs = by_cell[cell]
        classes = Counter(r["class"] for r in rs if r["class"] != "reached")
        shares = [r["not_ok_before"] for r in rs if r["not_ok_before"] is not None]
        median = f"{statistics.median(shares):.2f}" if shares else "-"
        text = ", ".join(f"{k} {v}" for k, v in sorted(classes.items())) or "-"
        lines.append(f"| {cell} | {len(rs)} | {sum(r['reached'] for r in rs)} | {text} | {median} |")
    (out / "report.md").write_text("\n".join(lines) + "\n")
    keys = ("run", "cell", "seed", "kind", "t", "class", "stop_t", "stop_x", "stop_y", "b5_status", "b5_fallback")
    points = [{k: r[k] for k in keys} for r in records if r["kind"] is not None]
    (out / "fork_points.json").write_text(json.dumps(points, indent=1) + "\n")


# --- Phase 5B Task 0: the passage turn before the R4 door plane ---

DOOR_PLANE_Y = 13.75  # the R4 door frame's centre line (DoorR4Frame, y 13.75), crossed northwards from the hallway
TURN_WINDOW_S = 10.0  # the executed passage joint: the largest change over this window before the crossing
PLAN_LEADS_S = (5, 4, 3, 2, 1)  # the plans read: the last made at least this long before the crossing ...
PLAN_LEAD_SLACK_S = 1.0  # ... and at most this much longer (else none for that lead; review M1)
HALF_TURN_BAR_M = 0.7  # Task 11: the door bar, the half-turn done this far (base path) before the plane (median)
MIN_TURN_RAD = 0.2  # a smaller net change of the passage joint is no turn: no half time (review I2)


def _half_time(times, values):
    """The first time `values` passes half its change from values[0] to values[-1] (None for no samples)."""
    if not values:
        return None
    a, b = values[0], values[-1]
    half, sign = a + 0.5 * (b - a), 1.0 if b >= a else -1.0
    return next((t for t, v in zip(times, values) if sign * (v - half) >= 0.0), None)


def door_turn(frames, plane_y=DOOR_PLANE_Y):
    """How early the arm's passage turn happens before the door plane, executed and planned (phase 5B spec, Slice 3).

    t_cross: the first State with the base at or past plane_y. joint: the joint with the largest executed change over
    the TURN_WINDOW_S before it; change: that change; exec_half_s: t_cross minus the first time the joint passes half
    its change; exec_half_m: the length of the base's path (x, y) from that time to t_cross (Task 11: the door bar is
    a distance, a time rewards creeping). plans: for each lead of PLAN_LEADS_S, the last Plans frame made at least that long before t_cross whose
    display samples cross the plane: before_s (the lead), half_s (the plan's crossing time minus its own half-turn time,
    its own largest-change joint from its first sample to its crossing sample), pose_diff (the largest joint difference
    between the plan's crossing pose and the executed pose at t_cross). None when the base never crosses."""
    st = states(frames)
    cross = next((s for s in st if s["y"] >= plane_y), None)
    if cross is None:
        return None
    t_cross = cross["t"]
    win = [s for s in st if t_cross - TURN_WINDOW_S <= s["t"] <= t_cross]
    q0, qd = win[0]["q"], win[-1]["q"]
    joint = max(range(6), key=lambda j: abs(qd[j] - q0[j]))
    half = (_half_time([s["t"] for s in win], [s["q"][joint] for s in win])
            if abs(qd[joint] - q0[joint]) >= MIN_TURN_RAD else None)
    after = [s for s in win if half is not None and s["t"] >= half]
    path = sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"]) for a, b in zip(after, after[1:]))
    out = {"t_cross": t_cross, "joint": joint, "change": qd[joint] - q0[joint],
           "exec_half_s": None if half is None else t_cross - half,
           "exec_half_m": None if half is None else path, "plans": []}
    made = [(h["t"], blocks[1]) for kind, h, blocks in frames if kind == ps.PLANS and h.get("status") == "ok"
            and len(blocks) > 1 and blocks[1]]
    for lead in PLAN_LEADS_S:
        earlier = [m for m in made if m[0] <= t_cross - lead + 1e-9]
        if not earlier or earlier[-1][0] < t_cross - lead - PLAN_LEAD_SLACK_S - 1e-9:
            continue
        flat = earlier[-1][1]
        samples = [flat[10 * i:10 * i + 10] for i in range(len(flat) // 10)]
        k = next((i for i, smp in enumerate(samples) if smp[2] >= plane_y), None)
        if k is None:
            continue
        upto = samples[:k + 1]
        pj = max(range(6), key=lambda j: abs(upto[-1][4 + j] - upto[0][4 + j]))
        ph = (_half_time([smp[0] for smp in upto], [smp[4 + pj] for smp in upto])
              if abs(upto[-1][4 + pj] - upto[0][4 + pj]) >= MIN_TURN_RAD else None)
        out["plans"].append({"before_s": lead, "half_s": None if ph is None else upto[-1][0] - ph,
                             "pose_diff": max(abs(upto[-1][4 + j] - qd[j]) for j in range(6))})
    return out


def beam_swing(frames):
    """Over the ok plans only: side_swing: a published plan's homotopy names a side (left or right); fold_back_wins: cycles whose winner is the
    fold_back seed (a fresh win; the incumbent after it is `previous`)."""
    plans = [h for kind, h, _ in frames if kind == ps.PLANS and h.get("status") == "ok"]  # review M3
    side = any(part in ("left", "right") for h in plans for part in str(h.get("homotopy", "")).split("+"))
    return {"side_swing": side, "fold_back_wins": sum(1 for h in plans if h.get("seed") == "fold_back")}


def fewer_stalls_p(stalled, runs, base_stalled, base_runs):
    """One-sided Fisher exact p that `stalled` of `runs` is fewer than `base_stalled` of `base_runs` (phase 5B gate)."""
    from scipy.stats import fisher_exact
    table = [[stalled, runs - stalled], [base_stalled, base_runs - base_stalled]]
    return float(fisher_exact(table, alternative="less").pvalue)


kPassageAheadM = 0.05  # passage_posture: a passage starting this far beyond the robot is still ahead of it


def passage_posture(frames, commit_m=1.0):
    """Phase 5B slice 3a: whether the published winner was passable (the Plans header's `passable`, per seed) on the
    last cycle with a feasible ("ok"), judged winner while the base was from `commit_m` before the passage's start to
    its narrowest point (`s0`, `passage`): the class the robot went in with (a passable winner that fell back to
    blocked is blocked). The narrowest point is the one seen while the robot was still before the passage (inside it the
    passage is scanned from the robot on, so its start and narrowest point move with the robot). A run through several
    passages gives the last one's. None without the passage fields (passage.commitment off) or without such a cycle."""
    seen, narrowest = None, None
    for kind, h, _ in frames:
        if kind != ps.PLANS or "passage" not in h or "s0" not in h:
            continue
        start = h["passage"][0]
        if start > h["s0"] + kPassageAheadM:
            narrowest = h["passage"][2]
        if narrowest is None or h.get("status") != "ok" or not (start - commit_m <= h["s0"] < narrowest):
            continue
        names = [row[0] for row in h.get("seeds", [])]
        flags = h.get("passable", [])
        if h.get("seed") not in names or names.index(h["seed"]) >= len(flags):
            continue
        flag = flags[names.index(h["seed"])]
        if flag is not None:
            seen = bool(flag)
    return seen


PASSAGE_NEW_JUMP_M = 0.5  # passable_commit: a cycle whose distance to the narrowest point grows by more than this ...
PASSAGE_NEW_GAP_S = 2.0   # ... or that comes this long after the one before starts another passage


def passable_commit(frames, plane_y=DOOR_PLANE_Y):
    """Phase 5B Task 12: how early the published winner is passable at the last passage before the base first crosses
    plane_y (door_turn's crossing), in route metres from s0 to that passage's narrowest point (the Plans header's
    `passage` and `s0`; cycles with the robot past it are left out). A cycle's winner is passable when the cycle is "ok"
    and its winning seed's posture was judged passable (an infeasible cycle counts as not passable; an unjudged one,
    None, is neither).

    first_m: the first passable winner; good_m: the first passable winner after which no winner is judged blocked;
    lost: the passable winners followed by a blocked one, by why: relaxed (the next cycle's `previous` was judged
    blocked), infeasible (that `previous` was infeasible), other; not_retried (counted on top): the lost winner's pose
    seed was not among the next cycle's seeds. None without a crossing or a passage cycle before it."""
    st = states(frames)
    cross = next((s["t"] for s in st if s["y"] >= plane_y), None)
    if cross is None:
        return None
    cyc = []
    for kind, h, _ in frames:
        if kind != ps.PLANS or not h.get("passage") or "s0" not in h or h["t"] >= cross:
            continue
        rows = [seed_row(r) for r in h.get("seeds", [])]
        flags = list(h.get("passable", [])) + [None] * len(rows)
        seeds = {r["name"]: (bool(r["feasible"]), flags[i]) for i, r in enumerate(rows)}
        win = seeds.get(h.get("seed"), (False, None))[1] if h.get("status") == "ok" else False
        cyc.append({"t": h["t"], "d": h["passage"][2] - h["s0"], "winner": h.get("seed"), "win": win, "seeds": seeds})
    start = 0
    for i in range(1, len(cyc)):
        if cyc[i]["d"] > cyc[i - 1]["d"] + PASSAGE_NEW_JUMP_M or cyc[i]["t"] > cyc[i - 1]["t"] + PASSAGE_NEW_GAP_S:
            start = i
    cyc = [c for c in cyc[start:] if c["d"] > 0.0]
    if not cyc:
        return None
    first = next((c["d"] for c in cyc if c["win"] is True), None)
    good = next((c["d"] for i, c in enumerate(cyc)
                 if c["win"] is True and all(x["win"] is not False for x in cyc[i + 1:])), None)
    lost = {"relaxed": 0, "infeasible": 0, "other": 0, "not_retried": 0}
    for a, b in zip(cyc, cyc[1:]):
        if a["win"] is not True or b["win"] is not False:
            continue
        prev = b["seeds"].get("previous")
        lost["infeasible" if prev is not None and not prev[0] else
             "relaxed" if prev is not None and prev[1] is False else "other"] += 1
        if a["winner"] != "previous" and a["winner"] not in b["seeds"]:
            lost["not_retried"] += 1
    return {"first_m": first, "good_m": good, "lost": lost}


def set_summary(root):
    """One ensemble set (a directory of runs): runs, reached, the failure classes, runs with a plant contact and their
    contact count, beam side-swing-free passes and fold_back wins, and the door turn (door_turn) where it crosses; with
    passage fields, passage_split: [reached, runs] by passage_posture (passable, blocked), and (Task 12) the medians of
    passable_commit's first_m and good_m, the runs never passable for good and the passable winners lost."""
    recs, contacts, swing_free, fb_wins, turns, turns_m = [], [], 0, 0, [], []
    commits = []
    split = {"passable": [0, 0], "blocked": [0, 0]}  # Phase 5B slice 3a: reached and runs by passage_posture
    for run in sorted(d for d in Path(root).iterdir() if d.is_dir()):
        rec = diagnose_run(run)
        recs.append(rec)
        try:
            summary = json.loads((run / "summary.json").read_text())
            frames = frames_of(run / "run.mmlog")
        except (ValueError, OSError):
            continue
        if not summary.get("script_success", rec["reached"]):  # review I1: every goal of a goal script
            rec["reached"] = False
            if rec["class"] == "reached":  # Task 2 review M6: the last goal reached, an earlier one failed
                rec["class"] = "goal_script_failed"
        if plant_campaign.contact(summary):  # the whole-branch review's I8: a contact between the samples counts too
            contacts.append(summary.get("plant_contacts") or 0)
        b = beam_swing(frames)
        swing_free += 1 if rec["reached"] and not b["side_swing"] else 0
        fb_wins += b["fold_back_wins"]
        t = door_turn(frames)
        if t is not None and t["exec_half_s"] is not None:
            turns.append(t["exec_half_s"])
            turns_m.append(t["exec_half_m"])
        posture = passage_posture(frames)
        if posture is not None:
            row = split["passable" if posture else "blocked"]
            row[0] += bool(rec["reached"])
            row[1] += 1
        commit = passable_commit(frames)
        if commit is not None:
            commits.append(commit)
    cells = {}
    for r in recs:
        c = cells.setdefault(r["cell"], [0, 0])
        c[0] += bool(r["reached"])
        c[1] += 1
    out = {"runs": len(recs), "reached": sum(bool(r["reached"]) for r in recs), "cells": cells,
           "classes": dict(Counter(r["class"] for r in recs if r["class"] != "reached")),
           "contact_runs": len(contacts), "contacts": sum(contacts), "swing_free_passes": swing_free,
           "fold_back_wins": fb_wins, "door_half_turn_s": statistics.median(turns) if turns else None,
           "door_half_turn_m": statistics.median(turns_m) if turns_m else None,
           "door_crossings": len(turns)}
    if split["passable"][1] or split["blocked"][1]:
        out["passage_split"] = split
    if commits:
        firsts = [c["first_m"] for c in commits if c["first_m"] is not None]
        goods = [c["good_m"] for c in commits if c["good_m"] is not None]
        out["passable_first_m"] = statistics.median(firsts) if firsts else None
        out["passable_good_m"] = statistics.median(goods) if goods else None
        out["passable_never"] = len(commits) - len(goods)
        out["passable_lost"] = sum(c["lost"]["relaxed"] + c["lost"]["infeasible"] + c["lost"]["other"] for c in commits)
    return out


def cell_regressions(cells, base_cells, alpha=0.05):
    """Phase 5B gates: the cells (in both sets) failing in clearly more runs than the baseline's, one-sided Fisher
    p < alpha: (cell, reached, runs, base reached, base runs), in cell order."""
    out = []
    for cell in sorted(set(cells) & set(base_cells)):
        (ok, n), (bok, bn) = cells[cell], base_cells[cell]
        if fewer_stalls_p(bn - bok, bn, n - ok, n) < alpha:  # the baseline has fewer failures than the new set
            out.append((cell, ok, n, bok, bn))
    return out


def write_turn_report(root, out=sys.stdout):
    """door_turn over every run directory under root: the medians (executed and per plan lead)."""
    recs = []
    for run in sorted(p for p in Path(root).iterdir() if (p / "run.mmlog").is_file()):
        try:
            r = door_turn(frames_of(run / "run.mmlog"))
        except ValueError:
            continue
        if r is not None:
            recs.append(r)

    def med(xs):
        xs = [x for x in xs if x is not None]
        return f"{statistics.median(xs):.2f} s (n={len(xs)})" if xs else "n/a"

    no_turn = sum(1 for r in recs if r["exec_half_s"] is None)
    print(f"runs crossing the plane: {len(recs)} ({no_turn} with no passage turn of {MIN_TURN_RAD} rad)", file=out)
    print(f"executed half-turn before the plane: {med(r['exec_half_s'] for r in recs)}", file=out)
    dist = [r["exec_half_m"] for r in recs if r["exec_half_m"] is not None]
    if dist:
        far = sum(1 for d in dist if d >= HALF_TURN_BAR_M)
        print(f"executed half-turn, base path before the plane: {statistics.median(dist):.2f} m (n={len(dist)}; "
              f"{far} at {HALF_TURN_BAR_M} m or more)", file=out)
    for lead in PLAN_LEADS_S:
        ps_ = [p for r in recs for p in r["plans"] if p["before_s"] == lead]
        agree = sum(1 for p in ps_ if p["pose_diff"] < 0.2)
        flat = sum(1 for p in ps_ if p["half_s"] is None)
        print(f"plans {lead} s before: half-turn {med(p['half_s'] for p in ps_)}, "
              f"crossing pose within 0.2 rad of the executed one in {agree} of {len(ps_)}, {flat} without a turn", file=out)
    return recs


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="step", required=True)
    r = sub.add_parser("report")
    r.add_argument("--runs", required=True)
    r.add_argument("--out", required=True)
    t = sub.add_parser("seeds", help="the seed table of one run between two times")
    t.add_argument("--run", required=True)
    t.add_argument("--from", dest="t0", type=float, default=0.0)
    t.add_argument("--to", dest="t1", type=float, default=float("inf"))
    u = sub.add_parser("turn", help="the passage turn before the R4 door plane (phase 5B)")
    u.add_argument("--runs", required=True)
    u.add_argument("--out", help="write the report to this file (default: standard output)")
    m = sub.add_parser("sets", help="phase 5B: the gap, door and beam sets of an ensemble, against a baseline")
    m.add_argument("--root", required=True, help="experiment_runs/phase5b/NAME")
    m.add_argument("--against", help="the baseline's root: the gap stalls' one-sided Fisher p")
    f = sub.add_parser("fingerprint", help="the fingerprints of run logs; exit 1 when they are not all equal")
    f.add_argument("logs", nargs="+", metavar="RUN_LOG")
    f.add_argument("--drop", default="", help="comma-separated header fields left out (lanes: a four-worker run "
                   "against the serial run of the round's budget, Phase 6 A3)")
    args = ap.parse_args(argv)
    if args.step == "fingerprint":
        drop = tuple(field for field in args.drop.split(",") if field)
        prints = [log_fingerprint(log, drop) for log in args.logs]
        for log, fingerprint in zip(args.logs, prints):
            print(f"{fingerprint}  {log}")
        print("EQUAL" if len(set(prints)) == 1 else "DIFFERENT")
        return int(len(set(prints)) != 1)
    if args.step == "turn":
        if args.out:
            with open(args.out, "w") as f:
                write_turn_report(args.runs, f)
        else:
            write_turn_report(args.runs)
    elif args.step == "sets":
        for name in ("gap", "door", "beam"):
            d = Path(args.root) / name
            if not d.is_dir():
                continue
            sm = set_summary(d)
            line = f"{name}: {json.dumps(sm)}"
            base = Path(args.against) / name if args.against else None
            if base is not None and base.is_dir():
                bs = set_summary(base)
                line += (f" | stalls {sm['runs'] - sm['reached']}/{sm['runs']} vs {bs['runs'] - bs['reached']}/{bs['runs']}, "
                         f"fewer p = {fewer_stalls_p(sm['runs'] - sm['reached'], sm['runs'], bs['runs'] - bs['reached'], bs['runs']):.4f}")
                line += f" | cells failing more (p < 0.05): {cell_regressions(sm['cells'], bs['cells']) or 'none'}"
            print(line)
    elif args.step == "report":
        write_report(diagnose_runs(args.runs), args.out)
    elif args.step == "seeds":
        print_seed_table(seed_table(cycles(frames_of(Path(args.run) / "run.mmlog")), args.t0, args.t1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
