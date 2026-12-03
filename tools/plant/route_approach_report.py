#!/usr/bin/env python3
"""Compare planned routes with the passage approach off and on (passage approach slice 1, Task 5:
docs/superpowers/plans/2026-12-03-passage-approach-slice1.md).

  route_requests --scenario v2_room_r4_nav --requests REQUESTS.json                              > OFF.jsonl
  route_requests --scenario v2_room_r4_nav --requests REQUESTS.json --route-approach SETTINGS.json > ON.jsonl
  python3 tools/plant/route_approach_report.py --requests REQUESTS.json --off OFF.jsonl --on ON.jsonl [--gate]

No closed loop: the routes only. The headings are measured on the polyline (what the hierarchy follows) against the axis of
the passage the route crosses, at distances before the passage's middle. With --gate it exits 1 on any problem.
"""
import argparse
import collections
import json
import math
import sys
from pathlib import Path

DISTANCES_M = (0.6, 0.45, 0.3)  # before the passage's middle
GATE_HEADING_RAD = 0.09         # B5's margin at R4's door
GATE_APPLIED = 0.95
TURN_CLEAR_M = 1.0              # no turn in place within this much route of the approach pose
TICK_ITERATIONS = 4096


def quantile(values, p):
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(p * len(ordered)))] if ordered else float("nan")


def spread(values):
    """(median, p90, maximum)"""
    return (quantile(values, 0.5), quantile(values, 0.9), max(values)) if values else (float("nan"),) * 3


def heading_errors(poses, passage):
    """By distance before the passage's middle: the angle between the polyline and the passage's axis there (None when the
    route does not pass that distance)."""
    ux, uy = math.cos(passage["yaw"]), math.sin(passage["yaw"])
    mx, my = ((a + b) / 2.0 for a, b in zip(passage["entry"], passage["far"]))
    along = [(p[0] - mx) * ux + (p[1] - my) * uy for p in poses]
    half = passage["width_m"] / 2.0
    crossing = next((i for i in range(1, len(poses)) if along[i - 1] < 0.0 <= along[i] and
                     abs(_beside(poses, along, i, 0.0, mx, my, ux, uy)) <= half), None)
    out = {}
    for d in DISTANCES_M:
        out[d] = None
        if crossing is None:
            continue
        for i in range(crossing, 0, -1):  # the last time before the crossing
            if along[i - 1] <= -d < along[i]:
                a, b = poses[i - 1], poses[i]
                out[d] = abs(math.remainder(math.atan2(b[1] - a[1], b[0] - a[0]) - passage["yaw"], 2.0 * math.pi))
                break
    return out


def _beside(poses, along, i, at, mx, my, ux, uy):
    t = (at - along[i - 1]) / (along[i] - along[i - 1])
    x = poses[i - 1][0] + t * (poses[i][0] - poses[i - 1][0])
    y = poses[i - 1][1] + t * (poses[i][1] - poses[i - 1][1])
    return (y - my) * ux - (x - mx) * uy


def _turns(poses):
    """The turns in place as (distance along the route, at the route's start, at its goal)."""
    out, along, i = [], 0.0, 0
    while i < len(poses):
        j = i
        while j + 1 < len(poses) and math.dist(poses[j + 1][:2], poses[i][:2]) <= 1e-6:
            j += 1
        if any(abs(math.remainder(b[2] - a[2], 2.0 * math.pi)) > 1e-3 for a, b in zip(poses[i:j], poses[i + 1:j + 1])):
            out.append((along, i == 0, j + 1 == len(poses)))
        if j + 1 < len(poses):
            along += math.dist(poses[j][:2], poses[j + 1][:2])
        i = j + 1
    return out


def inner_turns(poses):
    return [at for at, start, goal in _turns(poses) if not start and not goal]


def approach_place(poses, passage):
    """How far along the route its passage's approach pose lies; None when it is not on the route."""
    x = passage["entry"][0] - passage["run_in_m"] * math.cos(passage["yaw"])
    y = passage["entry"][1] - passage["run_in_m"] * math.sin(passage["yaw"])
    along = 0.0
    for i, p in enumerate(poses):
        along += math.dist(p[:2], poses[i - 1][:2]) if i else 0.0
        if math.dist(p[:2], (x, y)) <= 1e-3:
            return along
    return None


def has_approach(passage):
    return passage["applied"] and passage["run_in_m"] > 0.0


def turns_near_approach(poses, passage):
    """Turns in place within TURN_CLEAR_M of route of the passage's approach pose, but at the route's start and goal."""
    place = approach_place(poses, passage) if has_approach(passage) else None
    return 0 if place is None else sum(1 for at in inner_turns(poses) if abs(at - place) < TURN_CLEAR_M)


def _check(requests, off, on):
    if not len(requests) == len(off) == len(on):
        raise ValueError(f"{len(requests)} requests, {len(off)} results off, {len(on)} on")


def _found(r):
    return r["status"] == "found"


def _row(off, on):
    both = [(o, r) for o, r in zip(off, on) if _found(o) and _found(r)]
    applied = [(o, r, p) for o, r in both for p in r["passages"] if p["applied"]]
    crossed = [(o, r, p) for o, r in both for p in r["passages"]]
    errors = {"heading_off": collections.defaultdict(list), "heading_applied": collections.defaultdict(list)}
    for o, r, p in crossed:
        for d, e in heading_errors(o["poses"], p).items():
            if e is not None:
                errors["heading_off"][d].append(e)
    for o, r, p in applied:
        for d, e in heading_errors(r["poses"], p).items():
            if e is not None:
                errors["heading_applied"][d].append(e)
    planned = [(o, r) for o, r in both if r["passages"]]
    row = {"requests": len(on), "found_off": sum(map(_found, off)), "found_on": sum(map(_found, on)),
           "no_passage": sum(1 for o, r in both if not r["passages"]),
           "applied": sum(1 for o, r in both if any(p["applied"] for p in r["passages"])),
           "run_ins": dict(collections.Counter(p["run_in_m"] for o, r, p in applied)),
           "run_outs": dict(collections.Counter(p["run_out_m"] if p["exit_pose"] else "none" for o, r, p in applied)),
           "reasons": dict(collections.Counter(p["reason"] for o, r, p in crossed if not p["applied"])),
           "notes": dict(collections.Counter(p["reason"] for o, r, p in applied if p["reason"])),
           "inner_turns_off": sum(1 for o, r in both if inner_turns(o["poses"])),
           "inner_turns_on": sum(1 for o, r in both if inner_turns(r["poses"])),
           "near_approach": sum(1 for o, r, p in applied if turns_near_approach(r["poses"], p)),
           "length_diff": spread([r["length_m"] - o["length_m"] for o, r in planned]),
           "expansions_ratio": _median_max([r["expansions"] / max(r["first_pass_expansions"], 1) for o, r in planned]),
           "cells_ratio": _median_max([r["cell_tests"] / max(r["first_pass_cell_tests"], 1) for o, r in planned]),
           "over_work": sum(1 for o, r in planned
                            if r["expansions"] > max(3 * r["first_pass_expansions"], TICK_ITERATIONS)),
           "calls_off": _median_max([len(o["calls_ms"]) for o, r in both]),
           "calls_on": _median_max([len(r["calls_ms"]) for o, r in both])}
    for name, rows in (("call_ms_off", off), ("call_ms_on", on)):
        calls = [ms for r in rows for ms in r["calls_ms"]]
        row[name] = (quantile(calls, 0.99), max(calls) if calls else float("nan"))
    for name, by_distance in errors.items():
        row[name] = {d: spread(by_distance[d]) for d in DISTANCES_M}
    return row


def _median_max(values):
    return (quantile(values, 0.5), max(values)) if values else (float("nan"), float("nan"))


def summarize(requests, off, on):
    """A row per set, in the requests' order, and "all"."""
    _check(requests, off, on)
    rows = {}
    for name in dict.fromkeys(r["set"] for r in requests):
        picked = [i for i, r in enumerate(requests) if r["set"] == name]
        rows[name] = _row([off[i] for i in picked], [on[i] for i in picked])
    rows["all"] = _row(off, on)
    return rows


def gate(requests, off, on):
    """The gate's problems (none: it passes)."""
    _check(requests, off, on)
    problems = []
    counted = [(i, o, r) for i, (o, r) in enumerate(zip(off, on)) if _found(o)]
    lost = [i for i, o, r in counted if not _found(r)]
    if lost:
        problems.append(f"{len(lost)} requests found with the approach off and not on: {lost[:10]}")
    applied = [(i, o, r) for i, o, r in counted if _found(r) and any(p["applied"] for p in r["passages"])]
    if len(applied) < GATE_APPLIED * len(counted):
        problems.append(f"applied on {len(applied)} of {len(counted)}, under {GATE_APPLIED:.0%}")
    crooked, near, more, missing = [], [], [], []
    for i, o, r in applied:
        for p in r["passages"]:
            if not p["applied"]:
                continue
            errors = heading_errors(r["poses"], p)
            if any(e is None or e > GATE_HEADING_RAD for d, e in errors.items()
                   if has_approach(p) and d < p["run_in_m"] + math.dist(p["entry"], p["far"]) / 2.0 - 1e-6):
                crooked.append(i)
            if has_approach(p) and approach_place(r["poses"], p) is None:
                missing.append(i)
            if turns_near_approach(r["poses"], p):
                near.append(i)
        if len(inner_turns(r["poses"])) > len(inner_turns(o["poses"])):
            more.append(i)
    if missing:
        problems.append(f"the approach pose is not on {len(missing)} applied routes: {missing[:10]}")
    if crooked:
        problems.append(f"heading over {GATE_HEADING_RAD} rad on {len(crooked)} applied routes: {crooked[:10]}")
    if near:
        problems.append(f"a turn in place near the approach pose on {len(near)} applied routes: {near[:10]}")
    if more:
        problems.append(f"turns in place inside the route more often than off on {len(more)}: {more[:10]}")
    return problems


def _print(name, row):
    def triple(v, unit=""):
        return " / ".join(f"{x:.3f}" for x in v) + unit
    print(f"{name}: {row['requests']} requests, found {row['found_off']} off, {row['found_on']} on, applied {row['applied']}"
          + (f", no passage {row['no_passage']}" if row["no_passage"] else ""))
    print(f"  run-ins {row['run_ins']}, run-outs {row['run_outs']}")
    if row["notes"]:
        print(f"  applied after: {row['notes']}")
    if row["reasons"]:
        print(f"  not applied: {row['reasons']}")
    for d in DISTANCES_M:
        print(f"  heading error {d:.2f} m before (median / p90 / max, rad): off {triple(row['heading_off'][d])}; "
              f"applied {triple(row['heading_applied'][d])}")
    print(f"  routes with turns in place inside: off {row['inner_turns_off']}, on {row['inner_turns_on']}; "
          f"near an approach pose {row['near_approach']}")
    print(f"  longer than off by (median / p90 / max, m): {triple(row['length_diff'])}")
    print(f"  work against the first pass (median, max): iterations {row['expansions_ratio'][0]:.2f}, "
          f"{row['expansions_ratio'][1]:.2f}; cell tests {row['cells_ratio'][0]:.2f}, {row['cells_ratio'][1]:.2f}; "
          f"over the larger of 3x and {TICK_ITERATIONS}: {row['over_work']}")
    print(f"  calls (median, max): off {row['calls_off'][0]}, {row['calls_off'][1]}; on {row['calls_on'][0]}, "
          f"{row['calls_on'][1]}; a call's ms (p99, max): off {row['call_ms_off'][0]:.2f}, {row['call_ms_off'][1]:.2f}; "
          f"on {row['call_ms_on'][0]:.2f}, {row['call_ms_on'][1]:.2f}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--requests", required=True)
    parser.add_argument("--off", required=True)
    parser.add_argument("--on", required=True)
    parser.add_argument("--gate", action="store_true")
    args = parser.parse_args(argv)
    requests = json.loads(Path(args.requests).read_text())["requests"]
    off, on = ([json.loads(line) for line in Path(p).read_text().splitlines() if line.strip()] for p in (args.off, args.on))
    for name, row in summarize(requests, off, on).items():
        _print(name, row)
    if not args.gate:
        return 0
    problems = gate(requests, off, on)
    for problem in problems:
        print(f"GATE: {problem}")
    print("gate passed" if not problems else "gate failed")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
