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
GATE_BESIDE_M = 0.05            # one cell
GATE_APPLIED = 0.95
TURN_CLEAR_M = 1.0              # no turn in place within this much route of the approach pose
TICK_ITERATIONS = 4096


def quantile(values, p):
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(p * len(ordered)))] if ordered else float("nan")


def spread(values):
    """(median, p90, maximum)"""
    return (quantile(values, 0.5), quantile(values, 0.9), max(values)) if values else (float("nan"),) * 3


def _frame(poses, passage):
    """Each pose's place along the passage's axis from its middle, and beside it."""
    ux, uy = math.cos(passage["yaw"]), math.sin(passage["yaw"])
    mx, my = ((a + b) / 2.0 for a, b in zip(passage["entry"], passage["far"]))
    return ([(p[0] - mx) * ux + (p[1] - my) * uy for p in poses], [(p[1] - my) * ux - (p[0] - mx) * uy for p in poses])


def _crossings(along, beside, half):
    """The segments that cross the passage's middle inside it, as (index of the segment's end, direction): from strictly one
    side to strictly the other."""
    out, last = [], None
    for i, s in enumerate(along):
        if abs(s) <= 1e-9:
            continue
        if last is not None and (along[last] < 0.0) != (s < 0.0):
            at = beside[i - 1] if i - last > 1 else beside[last] + (beside[i] - beside[last]) * along[last] / (along[last] - s)
            if abs(at) <= half:
                out.append((i, 1 if s > 0.0 else -1))
        last = i
    return out


def crossings(poses, passage):
    """The directions in which the polyline crosses the passage: 1 along its axis, -1 against it."""
    return [d for _, d in _crossings(*_frame(poses, passage), passage["width_m"] / 2.0)]


def course(poses, passage, places):
    """By place along the passage's axis from its middle (negative: before it): the angle between the polyline and the axis
    there and how far beside the axis it lies, on the way to the first crossing and on from it. None where the route does not
    pass."""
    along, beside = _frame(poses, passage)
    first = next((i for i, d in _crossings(along, beside, passage["width_m"] / 2.0) if d > 0), None)
    out = {}
    for place in places:
        out[place] = None
        if first is None:
            continue
        for i in (range(first, 0, -1) if place <= 0.0 else range(first, len(poses))):
            if along[i - 1] <= place < along[i]:
                a, b = poses[i - 1], poses[i]
                t = (place - along[i - 1]) / (along[i] - along[i - 1])
                out[place] = (abs(math.remainder(math.atan2(b[1] - a[1], b[0] - a[0]) - passage["yaw"], 2.0 * math.pi)),
                              abs(beside[i - 1] + t * (beside[i] - beside[i - 1])))
                break
    return out


def heading_errors(poses, passage):
    """By distance before the passage's middle: the angle between the polyline and the passage's axis there (None when the
    route does not pass that distance)."""
    found = course(poses, passage, [-d for d in DISTANCES_M])
    return {d: found[-d][0] if found[-d] else None for d in DISTANCES_M}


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


def pose_place(poses, passage, kind):
    """How far along the route its passage's approach or exit pose lies; None when it is not on the route."""
    ux, uy = math.cos(passage["yaw"]), math.sin(passage["yaw"])
    x, y = ((passage["entry"][0] - passage["run_in_m"] * ux, passage["entry"][1] - passage["run_in_m"] * uy)
            if kind == "approach" else
            (passage["far"][0] + passage["run_out_m"] * ux, passage["far"][1] + passage["run_out_m"] * uy))
    along = 0.0
    for i, p in enumerate(poses):
        along += math.dist(p[:2], poses[i - 1][:2]) if i else 0.0
        if math.dist(p[:2], (x, y)) <= 1e-3:
            return along
    return None


def has_approach(passage):
    return passage["applied"] and passage["run_in_m"] > 0.0


def has_exit(passage):
    return passage["applied"] and passage["exit_pose"]


def turns_near(poses, passage, kind):
    """Turns in place within TURN_CLEAR_M of route of the passage's approach or exit pose, but at the route's start and goal."""
    place = pose_place(poses, passage, kind) if (has_approach if kind == "approach" else has_exit)(passage) else None
    return 0 if place is None else sum(1 for at in inner_turns(poses) if abs(at - place) < TURN_CLEAR_M)


def turns_near_approach(poses, passage):
    return turns_near(poses, passage, "approach")


def checked_places(passage):
    """Where an applied passage's route must lie on its axis: from the approach pose (the start in the run-in: from the
    middle) through the passage to the exit pose (none: to the far side)."""
    half = math.dist(passage["entry"], passage["far"]) / 2.0
    before = [-d for d in DISTANCES_M if has_approach(passage) and d < passage["run_in_m"] + half - 1e-6]
    end = half + passage["run_out_m"] if has_exit(passage) else half
    return before + [0.0] + [end * f for f in (0.25, 0.5, 0.75)] + [end - 0.01]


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
        slowest = [max(r["calls_ms"]) for r in rows if r["calls_ms"]]  # per request: pooled, fast ticks would hide slow ones
        row[name] = (quantile(slowest, 0.99), max(slowest) if slowest else float("nan"))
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
    found = collections.defaultdict(list)
    for i, o, r in applied:
        for p in r["passages"]:
            if not p["applied"]:
                continue
            at = list(course(r["poses"], p, checked_places(p)).values())
            if any(v is None or v[0] > GATE_HEADING_RAD for v in at):
                found[f"heading over {GATE_HEADING_RAD} rad"].append(i)
            if any(v is not None and v[1] > GATE_BESIDE_M for v in at):
                found[f"more than {GATE_BESIDE_M} m beside the axis"].append(i)
            for kind, has in (("approach", has_approach), ("exit", has_exit)):
                if has(p) and pose_place(r["poses"], p, kind) is None:
                    found[f"the {kind} pose is not on the route"].append(i)
                if turns_near(r["poses"], p, kind):
                    found[f"a turn in place near the {kind} pose"].append(i)
            if crossings(r["poses"], p) != crossings(o["poses"], p):
                found["crosses the passage differently from off"].append(i)
        if len(inner_turns(r["poses"])) > len(inner_turns(o["poses"])):
            found["turns in place inside the route more often than off"].append(i)
    problems += [f"{what} on {len(where)} applied routes: {where[:10]}" for what, where in found.items()]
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
          f"{row['calls_on'][1]}; the slowest tick's ms (p99 and max over the requests): off {row['call_ms_off'][0]:.2f}, {row['call_ms_off'][1]:.2f}; "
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
