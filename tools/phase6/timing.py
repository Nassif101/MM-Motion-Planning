#!/usr/bin/env python3
"""Phase 6: the timing tables (design 5.7, RQ4) from the raw per-cycle samples a campaign run writes beside its
summary with --profile-timing (timing.json: wall times on the run's host, never in the run log).

    python3 tools/phase6/timing.py table RUN_SET_DIR... --out FILE.md [--csv FILE.csv] [--allow-unpinned]

Per run set and per layer, pooled over its runs: n, mean, median, p90, p95, p99, max (ms) and the share of samples over
the layer's budget: B5's cycle with the stop check against the 20 ms period; F2's solve against the delay the campaigns
assume (its cap) and against 75 % of it, the timing limit; perception against 30 ms. Per cell B5's cycle and F2's
solve. The load: CPU seconds per simulated second, the same without the simulator's share, the peak memory.

A timing run set is a result only if it ran one run at a time and pinned: a manifest with jobs above 1 is refused, one
without pinning too (--allow-unpinned shows it, marked: the Mac's dry run)."""
import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import manifest  # noqa: E402

B5_PERIOD_S = 0.020
PERCEPTION_BUDGET_S = 0.030
LIMIT_SHARE = 0.75  # F2's timing limit: p99 of the solve at most this share of the cap (user, 2026-12-10)
B5_PARTS = ("linearize_s", "collision_s", "setup_s", "solve_s", "total_s", "cycle_s")
FLAT = ("stop_check_s", "f2_solve_s", "perception_s", "route_search_s", "plant_step_s", "scan_cast_s")
# the tables' rows: key of the pooled samples, the CSV's name, the table's name
LAYERS = [("b5_cycle_s", "b5_cycle", "B5 cycle with the stop check"), ("b5_total_s", "b5_total", "B5 cycle"),
          ("b5_linearize_s", "b5_linearize", "B5 linearization"), ("b5_collision_s", "b5_collision", "B5 collision rows"),
          ("b5_setup_s", "b5_setup", "B5 QP setup"), ("b5_solve_s", "b5_solve", "B5 QP solve"),
          ("stop_check_s", "stop_check", "stop check"), ("f2_solve_s", "f2_solve", "F2 solve"),
          ("perception_s", "perception", "perception (per scan)"), ("route_search_s", "route_search", "route search (per tick)"),
          ("plant_step_s", "plant_step", "simulator step (not the stack's)"), ("scan_cast_s", "scan_cast", "simulated scan (not the stack's)")]
CSV_HEADER = "run_set,scope,layer,n,mean_ms,p50_ms,p90_ms,p95_ms,p99_ms,max_ms,budget_ms,over_share"


def samples_of(run_dir):
    """A run's timing.json (ValueError naming the run when it has none: it did not run with --profile-timing)."""
    path = Path(run_dir) / "timing.json"
    if not path.is_file():
        raise ValueError(f"{Path(run_dir).name}: no timing.json (not a --profile-timing run, or it died)")
    return json.loads(path.read_text())


def pool(run_dirs):
    """Per layer the samples (s) of all the runs: B5's parts as b5_<part>, the others under their own key."""
    out = {f"b5_{part}": [] for part in B5_PARTS}
    out.update({key: [] for key in FLAT})
    for run_dir in run_dirs:
        record = samples_of(run_dir)
        for part in B5_PARTS:
            out[f"b5_{part}"] += record.get("b5", {}).get(part, [])
        for key in FLAT:
            out[key] += record.get(key, [])
    return out


def percentiles(samples):
    """n, mean, p50, p90, p95, p99, max in ms of samples in s (a percentile is the smallest sample with at least that
    share of the samples at or below it); {"n": 0} for none."""
    if not samples:
        return {"n": 0}
    ordered = sorted(samples)
    n = len(ordered)

    def at(q):
        return 1e3 * ordered[max(0, math.ceil(q * n - 1e-9) - 1)]

    return {"n": n, "mean": 1e3 * sum(ordered) / n, "p50": at(0.50), "p90": at(0.90), "p95": at(0.95), "p99": at(0.99),
            "max": 1e3 * ordered[-1]}


def over(samples, budget_s):
    """The share of samples strictly above the budget (0 for none)."""
    return sum(1 for x in samples if x > budget_s) / len(samples) if samples else 0.0


def cap_of(run_dirs):
    """The runs' assumed delay (s), which F2's solve is judged against; ValueError for two caps, None for runs without
    the medium layer."""
    caps = {samples_of(d).get("medium_cap_s") for d in run_dirs} - {None}
    if len(caps) > 1:
        raise ValueError(f"runs with more than one cap ({sorted(caps)}): one candidate per table")
    return caps.pop() if caps else None


def f2_limit(run_dirs):
    """The timing limit (design 5.3): F2's solve p99 at most 75 % of the cap the runs assume."""
    cap = cap_of(run_dirs)
    if cap is None:
        raise ValueError("no cap in these runs: not F2's")
    solves = pool(run_dirs)["f2_solve_s"]
    p99 = percentiles(solves).get("p99", 0.0)
    return {"p99_ms": p99, "limit_ms": 1e3 * LIMIT_SHARE * cap, "cap_ms": 1e3 * cap, "over_cap_share": over(solves, cap),
            "passes": bool(solves) and p99 <= 1e3 * LIMIT_SHARE * cap + 1e-9}


def load(run_dirs):
    """The process's CPU seconds per simulated second over the runs, the same without the simulator's share (the
    plant's steps and the simulated scans, wall time), and the largest peak memory (MB)."""
    cpu = simulator = sim = peak = 0.0
    for run_dir in run_dirs:
        record = samples_of(run_dir)
        cpu += record["process"]["cpu_user_s"] + record["process"]["cpu_system_s"]
        simulator += sum(record.get("plant_step_s", [])) + sum(record.get("scan_cast_s", []))
        sim += record["sim_time_s"]
        peak = max(peak, record["process"]["peak_rss_kb"] / 1024.0)
    return {"cpu_s_per_sim_s": cpu / sim if sim else 0.0, "without_simulator": (cpu - simulator) / sim if sim else 0.0,
            "peak_rss_mb": peak}


def runs_of(run_set_dir):
    """A run set's run directories (those with a summary; the warm-up is not one)."""
    return sorted(p.parent for p in Path(run_set_dir).glob("*/summary.json"))


def budgets(cap):
    out = {"b5_cycle_s": B5_PERIOD_S, "b5_total_s": B5_PERIOD_S, "perception_s": PERCEPTION_BUDGET_S}
    if cap is not None:
        out["f2_solve_s"] = cap
    return out


def _ms(value):
    return f"{value:.2f}" if value < 10 else f"{value:.1f}"


def _row(name, samples, budget):
    p = percentiles(samples)
    if not p["n"]:
        return None
    cells = [name, str(p["n"])] + [_ms(p[k]) for k in ("mean", "p50", "p90", "p95", "p99", "max")]
    cells += [f"{1e3 * budget:g}", f"{100 * over(samples, budget):.2f} %"] if budget is not None else ["", ""]
    return "| " + " | ".join(cells) + " |"


def _csv(run_set, scope, layer, samples, budget):
    p = percentiles(samples)
    if not p["n"]:
        return None
    values = [f"{p[k]:.4f}" for k in ("mean", "p50", "p90", "p95", "p99", "max")]
    tail = [f"{1e3 * budget:g}", f"{over(samples, budget):.5f}"] if budget is not None else ["", ""]
    return ",".join([run_set, scope, layer, str(p["n"])] + values + tail)


def table(run_set_dirs, allow_unpinned=False):
    """The Markdown and the CSV lines of the timing tables of these run sets. ValueError for a run set that is no
    timing result (jobs above 1, not pinned) or has a run without samples."""
    text, csv = [], [CSV_HEADER]
    for run_set_dir in map(Path, run_set_dirs):
        record = manifest.read(run_set_dir)
        name = record["run_set"]["name"]
        if record["jobs"] != 1:
            raise ValueError(f"{name}: ran with jobs {record['jobs']}: a timing run set runs one at a time")
        pinned = record["pinning"] not in (None, "none")
        if not pinned and not allow_unpinned:
            raise ValueError(f"{name}: no pinning in its manifest: no timing result (--allow-unpinned shows it)")
        runs = runs_of(run_set_dir)
        pooled, cap = pool(runs), cap_of(runs)
        budget = budgets(cap)
        loads = [json.loads((d / "load.json").read_text())["loadavg"][0] for d in runs if (d / "load.json").is_file()]
        text += [f"### {name}", "",
                 f"Host: {record['host'].get('cpu')} ({record['host'].get('os')}); tag {record['tag']}; {len(runs)} runs "
                 f"({len(record['run_set']['cells'])} cells, seeds 1-{record['run_set']['seeds']}), one at a time, "
                 + (f"pinned to {record['pinning']}" if pinned else "**not pinned: no result**")
                 + (f"; largest 1-minute load average at a run's start {max(loads):.2f} (it holds the run before, so about "
                    "the binary's busy threads is a quiet host)" if loads else "") + ".", "",
                 "| Layer | n | mean | p50 | p90 | p95 | p99 | max | budget (ms) | over |", "|---|---|---|---|---|---|---|---|---|---|"]
        for key, short, shown in LAYERS:
            row = _row(shown, pooled[key], budget.get(key))
            if row:
                text.append(row)
                csv.append(_csv(name, "pooled", short, pooled[key], budget.get(key)))
        if cap is not None and pooled["f2_solve_s"]:
            limit = f2_limit(runs)
            text += ["", f"F2's timing limit: solve p99 {_ms(limit['p99_ms'])} ms against {limit['limit_ms']:g} ms "
                         f"(75 % of the cap of {limit['cap_ms']:g} ms): {'holds' if limit['passes'] else 'does NOT hold'}; "
                         f"{100 * limit['over_cap_share']:.2f} % of the solves over the cap."]
        text += ["", "| Cell | B5 cycle with the stop check: p50 / p99 / max (ms), over 20 ms | F2 solve: p50 / p99 / max (ms), over the cap |",
                 "|---|---|---|"]
        by_cell = {}
        for d in runs:
            by_cell.setdefault(json.loads((d / "summary.json").read_text()).get("cell", d.name), []).append(d)
        for cell, dirs in by_cell.items():
            part = pool(dirs)
            shown = []
            for key, short in (("b5_cycle_s", "b5_cycle"), ("f2_solve_s", "f2_solve")):
                p = percentiles(part[key])
                if p["n"] and key in budget:
                    shown.append(f"{_ms(p['p50'])} / {_ms(p['p99'])} / {_ms(p['max'])}, {100 * over(part[key], budget[key]):.2f} %")
                    csv.append(_csv(name, cell, short, part[key], budget[key]))
                else:
                    shown.append("-")
            text.append(f"| {cell} | {shown[0]} | {shown[1]} |")
        used = load(runs)
        text += ["", f"Load: {used['cpu_s_per_sim_s']:.2f} CPU seconds per simulated second ({used['without_simulator']:.2f} "
                     f"without the simulator's steps and scans); peak memory {used['peak_rss_mb']:.0f} MB.", ""]
    return "\n".join(text), csv


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="step", required=True)
    t = sub.add_parser("table")
    t.add_argument("run_sets", nargs="+", metavar="RUN_SET_DIR")
    t.add_argument("--out", required=True)
    t.add_argument("--csv")
    t.add_argument("--allow-unpinned", action="store_true")
    args = ap.parse_args(argv)
    text, csv = table(args.run_sets, args.allow_unpinned)
    Path(args.out).write_text(text + "\n")
    if args.csv:
        Path(args.csv).write_text("\n".join(csv) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
