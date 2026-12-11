#!/usr/bin/env python3
"""Phase 6: the run matrix (design 5.2 item 4). Every run set of the final evaluation, derived from the final corpus:
one condition per run set, one directory per run set (experiment_runs/phase6/<stage>/<name>).

    python3 tools/phase6/run_matrix.py write [--profile 25_1]   # docs/experiments/phase6/run_matrix.json
    python3 tools/phase6/run_matrix.py list

A run set: name, stage (s1: the four candidates of F2's rate and parallel_seeds; final; abl; timing; probe), method
(f2, b5, f2_4joint in process; b1 to b4 through the ROS stack), condition (given, perceived; ros for b1 to b4), cells,
seeds (1..N), variant (the tag in the run names, where a setting differs from the shipped one), options (the campaign
tool's, the same for every cell), medium_config, b5_config, timing. What differs per cell (the route source, movers
that do not yield) is read from the corpus when the invocations are built.

The profile is the main-table candidate (the user's at checkpoint 1; the tag's until then): F2's final rows are its s1
run sets, and the ablations' configurations are derived from its configuration (variants.py)."""
import argparse
import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
TAG = "pipeline-frozen-2026-12-11"
CORPUS = "docs/experiments/campaign-revision/corpus_final.json"
MATRIX = "docs/experiments/phase6/run_matrix.json"
CONFIGS = "docs/experiments/phase6/configs"
MEDIUM_DIR = "ros2_ws/src/mobile_manipulator_medium/config"
# The candidates of Stage 1 (design 5.3): F2's rate (2.5 or 5 Hz) and parallel_seeds (1 or 4); the configuration
# (None: the shipped medium.yaml) and the tag in the run names.
PROFILES = {"25_1": (None, None), "25_4": (f"{CONFIGS}/medium_ps4.yaml", "ps4"),
            "50_1": (f"{MEDIUM_DIR}/medium_5hz.yaml", "hz5"), "50_4": (f"{CONFIGS}/medium_5hz_ps4.yaml", "hz5ps4")}
RECORD = ["--prediction", "--seed-detail", "--diagnostics"]  # what the tables and the diagnosis read (tilt seeds: the seed rows)
CONDITIONS = {"given": [], "perceived": ["--perception", "perceived", "--lidar", "--scan-decimation", "100"]}
SHORT = {"given": "given", "perceived": "perc"}
# 5.7: one cell per regime (open yard, a 1.05 m door, a gap, a low beam, door then beam, a worker crossing, the unknown
# pallet, a tilted cell).
TIMING_CELLS = ["v2_open_yard_nav", "v2_door_105_nav", "e3_gap_straight_3", "v2_low_beam_123_nav", "v2_door_then_beam_nav",
                "v2_worker_crossing_nav", "v2_unknown_pallet_nav", "tilt_beam_nav"]
# 5.2 item 3: three door cells, two gap cells, two beam cells, two worker cells, the two tilted cells.
PROBE_CELLS = ["v2_door_105_nav", "v2_room_r4_nav", "v2_store_room_nav", "e3_gap_straight_3", "e3_gap_turn_3",
               "e3_beam_straight_3", "e3_beam_turn_3", "v2_worker_crossing_nav", "v2_worker_late_crossing_nav",
               "tilt_beam_nav", "tilt_gap_nav"]
# the transfer check's cell groups (design 5.2: three door cells, two gap cells, two beam cells, two worker cells, the
# two tilted cells)
PROBE_GROUPS = {"doors": PROBE_CELLS[0:3], "gaps": PROBE_CELLS[3:5], "beams": PROBE_CELLS[5:7],
                "workers": PROBE_CELLS[7:9], "tilted": PROBE_CELLS[9:11]}
CONTROLLERS = {"b1": ["--controller", "dwb"], "b2": ["--controller", "mppi"], "b3": ["--controller", "rpp"],
               "b4": ["--controller", "rpp", "--footprint-mode", "dynamic"]}
KINDS = {"f2": "f2", "f2_4joint": "f2", "b5": "b5"}


def _options(condition, stop_check=True, extra=(), timing=False):
    return (["--mode", "realistic"] + (["--stop-check"] if stop_check else []) + RECORD + CONDITIONS[condition]
            + list(extra) + (["--profile-timing"] if timing else []))


def _run_set(name, stage, method, condition, cells, seeds=20, variant=None, medium_config=None, b5_config=None,
             stop_check=True, extra=(), timing=False):
    options = [] if condition == "ros" else _options(condition, stop_check, extra, timing)
    return {"name": name, "stage": stage, "method": method, "condition": condition, "cells": list(cells), "seeds": seeds,
            "variant": variant, "options": options, "medium_config": medium_config, "b5_config": b5_config, "timing": timing}


def build(corpus, profile="25_1"):
    """The matrix of the final corpus (the parsed corpus_final.json) for a main-table profile."""
    cells = corpus["cells"]

    def of_method(method):
        return [c["cell"] for c in cells if method in c["methods"]]

    def of_set(*names):
        return [c["cell"] for c in cells if c["set"] in names]

    f2 = of_method("f2")
    core = [c["cell"] for c in cells if c["set"] == "core" and "f2" in c["methods"]]  # the thirteen navigate cells
    base_config, base_tag = PROFILES[profile]

    def tagged(tag):  # a variant on a profile that has its own configuration carries both in its tag
        return tag if base_tag is None else f"{base_tag}_{tag}"

    def timed(names):  # an ablation's timing cells: the core's two (the open yard, the 1.05 m door: every ablation
        # runs them) and the timing set's cells in its sets; compared with the default's rows of the same cells
        return [c for c in TIMING_CELLS if c in ("v2_open_yard_nav", "v2_door_105_nav") or c in of_set(*names)]

    run_sets = []
    # Stage 1 (5.3): the four candidates on F2's cells, both conditions; their timing on the timing set, seeds 1-5.
    for name, (config, tag) in PROFILES.items():
        for condition in ("given", "perceived"):
            run_sets.append(_run_set(f"f2_{name}_{SHORT[condition]}", "s1", "f2", condition, f2, variant=tag, medium_config=config))
            run_sets.append(_run_set(f"t_f2_{name}_{SHORT[condition]}", "timing", "f2", condition, TIMING_CELLS, seeds=5,
                                     variant=tag, medium_config=config, timing=True))
    # The final run (5.5): F2's rows are the profile's s1 run sets.
    four_joint = f"{MEDIUM_DIR}/medium_4joint.yaml" if base_config is None else f"{CONFIGS}/medium_4joint_{base_tag}.yaml"
    for condition in ("given", "perceived"):
        run_sets.append(_run_set(f"b5_{SHORT[condition]}", "final", "b5", condition, of_method("b5")))
        run_sets.append(_run_set(f"t_b5_{SHORT[condition]}", "timing", "b5", condition, TIMING_CELLS, seeds=5, timing=True))
        run_sets.append(_run_set(f"f2_4joint_{SHORT[condition]}", "final", "f2_4joint", condition, of_method("f2_4joint"),
                                 variant=tagged("j4"), medium_config=four_joint))
    for method in ("b1", "b2", "b3", "b4"):
        run_sets.append(_run_set(method, "final", method, "ros", of_method(method)))
    # The ablations (5.6), perceived: the core's navigate cells and the sets the switch acts on. A1 and A2 are the s1
    # run sets, A13 the final run's; A3 is timing only; A4's tilted rows are final/f2_4joint_perc's.
    ablations = [
        ("a04_4joint", "f2_4joint", ["tightness", "low_passes"], dict(variant=tagged("j4"), medium_config=four_joint), True),
        ("a05_f1", "f2", ["tightness"], dict(variant=tagged("f1"), medium_config=f"{CONFIGS}/medium_f1.yaml"), False),
        ("a05_f3", "f2", ["tightness"], dict(variant=tagged("f3"), medium_config=f"{CONFIGS}/medium_f3.yaml"), False),
        ("a06_midstage", "f2", ["tightness", "tilted", "low_passes"],
         dict(variant=tagged("mid"), medium_config=base_config, b5_config=f"{CONFIGS}/b5_midstage.yaml"), True),
        ("a07_contact", "f2", ["tightness"], dict(variant=tagged("cp"), medium_config=f"{CONFIGS}/medium_contact.yaml"), True),
        ("a08_osqp", "f2", ["tightness"],
         dict(variant=tagged("osqp"), medium_config=base_config, b5_config=f"{CONFIGS}/b5_osqp.yaml"), True),
        ("a09_h10", "f2", ["tightness", "workers"],
         dict(variant=tagged("h10"), medium_config=base_config, b5_config=f"{CONFIGS}/b5_h10.yaml"), True),
        ("a09_h30", "f2", ["tightness", "workers"],
         dict(variant=tagged("h30"), medium_config=base_config, b5_config=f"{CONFIGS}/b5_h30.yaml"), True),
        ("a10_nostop", "f2", ["workers", "unknown"], dict(variant=base_tag, medium_config=base_config, stop_check=False), True),
        ("a11_nomodel", "f2", ["tightness", "tilted"],
         dict(variant=base_tag, medium_config=base_config, extra=["--tracking-model", "none"]), False),
        ("a12_nopolicy", "f2", ["workers"], dict(variant=base_tag, medium_config=base_config, extra=["--no-worker-policy"]), False),
        ("a14_notilt", "f2", ["tilted", "tightness", "low_passes"],
         dict(variant=tagged("notilt"), medium_config=f"{CONFIGS}/medium_notilt.yaml"), True),
    ]
    for name, method, sets, settings, timing in ablations:
        run_sets.append(_run_set(name, "abl", method, "perceived", core + [c for c in of_set(*sets) if c not in core], **settings))
        if timing:  # three seeds; A4 times the tilted cell too (its set, though its outcome rows are the final run's)
            run_sets.append(_run_set(f"t_{name}", "timing", method, "perceived",
                                     timed(sets + (["tilted"] if name == "a04_4joint" else [])), seeds=3, timing=True, **settings))
    # A5: F1's and F3's solve time against the cap (three cells' regimes are enough for that row).
    for name in ("a05_f1", "a05_f3"):
        short = name[-2:]
        run_sets.append(_run_set(f"t_{name}", "timing", "f2", "perceived", timed(["tightness"]), seeds=3,
                                 variant=tagged(short), medium_config=f"{CONFIGS}/medium_{short}.yaml", timing=True))
    # A3: the plans of four workers at the budget of 30, made by one worker at a budget of 120, at the profile's rate
    # (its fingerprints are checked against the four-worker candidate's of that rate).
    serial_config, serial_tag = PROFILES[f"{profile[:2]}_1"]
    run_sets.append(_run_set("t_a03_serial120", "timing", "f2", "perceived", TIMING_CELLS, seeds=3,
                             variant="ser120" if serial_tag is None else f"{serial_tag}_ser120", medium_config=serial_config,
                             extra=["--iteration-budget", "120"], timing=True))
    # The host transfer check (5.2 item 3): F2 at the tag's defaults.
    run_sets.append(_run_set("probe_f2_perc", "probe", "f2", "perceived", PROBE_CELLS))
    for run_set in run_sets:  # the timing cells in the timing set's order, the others in the corpus's
        order = TIMING_CELLS if run_set["timing"] else [c["cell"] for c in cells]
        run_set["cells"] = sorted(run_set["cells"], key=order.index)
    return {"tag": TAG, "corpus": CORPUS, "corpus_sha256": hashlib.sha256(json.dumps(corpus, sort_keys=True).encode()).hexdigest(),
            "profile": profile, "run_sets": run_sets}


def invocations(run_set, corpus, jobs, seeds=None):
    """The `plant_campaign.py` argument lists (from `run`, without --out) of an in-process run set: one per group of
    cells that share the route source (lattice: --routes lattice; own: the scenario's route, no option) and the movers
    (--movers-no-yield), in the corpus's order."""
    if run_set["method"] not in KINDS:
        raise ValueError(f"run set {run_set['name']}: {run_set['method']} runs through the ROS stack (baseline_runs)")
    by_cell = {c["cell"]: c for c in corpus["cells"]}
    groups = {}
    for cell in run_set["cells"]:
        groups.setdefault((by_cell[cell]["routes"], bool(by_cell[cell].get("movers_no_yield"))), []).append(cell)
    out = []
    for (routes, no_yield), cells in groups.items():
        args = ["run", "--corpus", CORPUS, "--cells", ",".join(cells), "--seeds", str(seeds or run_set["seeds"]),
                "--jobs", str(jobs), "--kinds", KINDS[run_set["method"]]] + run_set["options"]
        if routes == "lattice":
            args += ["--routes", "lattice"]
        elif routes != "own":
            raise ValueError(f"cell {cells[0]}: routes {routes!r} (lattice|own)")
        if no_yield:
            args.append("--movers-no-yield")
        if run_set["medium_config"]:
            args += ["--medium-config", run_set["medium_config"]]
        if run_set["b5_config"]:
            args += ["--b5-config", run_set["b5_config"]]
        if run_set["variant"]:
            args += ["--tag", run_set["variant"]]
        out.append(args)
    return out


def baseline_runs(run_set, seeds=None):
    """The runs of a baseline run set (b1 to b4): cell, method, seed and the controller's arguments of
    run_nav_scenario.py, seed by seed over the cells (a stopped run set has whole seeds)."""
    if run_set["method"] not in CONTROLLERS:
        raise ValueError(f"run set {run_set['name']}: {run_set['method']} runs in process (invocations)")
    return [{"cell": cell, "method": run_set["method"], "seed": seed, "controller_args": list(CONTROLLERS[run_set["method"]])}
            for seed in range(1, (seeds or run_set["seeds"]) + 1) for cell in run_set["cells"]]


def load():
    """The committed matrix."""
    return json.loads((ROOT / MATRIX).read_text())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="step", required=True)
    w = sub.add_parser("write")
    w.add_argument("--profile", choices=sorted(PROFILES), default="25_1")
    sub.add_parser("list")
    args = ap.parse_args()
    if args.step == "write":
        import variants  # the configurations belong to the profile: written with the matrix, never apart from it
        variants.write_all(args.profile)
        matrix = build(json.loads((ROOT / CORPUS).read_text()), args.profile)
        (ROOT / MATRIX).write_text(json.dumps(matrix, indent=1) + "\n")
        print(f"{MATRIX}: {len(matrix['run_sets'])} run sets, profile {args.profile}")
        return 0
    for run_set in load()["run_sets"]:
        runs = len(run_set["cells"]) * run_set["seeds"]
        print(f"{run_set['stage']:7s} {run_set['name']:18s} {run_set['method']:9s} {run_set['condition']:9s} "
              f"{len(run_set['cells']):3d} cells x {run_set['seeds']:2d} = {runs:4d} runs")
    return 0


if __name__ == "__main__":
    sys.exit(main())
