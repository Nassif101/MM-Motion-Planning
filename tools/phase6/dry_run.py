#!/usr/bin/env python3
"""Phase 6: the dry run (plan Task 7) and the rehearsal (plan Task 8, design 5.2). Every run set into its own root:
the first pass of the switch audit and the test of the tools end to end. Its numbers are no results.

    python3 tools/phase6/dry_run.py plan [--all-cells]        # the cells of every run set
    python3 tools/phase6/dry_run.py run [--out-root DIR] [--seeds N] [--all-cells] [--baselines b1,b2] [--pin CPUS] [--jobs J]
    python3 tools/phase6/dry_run.py tables [--out-root DIR] [--profile 25_1]

`run`, the dry run (the Mac; the defaults): one seed of every in-process run set of the matrix on at most three of
its cells (the open yard and one cell of two other sets: the set an ablation's switch acts in first, the others in
turn, so that every set is run somewhere); the timing run sets on two cells, one run at a time (`--pin none` where the
host cannot pin: the Mac); then B1 and B2 on the open yard, on the stacks that are up (baseline_runner.py up N first).
The rehearsal (the reference host):

    python3 tools/phase6/dry_run.py run --out-root experiment_runs/phase6/rehearsal --seeds 2 --all-cells \
        --baselines b1,b2,b3,b4 --pin CPUS --jobs J

every run set on every cell of its own (the timing run sets on two), B1 to B4 on every cell of theirs, the missions
with them. `tables`: every table of tables.py and timing.py from those directories, with --allow-incomplete, into
OUT_ROOT/tables; the exit code counts the tables that failed."""
import argparse
import collections
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_matrix  # noqa: E402
import run_sets  # noqa: E402

OUT_ROOT = "experiment_runs/phase6/dryrun"
YARD = "v2_open_yard_nav"
ORDER = ("tilted", "workers", "tightness", "low_passes", "unknown")
# the set an ablation's switch acts in (a part of the run set's name -> the set that comes first)
PREFER = {"notilt": "tilted", "nopolicy": "workers", "nostop": "workers", "nomodel": "tilted", "4joint": "tilted",
          "h10": "workers", "h30": "workers"}


def plan(matrix=None, corpus=None, all_cells=False):
    """[(run set, its cells of the dry run)] for the in-process run sets, in the matrix's order. `all_cells` (the
    rehearsal): every cell of a run set; a timing run set keeps its two."""
    matrix = matrix or run_matrix.load()
    sets = {entry["cell"]: entry["set"] for entry in (corpus or run_sets.corpus())["cells"]}
    out, turn = [], 0
    for run_set in matrix["run_sets"]:
        if run_set["method"] in run_matrix.CONTROLLERS:
            continue
        by_set = collections.OrderedDict()
        for cell in run_set["cells"]:
            by_set.setdefault(sets[cell], []).append(cell)
        names = [name for name in ORDER if name in by_set]
        if names:
            names = names[turn % len(names):] + names[:turn % len(names)]
        turn += 1
        for key, first in PREFER.items():
            if key in run_set["name"] and first in names:
                names = [first] + [name for name in names if name != first]
        cells = [YARD] if YARD in run_set["cells"] else []
        for name in names + ["core"]:
            for cell in by_set.get(name, []):
                if len(cells) < (2 if run_set["timing"] else 3) and cell not in cells:
                    cells.append(cell)
                    break
        out.append((run_set, list(run_set["cells"]) if all_cells and not run_set["timing"] else cells))
    return out


def run_commands(args):
    """[(run set, the runner's command)] for the in-process run sets."""
    out = []
    for run_set, cells in plan(all_cells=args.all_cells):
        command = [sys.executable, "tools/phase6/run_sets.py", "run", run_set["name"], "--seeds", str(args.seeds),
                   "--cells", ",".join(cells), "--out-root", args.out_root]
        command += ["--jobs", "1", "--pin", args.pin] if run_set["timing"] else ["--jobs", str(args.jobs)]
        out.append((run_set, command))
    return out


def baseline_commands(args):
    """The baseline runner's commands: every named baseline on every cell of its run set (`--all-cells`: one call),
    else on one cell each (the open yard, or the run set's first cell: a mission), the baselines of one cell in one
    call."""
    names = [] if args.baselines == "none" else args.baselines.split(",")
    head = [sys.executable, "tools/phase6/baseline_runner.py", "run"]
    tail = ["--seeds", str(args.seeds), "--out-root", args.out_root]
    if args.all_cells:
        return [head + names + tail] if names else []
    by_cell = collections.OrderedDict()
    cells = {r["name"]: r["cells"] for r in run_matrix.load()["run_sets"]}
    for name in names:
        by_cell.setdefault(YARD if YARD in cells[name] else cells[name][0], []).append(name)
    return [head + group + tail + ["--cells", cell] for cell, group in by_cell.items()]


GONE = 3  # run_sets.py's exit code when the container does not run


def run(args):
    failed = []
    for run_set, command in run_commands(args):
        code = subprocess.run(command, cwd=ROOT).returncode
        print(f"## {run_set['name']}: exit {code}", flush=True)
        if code:
            failed.append(run_set["name"])
        if code == GONE:
            print("the container does not run: the dry run stops here; started again it goes on", flush=True)
            return 1
    for command in baseline_commands(args):
        names = ", ".join(command[3:command.index("--seeds")])
        code = subprocess.run(command, cwd=ROOT).returncode
        print(f"## {names}: exit {code}", flush=True)
        if code:
            failed.append(names)
    print("FAILED:", ", ".join(failed) if failed else "none", flush=True)
    return int(bool(failed))


def table_commands(out_root, profile):
    """The table commands of a dry run's directories (those that are there), as argument lists."""
    root = Path(out_root)
    out, tables, timing = root / "tables", ["tools/phase6/tables.py"], ["tools/phase6/timing.py"]

    def there(*names):
        return [str(root / name) for name in names if (ROOT / root / name / "manifest.json").is_file()]

    given, perceived = f"s1/f2_{profile}_given", f"s1/f2_{profile}_perc"
    commands = [tables + ["main", "--profile", profile, "--root", str(root), "--out", str(out / "main")]]
    for variant in ("b5", "f2_4joint"):
        if len(there(given, perceived, f"final/{variant}_given", f"final/{variant}_perc")) == 4:
            commands.append(tables + ["pair", "--base"] + there(given, perceived) + ["--variant"]
                            + there(f"final/{variant}_given", f"final/{variant}_perc")
                            + ["--out", str(out / f"pair_f2_{variant}.md")])
    for ablation in sorted(p.name for p in (ROOT / root / "abl").glob("*") if p.is_dir()):
        commands.append(tables + ["pair", "--base"] + there(perceived) + ["--variant", str(root / "abl" / ablation),
                                  "--out", str(out / f"pair_{ablation}.md")])
    if len(there("final/b1", "final/b2")) == 2:
        commands.append(tables + ["unpaired", "--a", str(root / "final/b1"), "--b", str(root / "final/b2"), "--out",
                                  str(out / "unpaired_b1_b2.md")])
    candidates = there(*[f"timing/t_f2_{p}_{c}" for p in run_matrix.PROFILES for c in ("given", "perc")])
    if candidates:
        commands.append(tables + ["candidates", "--timing"] + candidates + ["--root", str(root), "--allow-unpinned",
                                                                             "--out", str(out / "candidates.md")])
    for probe in there("probe/probe_f2_perc"):  # one host twice: the table's form, not a check
        commands.append(tables + ["transfer", "--mac", probe, "--pc", probe, "--out", str(out / "transfer.md")])
    tilt = there(given, perceived, "abl/a14_notilt")
    if tilt:
        commands.append(tables + ["tilt"] + tilt + ["--out", str(out / "tilt.md")])
    timed = sorted(str(p.parent.relative_to(ROOT)) for p in (ROOT / root / "timing").glob("*/manifest.json"))
    if timed:
        commands.append(timing + ["table"] + timed + ["--out", str(out / "timing.md"), "--csv", str(out / "timing.csv"),
                                  "--allow-unpinned"])
    return [command + ["--allow-incomplete"] for command in commands]


def make_tables(args):
    (ROOT / args.out_root / "tables").mkdir(parents=True, exist_ok=True)
    failed = 0
    for command in table_commands(args.out_root, args.profile):
        code = subprocess.run([sys.executable] + command, cwd=ROOT).returncode
        print(f"## {' '.join(command[:2])} -> {command[command.index('--out') + 1]}: exit {code}", flush=True)
        failed += code not in (0,)
    return failed


def parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="step", required=True)
    p = sub.add_parser("plan")
    p.add_argument("--all-cells", action="store_true")
    r = sub.add_parser("run")
    r.add_argument("--out-root", default=OUT_ROOT)
    r.add_argument("--seeds", type=int, default=1, help="seeds 1..N of every run set (the rehearsal: 2)")
    r.add_argument("--all-cells", action="store_true", help="every cell of every run set (the rehearsal)")
    r.add_argument("--baselines", default="b1,b2", help="the baseline run sets, or none (the rehearsal: b1,b2,b3,b4)")
    r.add_argument("--pin", default="none", help="the timing run sets' CPUs (taskset -c), or none (the Mac)")
    r.add_argument("--jobs", type=int, default=2, help="the other run sets' runs side by side")
    t = sub.add_parser("tables")
    t.add_argument("--out-root", default=OUT_ROOT)
    t.add_argument("--profile", default="25_1")
    return ap


def main(argv=None):
    args = parser().parse_args(argv)
    if args.step == "plan":
        rows = plan(all_cells=args.all_cells)
        for run_set, cells in rows:
            print(run_set["stage"], run_set["name"], ",".join(cells))
        print(f"{len(rows)} run sets, {sum(len(cells) for _, cells in rows)} cells")
        return 0
    return run(args) if args.step == "run" else make_tables(args)


if __name__ == "__main__":
    sys.exit(main())
