#!/usr/bin/env python3
"""Rerun a reference file's plant runs with the built binary and compare their log fingerprints (perception plan
Task 0, docs/superpowers/plans/2026-12-01-perception.md).

  python3 tools/plant/check_reference_logs.py [--reference FILE] [--repeat N] --out DIR [--container NAME]
  python3 tools/plant/check_reference_logs.py --write FILE [--reference FILE] --out DIR [--container NAME]

The reference file (default docs/experiments/campaign-revision/reference_logs.json, the frozen pipeline's) lists runs by name with their plant_campaign
arguments and the fingerprint of their log (medium_diag.log_fingerprint: every frame after the Hello). A change that
keeps the defaults must keep them. Prints EQUAL or DIFF per run and repetition; exits 1 on any DIFF. Runs go through
`docker exec` from the host, or the binary itself inside the container with --container "" (as plant_campaign.py).

--write FILE (Phase 6, design 5.2): another host's reference file. The loop's results are equal bit for bit on one
host only, so a PC does not reproduce the Mac's fingerprints: it runs the reference's runs twice, and if each run's two
logs are equal it writes FILE with the same runs and arguments and this host's fingerprints (exit 1 and no file
otherwise). `--reference FILE` then compares against it as before.
"""
import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path

import medium_diag
import plant_campaign

ROOT = Path(__file__).resolve().parents[2]
REFERENCE = "docs/experiments/campaign-revision/reference_logs.json"


def compare(reference, fingerprints):
    """The reference's run names whose fingerprint differs or is missing, in the reference's order."""
    return [name for name, run in reference["runs"].items() if fingerprints.get(name) != run["fingerprint"]]


def rerun(reference, out_dir, container):
    """Each reference run once into out_dir/<name>; the fingerprints by name (a failed run has none)."""
    fingerprints = {}
    for name, run in reference["runs"].items():
        run_dir = out_dir / name
        shutil.rmtree(run_dir, ignore_errors=True)
        run_dir.mkdir(parents=True)
        done = subprocess.run(plant_campaign.command({"args": run["args"]}, run_dir, container), capture_output=True,
                              text=True)
        log = run_dir / "run.mmlog"
        if done.returncode != 0 or not log.exists():
            print(f"FAILED {name}: exit {done.returncode}: {done.stderr.strip()[-300:]}", file=sys.stderr)
            continue
        fingerprints[name] = medium_diag.log_fingerprint(log)
    return fingerprints


def write_reference(reference, out_dir, container, target, host, build=None):
    """Runs the reference's runs twice (out_dir/w1, w2) and writes `target`: the same runs and arguments with this
    host's fingerprints, `host` and `build` (the binary that made them). The names of the runs that failed or whose
    two logs differ; no file is written when there are any."""
    first, second = (rerun(reference, out_dir / f"w{k}", container) for k in (1, 2))
    unstable = [name for name in reference["runs"] if name not in first or first.get(name) != second.get(name)]
    if unstable:
        return unstable
    written = {"description": f"{reference.get('description', '')} Rewritten on {host.get('cpu', 'another host')}: the "
                              "same runs and arguments, this host's fingerprints (check_reference_logs.py --write).".strip(),
               "host": host, "build": build,
               "runs": {name: {"args": run["args"], "fingerprint": first[name]} for name, run in reference["runs"].items()}}
    Path(target).parent.mkdir(parents=True, exist_ok=True)
    Path(target).write_text(json.dumps(written, indent=1) + "\n")
    return []


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--reference", default=REFERENCE)
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--out", required=True)
    ap.add_argument("--container", default=plant_campaign.CONTAINER)
    ap.add_argument("--write", metavar="FILE", help="write this host's reference file (the reference's runs, twice)")
    args = ap.parse_args(argv)
    reference = json.loads((ROOT / args.reference).read_text())
    out_dir = (ROOT / args.out).resolve()
    if args.write:
        if (ROOT / args.write).exists():  # never the frozen reference, never another host's file
            print(f"{args.write} exists: --write makes a new file and replaces none", file=sys.stderr)
            return 2
        sys.path.insert(0, str(ROOT / "tools/phase6"))
        import manifest
        unstable = write_reference(reference, out_dir, args.container, ROOT / args.write, manifest.host_facts(),
                                   manifest.build_facts(args.container))
        for name in reference["runs"]:
            print(f"{'UNSTABLE' if name in unstable else 'WRITTEN '} {name}")
        return 1 if unstable else 0
    different = set()
    for repetition in range(1, args.repeat + 1):
        changed = compare(reference, rerun(reference, out_dir / f"r{repetition}", args.container))
        for name in reference["runs"]:
            print(f"{'DIFF ' if name in changed else 'EQUAL'} {name} (repetition {repetition})")
        different.update(changed)
    return 1 if different else 0


if __name__ == "__main__":
    sys.exit(main())
