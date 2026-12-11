"""Run campaigns on the MuJoCo plant in parallel (MuJoCo plant plan Task 8).

    python3 tools/plant/plant_campaign.py run --corpus FILE --mode ideal|realistic --seeds N --jobs J --out DIR
        [--kinds f2,b5] [--lidar] [--timeout-s T] [--container NAME] [--profile P --tag T] [--b5-config F]
        [--start-nudge EPS]
    python3 tools/plant/plant_campaign.py table --out DIR

`run` starts the cells x seeds x kinds runs of the plant_campaign binary, J at a time (from the host through
`docker exec`, or directly inside the container with --container ""), each into DIR/<cell>-<kind>-<mode>-s<seed>/
(summary.json, run.mmlog). Seeds perturb the start pose (+-1 mm, +-1 mrad) and drive the plant's noise: judge results
on the distributions over seeds (tune-with-ensembles). `table` prints the runs and the per-cell ensemble.
"""
import datetime
import re
import os
import argparse
import hashlib
import json
import math
import shlex
import statistics
import subprocess
import threading
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CONTAINER = os.environ.get("MM_CONTAINER", "mm-motion-planning-ma-robot-sim-1")  # Phase 6: one container per stack, another host
WORKSPACE = "/workspaces/mm-motion-planning"
BINARY = "ros2_ws/install/mobile_manipulator_campaign/lib/mobile_manipulator_campaign/plant_campaign"


def load_corpus(path):
    return json.loads(Path(path).read_text())["cells"]


def runs_of(cells, seeds, mode, kinds=("f2", "b5"), lidar=False, timeout_s=None, profile=None, tag=None,
            b5_config=None, start_nudge=None, seed_list=None, cells_only=None, diagnostics=False,
            tracking_model=None, tracking_adaptation=None, profile_timing=False, row_trace=False, medium_config=None,
            routes="recorded", prediction=False, seed_detail=False, iteration_budget=None, perception="given",
            stop_check=False, scan_decimation=None, route_approach=None, row_trace_all=False, movers_no_yield=False, worker_policy=None):
    """One run per cell, seed (1..seeds) and kind: its directory name and the binary's arguments (but --out). A
    `profile` variant (the grip ensemble) or a `b5_config` variant (E1) is passed to every run, its `tag` in the run
    names; `start_nudge` (rad, E1's twins) is added to every run's start yaw and marks the runs `twin` (name suffix
    -n). E2: `seed_list` replaces 1..seeds, `cells_only` keeps those corpus cells (ValueError naming an unknown one),
    `diagnostics` records the gate and command diagnostics (--diagnostics). E2 Task 7: `tracking_model` (a
    repository-relative model file, or "none": the unicycle) and `tracking_adaptation` ("on" or "off") override the B5
    config's for every run; either one is a variant and needs a `tag`. E3 Task 1: `row_trace` records B5's row trace
    (--row-trace), a diagnostic like `diagnostics`; review-fixes: `row_trace_all` that trace at every stage of B5's
    horizon (--row-trace-all, in place of --row-trace). E3 Task 4: `medium_config` (a repository-relative medium.yaml
    variant) is passed to every run and needs a `tag`. Spec 2 Task 8: `routes` "lattice" plans every run's routes with
    the Smac Lattice port (--routes lattice): no bag, both kinds (b5: B5 alone on the generated route, campaign
    revision Task 11), a cell's optional `goals`
    (a repository-relative goal script) passed with --goals, and "-lattice" in the run names. Medium diagnosis Task 1:
    `prediction` (--prediction, B5's plan) and `seed_detail` (--seed-detail, the richer seed rows) are diagnostics like
    `row_trace`. Phase 5B: `iteration_budget` (F2's SCP iterations per cycle, the session's default 30) is a variant
    passed to every run (--iteration-budget; 0: the time cap only, review plan item 2) and needs a `tag`. Perception plan Task 1: `perception` "perceived"
    (--perception perceived: unknown obstacles and movers reach the planners through the lidar only; needs `lidar`, takes
    no recorded bag), `stop_check` (--stop-check) and `scan_decimation` (--scan-decimation N: every N-th scan into the
    log) go to every run; a cell's `map_error` (a list of {box, dx, dy}) moves the plant's copy of a known scenario box
    (--map-error BOX:DX,DY each). Task 9: `movers_no_yield` (--movers-no-yield, the stress case: movers walk on whatever
    the robot does). These conditions are told apart by the output directory, not by a tag. Passage approach:
    `route_approach` (a repository-relative settings file, --route-approach) goes to every lattice run and needs a `tag`."""
    if perception not in ("given", "perceived"):
        raise ValueError(f"perception {perception!r}: given|perceived")
    if perception == "perceived" and not lidar:
        raise ValueError("the perceived condition needs the lidar (--lidar)")
    if scan_decimation is not None and (isinstance(scan_decimation, bool) or not isinstance(scan_decimation, int)
                                        or scan_decimation < 1):
        raise ValueError(f"scan_decimation {scan_decimation!r}: a positive integer")
    if cells_only:
        unknown = sorted(set(cells_only) - {c["cell"] for c in cells})
        if unknown:
            raise ValueError(f"cells not in the corpus: {', '.join(unknown)}")
        cells = [c for c in cells if c["cell"] in cells_only]
    seed_values = list(seed_list) if seed_list else list(range(1, seeds + 1))
    if routes not in ("recorded", "lattice"):
        raise ValueError(f"routes {routes!r}: recorded|lattice")
    if tag and "-" in tag:
        raise ValueError(f"tag {tag!r}: no hyphen (run names are <cell>-<kind>-<mode>-<tag>-s<seed>; use _ )")
    if b5_config:
        if not tag:
            raise ValueError("a --b5-config variant needs a --tag: its runs would take the baseline runs' names")
        b5_config = repository_relative(b5_config)
    if medium_config:
        if not tag:
            raise ValueError("a --medium-config variant needs a --tag: its runs would take the baseline runs' names")
        medium_config = repository_relative(medium_config)
    if route_approach:
        if routes != "lattice":
            raise ValueError("--route-approach plans lattice routes: use --routes lattice")
        if not tag:
            raise ValueError("a --route-approach variant needs a --tag: its runs would take the baseline runs' names")
        route_approach = repository_relative(route_approach)
    if iteration_budget is not None:
        if isinstance(iteration_budget, bool) or not isinstance(iteration_budget, int) or iteration_budget < 0:
            raise ValueError(f"iteration_budget {iteration_budget!r}: an integer of at least 0 (0: the time cap only)")
        if not tag:
            raise ValueError("an --iteration-budget variant needs a --tag: its runs would take the baseline runs' names")
    if tracking_adaptation is not None and tracking_adaptation not in ("on", "off", "gain"):
        raise ValueError(f"tracking_adaptation {tracking_adaptation!r}: on|off|gain (gain: the turn gain alone)")
    if tracking_model == "none" and tracking_adaptation in ("on", "gain"):
        raise ValueError("tracking_model none is the unicycle: it takes no tracking_adaptation on|gain (final review C2)")
    if ((tracking_model and tracking_model != "none") or tracking_adaptation) and not tag:  # none: the old default
        raise ValueError("a --tracking-model or --tracking-adaptation variant needs a --tag")
    if tracking_model and tracking_model != "none":
        tracking_model = repository_relative(tracking_model)
    if not kinds or not set(kinds) <= {"f2", "b5"}:
        raise ValueError(f"kinds {', '.join(kinds)}: f2, b5 or both (the four-joint mask is f2 with --medium-config)")
    if worker_policy and "b5" in kinds:
        raise ValueError("the worker policy is the medium layer's (a b5 run would record it and run without it): --kinds f2")
    runs = []
    for cell in cells:
        for kind in kinds:
            for seed in seed_values:
                args = ["--scenario", cell["scenario"], "--mode", mode, "--seed", str(seed)]
                if cell["cell"] != cell["scenario"]:
                    args += ["--cell", cell["cell"]]  # the summary names the corpus cell
                if routes == "lattice":
                    args += ["--routes", "lattice"]
                    if cell.get("goals"):
                        args += ["--goals", str(repository_relative(cell["goals"]))]
                    if route_approach:
                        args += ["--route-approach", str(route_approach)]
                elif cell.get("bag"):
                    if perception == "perceived":
                        raise ValueError(f"cell {cell['cell']}: the perceived condition takes no recorded route (a bag)")
                    args += ["--bag", cell["bag"]]
                if kind == "b5":
                    args.append("--b5-only")
                if lidar:
                    args.append("--lidar")
                if timeout_s:
                    args += ["--timeout-s", str(timeout_s)]
                if profile:
                    args += ["--profile", str(profile)]  # repository-relative: the runs start in the repository root
                if b5_config:
                    args += ["--b5-config", str(b5_config)]  # repository-relative, as the profile
                if start_nudge:
                    args += ["--start-nudge", repr(float(start_nudge))]
                if diagnostics:
                    args.append("--diagnostics")
                if row_trace_all:
                    args.append("--row-trace-all")
                elif row_trace:
                    args.append("--row-trace")
                if prediction:
                    args.append("--prediction")
                if seed_detail:
                    args.append("--seed-detail")
                if medium_config:
                    args += ["--medium-config", str(medium_config)]
                if iteration_budget is not None:
                    args += ["--iteration-budget", str(iteration_budget)]
                if tracking_model:
                    args += ["--tracking-model", str(tracking_model)]
                if tracking_adaptation:
                    args += ["--tracking-adaptation", tracking_adaptation]
                if profile_timing:
                    args.append("--profile-timing")  # E2 Task 9 (T7): wall times in the summary
                if perception == "perceived":
                    args += ["--perception", "perceived"]
                if scan_decimation is not None:
                    args += ["--scan-decimation", str(scan_decimation)]
                if stop_check:
                    args.append("--stop-check")
                if movers_no_yield:
                    args.append("--movers-no-yield")
                if worker_policy is not None:  # phase 5C: the worker policy on or off; None: the medium config's
                    args.append("--worker-policy" if worker_policy else "--no-worker-policy")
                for offset in cell.get("map_error", []):
                    args += ["--map-error", f"{offset['box']}:{float(offset['dx'])},{float(offset['dy'])}"]
                name = (f"{cell['cell']}-{kind}-{mode}" + ("-lattice" if routes == "lattice" else "") + (f"-{tag}" if tag else "")
                        + f"-s{seed}" + ("-n" if start_nudge else ""))
                runs.append({"name": name, "cell": cell["cell"], "kind": kind, "seed": seed, "variant": tag or "",
                             "args": args, "twin": bool(start_nudge), "b5_config": b5_config or None,
                             "tracking_model": tracking_model if tracking_model and tracking_model != "none" else None})
    return runs


def host_path(path):
    """A path a run recorded (relative to the repository root, or absolute in the container's or the host's view) on
    this side."""
    if path.startswith(WORKSPACE + "/"):
        return ROOT / path[len(WORKSPACE) + 1:]
    return Path(path) if Path(path).is_absolute() else ROOT / path


def repository_relative(path):
    """A path under the repository as the runs see it from the repository root (host and container alike); ValueError
    for one outside it, which the container does not mount."""
    path = Path(path)
    if not path.is_absolute():
        return path.as_posix()
    try:
        return path.resolve().relative_to(ROOT.resolve()).as_posix()
    except ValueError:
        raise ValueError(f"{path} is outside the repository, which is all the container mounts") from None


INSTALL = WORKSPACE + "/ros2_ws/install/"  # a Docker named volume: the host cannot read it
INSTALLED_B5_CONFIG = INSTALL + "mobile_manipulator_mpc/share/mobile_manipulator_mpc/config/wholebody_mpc.yaml"
INSTALLED_TRACKING_MODEL = INSTALL + "mobile_manipulator_mpc/share/mobile_manipulator_mpc/config/tracking_model_mujoco.yaml"


def routing_fingerprint(container=CONTAINER, approach=None):
    """The routing inputs' fingerprint of the installed plant_campaign, as its lattice runs record it (their summary's
    `routing`): the binary resolves its own map, primitives, configs and URDF (Task 9 review I5, I6). With `approach`,
    the fingerprint of runs with that --route-approach file (repository-relative). {} when it fails."""
    inner = f"{WORKSPACE}/{BINARY} --print-routing-fingerprint" + (f" --route-approach {shlex.quote(str(approach))}" if approach else "")
    if not container or ROOT.as_posix() == WORKSPACE:
        out = subprocess.run(["bash", "-lc", f"cd {WORKSPACE} && source ros2_ws/install/setup.bash && {inner}"],
                             capture_output=True, text=True)
    else:
        out = subprocess.run(["docker", "exec", container, "bash", "-lc",
                              f"cd {WORKSPACE} && source ros2_ws/install/setup.bash && {inner}"], capture_output=True, text=True)
    try:
        return json.loads(out.stdout.strip().splitlines()[-1]) if out.returncode == 0 and out.stdout.strip() else {}
    except ValueError:
        return {}


def installed_sha256(path, container=CONTAINER):
    """SHA-256 of a file in the container's install tree ("" when absent): sha256sum through docker exec (the host
    cannot read the named volume), or directly with container None (inside the container)."""
    if not container or ROOT.as_posix() == WORKSPACE:  # inside the container: the volume is mounted here
        return file_sha256(host_path(path))
    out = subprocess.run(["docker", "exec", container, "sha256sum", path], capture_output=True, text=True)
    return out.stdout.split()[0] if out.returncode == 0 and out.stdout else ""


SCENARIOS = "ros2_ws/src/mobile_manipulator_navigation/config/scenarios_site_v2.yaml"
ROUTE_BAND_M = (0.02, 0.60)  # the route map's height band (routing_inputs.cpp rasterize)
_scenarios = {}


def box_z_range(obstacle):
    """The lowest and highest point of a scenario obstacle (m). Upright: its bottom and top; tilted (roll or pitch set;
    campaign revision): its centre -+ the box's vertical half extent, |R| size / 2 with R = Rz(yaw) Ry(pitch) Rx(roll)
    (routing_inputs.cpp in_route_band, known_world.cpp half_extent)."""
    bottom, height = obstacle.get("z", 0.0), obstacle["height"]
    roll, pitch = obstacle.get("roll", 0.0), obstacle.get("pitch", 0.0)
    if roll == 0.0 and pitch == 0.0:
        return bottom, bottom + height
    half = (abs(math.sin(pitch)) * obstacle["size_x"] + abs(math.cos(pitch) * math.sin(roll)) * obstacle["size_y"]
            + abs(math.cos(pitch) * math.cos(roll)) * height) / 2
    return bottom + height / 2 - half, bottom + height / 2 + half


def route_additions(scenario, perception="given"):
    """The names of the scenario obstacles a lattice run's route map takes (perception plan Task 1; the session's rule,
    restated for the resume check): the obstacles reaching into the route band, all of them when given, the known ones
    when perceived; sorted."""
    if "all" not in _scenarios:
        import yaml  # only lattice resumes need it
        _scenarios["all"] = yaml.safe_load((ROOT / SCENARIOS).read_text())["scenarios"]
    names = []
    for obstacle in _scenarios["all"][scenario].get("obstacles") or []:
        low, high = box_z_range(obstacle)
        if high < ROUTE_BAND_M[0] or low > ROUTE_BAND_M[1]:
            continue
        if perception == "perceived" and obstacle.get("known", True) is False:
            continue
        names.append(obstacle["name"])
    return sorted(names)


def pending(runs, out_dir, container=CONTAINER):
    """The runs not yet done under out_dir (a campaign restarted where it stopped): no summary.json, or one written for
    other arguments (another bag, profile, timeout, lidar...: the summary records the arguments it ran with), or for
    another B5 (final review C1): the config file it loaded (an explicit variant, or the installed wholebody_mpc.yaml)
    changed since, or an explicit --medium-config file changed (or the summary predates its hash), or its tracking model
    is not the one the arguments now select. Without --tracking-model that is a
    model (the config's, else the installed MuJoCo default since CP4; a pre-CP4 unicycle summary is stale), with the
    loaded file unchanged; with none, no model. Installed files are hashed in `container` (I1), once each. Spec 2 Task
    9: a lattice run is also stale when its goal script has other bytes than its summary records, or when the installed
    plant_campaign's routing fingerprint (`--print-routing-fingerprint`: the files it resolves, the URDF, the effective
    footprint and settings) differs from its summary's `routing` (review I5, I6). Perception Task 0-1 review I1: the
    summary's routing `known_additions` (the scenario's obstacles in the route map) is not part of that fingerprint: it
    depends on the scenario and the condition and is compared with route_additions() instead (a run from before those
    obstacles entered the route map is stale where the scenario has any)."""
    hashes = {}
    fingerprint = {}  # the installed binary's routing fingerprint by approach file, asked once each (lattice runs only)

    def sha(path):
        if path not in hashes:
            hashes[path] = installed_sha256(path, container) if path.startswith(INSTALL) else file_sha256(host_path(path))
        return hashes[path]

    def done(r):
        path = Path(out_dir) / r["name"] / "summary.json"
        try:
            summary = json.loads(path.read_text())
        except (OSError, ValueError):
            return False
        if summary.get("args") != r["args"]:
            return False
        if "plant_substep_contacts" not in summary:  # perception plan Task 6b: blind between the 50 Hz samples, redo it
            return False
        config = (ROOT / r["b5_config"]).as_posix() if r.get("b5_config") else INSTALLED_B5_CONFIG
        if summary.get("b5_config_sha256") != (file_sha256(config) if r.get("b5_config") else sha(config)):
            return False
        if "--routes" in r["args"] and r["args"][r["args"].index("--routes") + 1] == "lattice":
            # spec 2 Task 9: a lattice run planned from these bytes; a changed goal script or routing input is stale
            if "--goals" in r["args"]:
                script = ROOT / r["args"][r["args"].index("--goals") + 1]
                if summary.get("goal_script_sha256") != file_sha256(script):
                    return False
            # passage approach: its settings are in the fingerprint, as the binary reads the run's file now
            approach = r["args"][r["args"].index("--route-approach") + 1] if "--route-approach" in r["args"] else None
            if approach not in fingerprint:
                fingerprint[approach] = routing_fingerprint(container, approach) if approach else routing_fingerprint(container)
            installed = {k: v for k, v in fingerprint[approach].items() if k != "known_additions"}
            recorded = dict(summary.get("routing") or {})
            additions = recorded.pop("known_additions", [])
            if not installed or recorded != installed:
                return False
            scenario = r["args"][r["args"].index("--scenario") + 1]
            perception = r["args"][r["args"].index("--perception") + 1] if "--perception" in r["args"] else "given"
            if sorted(a["name"] for a in additions) != route_additions(scenario, perception):
                return False
        if "--medium-config" in r["args"]:  # an explicit medium variant: the bytes the run used (E3 final review I2)
            medium = ROOT / r["args"][r["args"].index("--medium-config") + 1]
            if summary.get("medium_config_sha256") != file_sha256(medium):
                return False
        # the model is the one the run loaded, as the C++ loader resolved it (the summary's path; closure R2)
        model = summary.get("tracking_model")
        selected = r["args"][r["args"].index("--tracking-model") + 1] if "--tracking-model" in r["args"] else None
        if selected == "none":
            return not model
        return bool(model) and summary.get("tracking_model_sha256") == sha(model)
    return [r for r in runs if not done(r)]


def file_sha256(path):
    """SHA-256 of a file's bytes, lowercase hex ("" when it cannot be read), as the runs' summaries record it."""
    try:
        return hashlib.sha256(Path(path).read_bytes()).hexdigest()
    except OSError:
        return ""


def container_path(path):
    """A repository path (relative, or absolute under the repository) as the container sees it."""
    path = Path(path)
    if path.is_absolute():
        try:
            path = path.resolve().relative_to(ROOT)
        except ValueError:
            raise ValueError(f"{path} is outside the repository, which is all the container mounts") from None
    return f"{WORKSPACE}/{path.as_posix()}"


def check_pin(pin):
    """A CPU list as taskset takes it ("2-7", "2,4,6"); ValueError otherwise (it goes into a shell line)."""
    if not isinstance(pin, str) or not re.fullmatch(r"[0-9]+([-,][0-9]+)*", pin):
        raise ValueError(f"pin {pin!r}: a CPU list such as 2-7 or 2,4,6")
    return pin


# Exit codes of a run that was stopped from outside (Ctrl-C's SIGINT, a kill, the container's out-of-memory killer):
# such a run is not a result and is run again; any other exit without a summary is a dead run (--keep-dead).
INTERRUPTED = {0, 130, 137, 143, -2, -9, -15}


def dead(run_dir):
    """Whether a run directory holds a dead run: no summary, an exit code on record that is no interrupt, and the
    run's log (the binary opens it when the session starts). Without the log the binary never ran the scenario (docker
    exec on a stopped container exits 1): no run, and it is run again."""
    run_dir = Path(run_dir)
    if (run_dir / "summary.json").is_file() or not (run_dir / "run.mmlog").is_file():
        return False
    try:
        return json.loads((run_dir / "exit.json").read_text())["code"] not in INTERRUPTED
    except (OSError, ValueError, KeyError):
        return False


class ContainerGone(RuntimeError):
    """The container the runs go through does not run: the queue stopped, and the runs it did not make are no runs."""


def container_runs(container):
    result = subprocess.run(["docker", "inspect", "-f", "{{.State.Running}}", container], capture_output=True, text=True)
    return result.returncode == 0 and result.stdout.strip() == "true"


def command(run, out_dir, container=CONTAINER, pin=None):
    """The command for one run: through docker exec from the host, or the binary itself inside the container. Phase 6:
    `pin` (a CPU list as taskset takes it, "2-7" or "2,4,6") runs the binary under `taskset -c`, where it runs."""
    taskset = ["taskset", "-c", check_pin(pin)] if pin else []
    if not container:
        return taskset + [str(ROOT / BINARY)] + run["args"] + ["--out", str(out_dir)]
    inner = shlex.join(taskset + [f"{WORKSPACE}/{BINARY}"] + run["args"] + ["--out", container_path(out_dir)])
    return ["docker", "exec", container, "bash", "-lc", f"cd {WORKSPACE} && source ros2_ws/install/setup.bash && {inner}"]


def stop_command(out_dir, container=CONTAINER):
    """Stops this campaign's runs in the container (an interrupted host leaves them running otherwise: docker exec does
    not forward the interrupt), and only those: their --out lies under out_dir."""
    return ["docker", "exec", container, "pkill", "-INT", "-f", f"[p]lant_campaign .*--out {container_path(out_dir)}/"]


def contact(summary):
    """A robot contact at a 50 Hz sample (`plant_contacts`) or at any physics substep between them
    (`plant_substep_contacts`, perception plan Task 6b); summaries written before the substep count have the samples only."""
    return (summary.get("plant_contacts") or 0) > 0 or (summary.get("plant_substep_contacts") or 0) > 0


def succeeded(record):
    """A run's success: a scripted lattice run's is its script's (`script_success`, Task 8 review I4: every goal reached
    or superseded and the last reached); otherwise the summary's `reached`."""
    return bool(record["script_success"]) if "script_success" in record else bool(record["reached"])


def routes_of(record):
    """A run's route condition (spec 2 Task 13): "lattice" (planned in the session) or "recorded" (a bag's Nav2 routes;
    summaries from before Task 8 carry no `routes`)."""
    return record.get("routes", "recorded")


def table(records):
    lines = ["| Cell | Kind | Routes | Seed | Profile | Reached | Time (s) | Min clearance (m) | Plant min clearance (m) | "
             "Contacts | Following | RTF |", "|---|---|---|---:|---|---|---:|---:|---:|---:|---:|---:|"]
    fmt = lambda x: "-" if x is None else f"{x:.3f}"
    for r in records:
        following = r.get("following_cycles", 0) / max(r.get("b5_cycles", 1), 1)
        lines.append(f"| {r['cell']} | {r.get('kind', '-')} | {routes_of(r)} | {r.get('seed', '-')} | {r.get('plant_profile', '-')} | "
                     f"{'yes' if succeeded(r) else 'no (' + ('script' if 'script_success' in r and r['reached'] else 'stalled' if r.get('stalled') else 'timeout' if r.get('timed_out') else r.get('end_status', '?')) + ')'} | {r['time_s']:.1f} | "
                     f"{fmt(r.get('min_clearance_m'))} | {fmt(r.get('plant_min_clearance_m'))} | {r.get('plant_contacts', '-')}/{r.get('plant_substep_contacts', '-')} | "
                     f"{following:.0%} | {r.get('real_time_factor', 0.0):.1f} |")
    return "\n".join(lines)


def ensemble_table(records):
    """Per cell, kind and route condition over the seeds: runs, goals reached (rate) and the time's median and spread.
    Generated and recorded routes are separate conditions (spec 2 Task 13), never pooled."""
    groups = {}
    for r in records:
        groups.setdefault((r["cell"], r.get("kind", "-"), routes_of(r)), []).append(r)
    lines = ["| Cell | Kind | Routes | Runs | Reached | Time median (s) | Time IQR (s) |", "|---|---|---|---:|---|---:|---:|"]
    for (cell, kind, routes), rs in sorted(groups.items()):
        n, ok = len(rs), sum(succeeded(r) for r in rs)
        times = sorted(r["time_s"] for r in rs if succeeded(r))
        median = f"{statistics.median(times):.1f}" if times else "-"
        iqr = f"{times[(3 * len(times)) // 4] - times[len(times) // 4]:.1f}" if len(times) >= 4 else "-"
        lines.append(f"| {cell} | {kind} | {routes} | {n} | {ok}/{n} ({100 * ok / n:.0f} %) | {median} | {iqr} |")
    return "\n".join(lines)


def run_all(runs, out_dir, jobs, container=CONTAINER, pin=None):
    """Runs `runs` `jobs` at a time into out_dir/<name>/ (repository-relative or absolute), each run's output in
    out_dir/<name>.log; the number of failed runs. Ctrl-C stops this campaign's runs in the container too, then
    re-raises; ContainerGone when a run failed and the container does not run (the queue stops: that run and the
    runs it did not make are no dead runs). Phase 6: `pin` as command() takes it; each run's directory gets load.json, the host's load average when
    the run started, the runs side by side and the pinning (what a timing table checks), and exit.json, the run's exit code (what
    --keep-dead reads)."""
    out = Path(out_dir)

    gone = threading.Event()

    def one(r):
        if gone.is_set():  # the container stopped under an earlier run: no directory, no exit code
            return None
        log = ROOT / out / f"{r['name']}.log"
        (ROOT / out / r["name"]).mkdir(parents=True, exist_ok=True)
        (ROOT / out / r["name"] / "load.json").write_text(json.dumps({
            "loadavg": list(os.getloadavg()), "jobs": jobs, "pin": pin,
            "time": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")}) + "\n")
        with open(log, "w") as f:
            code = subprocess.run(command(r, out / r["name"], container, pin), stdout=f, stderr=subprocess.STDOUT).returncode
        shown = log.relative_to(ROOT) if log.is_relative_to(ROOT) else log
        print(f"{r['name']}: {'ok' if code == 0 else f'exit {code} (see {shown})'}", flush=True)
        if code != 0 and container and not container_runs(container):
            gone.set()  # it ended with its container (or never started): no result, no exit code kept, run again
            return code
        (ROOT / out / r["name"] / "exit.json").write_text(json.dumps({"code": code}) + "\n")
        return code

    (ROOT / out).mkdir(parents=True, exist_ok=True)
    pool = ThreadPoolExecutor(max_workers=jobs)
    try:
        codes = list(pool.map(one, runs))
    except KeyboardInterrupt:
        pool.shutdown(wait=False, cancel_futures=True)
        if container:
            subprocess.run(stop_command(out, container), check=False)
        raise
    pool.shutdown()
    if gone.is_set():
        raise ContainerGone(f"the container {container} does not run: stopped after "
                            f"{sum(c is not None for c in codes)} of {len(runs)} runs; a rerun resumes")
    return sum(1 for c in codes if c != 0)


def runs_for(args):
    """The runs of a parsed `run` command line."""
    return runs_of(load_corpus(args.corpus), args.seeds, args.mode, tuple(args.kinds.split(",")), args.lidar, args.timeout_s,
                   args.profile, args.tag, args.b5_config, args.start_nudge,
                   seed_list=[int(v) for v in args.seed_list.split(",")] if args.seed_list else None,
                   cells_only=args.cells.split(",") if args.cells else None, diagnostics=args.diagnostics,
                   tracking_model=args.tracking_model, tracking_adaptation=args.tracking_adaptation,
                   profile_timing=args.profile_timing, row_trace=args.row_trace,
                   medium_config=args.medium_config, routes=args.routes, prediction=args.prediction,
                   seed_detail=args.seed_detail, iteration_budget=args.iteration_budget, perception=args.perception,
                   stop_check=args.stop_check, scan_decimation=args.scan_decimation, route_approach=args.route_approach,
                   row_trace_all=args.row_trace_all, movers_no_yield=args.movers_no_yield, worker_policy=args.worker_policy)


def run(args):
    out = Path(args.out)
    (ROOT / out).mkdir(parents=True, exist_ok=True)
    runs = runs_for(args)
    left = pending(runs, ROOT / out, args.container)
    kept = []
    if args.keep_dead:  # Phase 6: a run that died is a result (not reached), not run again until it passes
        kept = [r for r in left if dead(ROOT / out / r["name"])]
        left = [r for r in left if r not in kept]
    print(f"{len(runs)} runs, {len(runs) - len(left) - len(kept)} already done"
          + (f", {len(kept)} dead and kept ({', '.join(r['name'] for r in kept)})" if kept else ""), flush=True)
    try:
        failed = run_all(left, out, args.jobs, args.container, args.pin)
    except KeyboardInterrupt:
        print("interrupted: this campaign's runs stopped; a rerun resumes", flush=True)
        return 130
    except ContainerGone as error:
        print(error, file=sys.stderr, flush=True)
        return 3
    return 0 if failed == 0 else 1


def collect(out):
    return [json.loads(p.read_text()) for p in sorted((ROOT / out).glob("*/summary.json"))]


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="step", required=True)
    r = sub.add_parser("run")
    r.add_argument("--corpus", required=True)
    r.add_argument("--mode", choices=["ideal", "realistic"], required=True)
    r.add_argument("--seeds", type=int, default=1)
    r.add_argument("--jobs", type=int, default=4)
    r.add_argument("--kinds", default="f2,b5")
    r.add_argument("--lidar", action="store_true")
    r.add_argument("--timeout-s", type=float)
    r.add_argument("--container", default=CONTAINER)
    r.add_argument("--profile", help="a robot profile variant (repository-relative), passed to every run")
    r.add_argument("--tag", help="the variant's tag in the run names")
    r.add_argument("--b5-config", help="a B5 config variant (repository-relative wholebody_mpc.yaml copy), every run (E1)")
    r.add_argument("--start-nudge", type=float, help="rad added to every run's start yaw: twin runs (E1), names end -n")
    r.add_argument("--seed-list", help="comma-separated seeds in place of 1..--seeds (E2)")
    r.add_argument("--cells", help="comma-separated corpus cells to run, the others left out (E2)")
    r.add_argument("--diagnostics", action="store_true", help="record the gate and command diagnostics (E2)")
    r.add_argument("--medium-config", help="a medium planner config variant (repository-relative), every run (E3)")
    r.add_argument("--row-trace", action="store_true", help="record B5's row trace, rows/rows_x/rows_u (E3)")
    r.add_argument("--row-trace-all", action="store_true",
                   help="record that trace at every stage of B5's horizon (review-fixes mouth investigation)")
    r.add_argument("--prediction", action="store_true", help="record B5's solved plan, Prediction frames (medium diagnosis)")
    r.add_argument("--seed-detail", action="store_true", help="record the richer Plans seed rows (medium diagnosis)")
    r.add_argument("--route-approach", help="passage approach settings (a repository-relative JSON file), every lattice run")
    r.add_argument("--iteration-budget", type=int, help="F2's SCP iterations per cycle (default 30; 0: the time cap only), every run (5B)")
    r.add_argument("--tracking-model", help="B5's tracking model (repository-relative) or none, every run (E2)")
    r.add_argument("--tracking-adaptation", choices=["on", "off", "gain"],
                   help="B5's online correction, every run (E2; gain: the turn gain alone, Task 10c)")
    r.add_argument("--profile-timing", action="store_true", help="wall times (plant, scans, B5) in the summaries (E2)")
    r.add_argument("--routes", choices=["recorded", "lattice"], default="recorded",
                   help="lattice: plan the routes with the Smac Lattice port, no bags (spec 2 Task 8)")
    r.add_argument("--perception", choices=["given", "perceived"], default="given",
                   help="perceived: unknown obstacles and movers through the lidar only (needs --lidar; perception phase)")
    r.add_argument("--stop-check", action="store_true", help="the whole-body stop check on every command (perception phase)")
    r.add_argument("--scan-decimation", type=int, help="every N-th scan into the run log (perception phase)")
    r.add_argument("--worker-policy", dest="worker_policy", action="store_true", default=None,
                   help="the worker policy on (phase 5C: people first, 0.4 m); neither flag: as the medium config says")
    r.add_argument("--no-worker-policy", dest="worker_policy", action="store_false",
                   help="the worker policy off, whatever the medium config says (baselines)")
    r.add_argument("--movers-no-yield", action="store_true",
                   help="movers walk on whatever the robot does (perception Task 9's stress case)")
    r.add_argument("--pin", type=check_pin, help="the CPUs every run's binary is pinned to (taskset -c), e.g. 2-7 (Phase 6 timing runs)")
    r.add_argument("--keep-dead", action="store_true",
                   help="do not run again a run that ended without a summary and was not interrupted (Phase 6)")
    r.add_argument("--out", required=True)
    t = sub.add_parser("table")
    t.add_argument("--out", required=True)
    return ap


def main():
    args = build_parser().parse_args()
    if args.step == "run":
        return run(args)
    records = collect(args.out)
    print(table(records) + "\n\n" + ensemble_table(records))
    return 0


if __name__ == "__main__":
    sys.exit(main())
