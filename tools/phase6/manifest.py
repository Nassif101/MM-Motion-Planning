#!/usr/bin/env python3
"""Phase 6: a run set's manifest (design 5.1). Written into the run set's directory before its first run: the run set
(its cells, seeds and options), the tag, the commit, checksums of the corpus and the configurations, the build (the
image, the build type, the campaign binary), the host, the number of runs side by side and the pinning. A directory
holds one condition: `matches` names what differs between a directory's manifest and a run set about to run there.

    python3 tools/phase6/manifest.py host    # this host's facts, as a manifest records them"""
import datetime
import fcntl
import hashlib
import json
import os
import platform
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/plant"))
import plant_campaign  # noqa: E402

TAG = "pipeline-frozen-2026-12-11"
NAME = "manifest.json"
CORPUS = "docs/experiments/campaign-revision/corpus_final.json"
SHIPPED = {"medium": "ros2_ws/src/mobile_manipulator_medium/config/medium.yaml",
           "b5": "ros2_ws/src/mobile_manipulator_mpc/config/wholebody_mpc.yaml"}
# What must be equal for a run set to go on in a directory. The commit is recorded and not compared: the tools and the
# records change during the phase. The pipeline is held by the campaign binary's checksum and by the tree of
# ros2_ws/src at the commit, with no uncommitted change in it (the binary and the ROS stack read scenarios, models,
# profiles and maps from there at run time). The host: its CPU and its operating system (the reference host has two
# boots); for a timing run set its governor too.
COMPARED_BUILD = ("binary_sha256", "build_type", "source_tree", "source_dirty")
COMPARED_HOST = ("cpu", "machine", "os", "wsl")
SOURCES = "ros2_ws/src"


def _out(command, **kwargs):
    """A command's output, stripped; None when it fails or is not there."""
    try:
        done = subprocess.run(command, capture_output=True, text=True, timeout=30, **kwargs)
    except (OSError, subprocess.TimeoutExpired):
        return None
    return done.stdout.strip() if done.returncode == 0 and done.stdout.strip() else None


def _read(path):
    try:
        return Path(path).read_text().strip()
    except OSError:
        return None


def host_facts():
    """The host as the tables name it: CPU model, physical cores, threads, memory, operating system, kernel, machine,
    Docker's version, WSL's kernel release (null outside WSL), the governor, the energy preference and the boost
    switch (null where the host has none to read)."""
    system = platform.system()
    cpu = cores = memory = name = None
    if system == "Darwin":
        cpu = _out(["sysctl", "-n", "machdep.cpu.brand_string"])
        cores = int(_out(["sysctl", "-n", "hw.physicalcpu"]) or 0) or None
        memory = int(_out(["sysctl", "-n", "hw.memsize"]) or 0) / 2**30 or None
        name = f"macOS {platform.mac_ver()[0]}"
    else:
        info = _read("/proc/cpuinfo") or ""
        models = [line.split(":", 1)[1].strip() for line in info.splitlines() if line.startswith("model name")]
        cpu = models[0] if models else (platform.processor() or None)
        pairs, physical, core = set(), None, None
        for line in info.splitlines():  # distinct (physical id, core id) pairs: the physical cores
            if line.startswith("physical id"):
                physical = line.split(":", 1)[1].strip()
            elif line.startswith("core id"):
                core = line.split(":", 1)[1].strip()
                pairs.add((physical, core))
        cores = len(pairs) or None
        for line in (_read("/proc/meminfo") or "").splitlines():
            if line.startswith("MemTotal"):
                memory = int(line.split()[1]) / 2**20
        release = dict(line.split("=", 1) for line in (_read("/etc/os-release") or "").splitlines() if "=" in line)
        name = release.get("PRETTY_NAME", system).strip('"')
    threads = os.cpu_count() or 1
    kernel = platform.release()
    return {"cpu": cpu or platform.machine(), "cores": cores or threads, "threads": threads,
            "memory_gb": round(memory, 1) if memory else 0.0, "os": name, "kernel": kernel, "machine": platform.machine(),
            "docker": _out(["docker", "version", "--format", "{{.Server.Version}}"]),
            "wsl": kernel if "microsoft" in kernel.lower() else None,
            "governor": _read("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor"),
            "epp": _read("/sys/devices/system/cpu/cpu0/cpufreq/energy_performance_preference"),
            "boost": _read("/sys/devices/system/cpu/cpufreq/boost")}


def build_facts(container=None):
    """The commit, whether the tree has changes, the container's image, the build type and compiler flags, the
    campaign binary's checksum (null where Docker or the build is not reachable), the tree of ros2_ws/src at the
    commit and whether it has uncommitted changes."""
    container = plant_campaign.CONTAINER if container is None else container
    inside = not container or ROOT.as_posix() == plant_campaign.WORKSPACE

    def in_container(command):
        return _out(["bash", "-lc", command]) if inside else _out(["docker", "exec", container, "bash", "-lc", command])

    cache = f"{plant_campaign.WORKSPACE}/ros2_ws/build/mobile_manipulator_campaign/CMakeCache.txt"
    build_type = in_container(f"grep -m1 '^CMAKE_BUILD_TYPE' {cache} | cut -d= -f2")
    flags = in_container(f"grep -E '^CMAKE_CXX_FLAGS(_RELWITHDEBINFO|_RELEASE)?:' {cache} | tr '\\n' ';'")
    binary = in_container(f"sha256sum {plant_campaign.WORKSPACE}/{plant_campaign.BINARY} | cut -d' ' -f1")
    return {"commit": _out(["git", "-C", str(ROOT), "rev-parse", "HEAD"]),
            "dirty": bool(_out(["git", "-C", str(ROOT), "status", "--porcelain", "--untracked-files=no"])),
            "image": None if inside else _out(["docker", "inspect", "--format", "{{.Image}}", container]),
            "build_type": build_type, "cxx_flags": flags, "binary_sha256": binary,
            "source_tree": _out(["git", "-C", str(ROOT), "rev-parse", f"HEAD:{SOURCES}"]),
            "source_dirty": bool(_out(["git", "-C", str(ROOT), "status", "--porcelain", "--", SOURCES]))}


def _sha256(path):
    return hashlib.sha256((ROOT / path).read_bytes()).hexdigest()


def checksums(run_set):
    """SHA-256 of the corpus, the shipped configurations and the run set's own."""
    out = {"corpus": _sha256(CORPUS), **{name: _sha256(path) for name, path in SHIPPED.items()}}
    for key in ("medium_config", "b5_config"):
        if run_set.get(key):
            out[key] = _sha256(run_set[key])
    return out


def _current(run_set, container=None):
    return {"run_set": run_set, "tag": TAG, "sha256": checksums(run_set), "build": build_facts(container), "host": host_facts()}


def matches(run_dir, run_set, container=None, jobs=None, pinning=None):
    """What differs between the directory's manifest and this run set here and now (dotted fields, in a fixed order);
    empty: the same run set, and its runs may go on. ["manifest.json"] for a directory without one. A timing run set
    must also keep its pinning, its one run at a time and the host's governor; a baseline run set its number of
    stacks (`jobs`)."""
    path = Path(run_dir) / NAME
    if not path.is_file():
        return [NAME]
    kept, now = json.loads(path.read_text()), _current(run_set, container)
    out = [f"run_set.{key}" for key in run_set if kept["run_set"].get(key) != run_set[key]]
    out += [f"run_set.{key}" for key in kept["run_set"] if key not in run_set]
    if kept["tag"] != now["tag"]:
        out.append("tag")
    out += [f"sha256.{key}" for key in sorted(set(kept["sha256"]) | set(now["sha256"]))
            if kept["sha256"].get(key) != now["sha256"].get(key)]
    out += [f"build.{key}" for key in COMPARED_BUILD if kept["build"].get(key) != now["build"].get(key)]
    timing = bool(run_set.get("timing"))
    out += [f"host.{key}" for key in COMPARED_HOST + (("governor",) if timing else ())
            if kept["host"].get(key) != now["host"].get(key)]
    if (timing or run_set.get("condition") == "ros") and kept.get("jobs") != jobs:
        out.append("jobs")
    if timing and kept.get("pinning") != pinning:
        out.append("pinning")
    return out


def write(run_dir, run_set, jobs, pinning, container=None):
    """Writes the directory's manifest. A directory that has one keeps it (the run set goes on); ValueError naming the
    fields when it is another run set's, when the directory holds files and no manifest, or when the campaign binary
    cannot be read (a manifest without it would refuse every later resume)."""
    run_dir = Path(run_dir)
    if (run_dir / NAME).is_file():
        differing = matches(run_dir, run_set, container, jobs, pinning)
        if "build.binary_sha256" in differing and not build_facts(container).get("binary_sha256"):
            raise ValueError(f"{run_dir}: the campaign binary cannot be read (is the container up and the workspace "
                             "built?): the run set cannot go on")
        if differing:
            raise ValueError(f"{run_dir}: holds another run set ({', '.join(differing)}): one condition per directory")
        return
    if run_dir.is_dir() and any(run_dir.iterdir()):
        raise ValueError(f"{run_dir}: holds files and no {NAME}: not a run set's directory (one condition per directory)")
    record = dict(_current(run_set, container), jobs=jobs, pinning=pinning,
                  date=datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"))
    if not record["build"].get("binary_sha256"):
        raise ValueError("the campaign binary cannot be read (is the container up and the workspace built?): no manifest")
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / NAME).write_text(json.dumps(record, indent=1) + "\n")


def read(run_dir):
    return json.loads((Path(run_dir) / NAME).read_text())


HOST_LOCK = ROOT / "experiment_runs" / ".host.lock"


def host_lock(exclusive):
    """The host's lock over the runners, held until the returned file is closed (a `with` does it). A timing run set
    and the baselines take the host alone (`exclusive`): a timing table needs a quiet machine, and the number of
    stacks side by side is qualified without in-process runs beside them. The other in-process run sets share it:
    their results do not depend on the load. OSError when another runner's lock stands against it."""
    HOST_LOCK.parent.mkdir(parents=True, exist_ok=True)
    lock = open(HOST_LOCK, "a")
    try:
        fcntl.flock(lock, (fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH) | fcntl.LOCK_NB)
    except OSError:
        lock.close()
        raise
    return lock


if __name__ == "__main__":
    if sys.argv[1:] == ["host"]:
        print(json.dumps(host_facts(), indent=1))
    else:
        sys.exit(__doc__)
