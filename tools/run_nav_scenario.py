#!/usr/bin/env python3
"""Run deterministic navigation scenarios against the live Unity/ROS simulation.

Host-side orchestrator (Unity CLI + the Dev Container). For each scenario it:

 1. optionally starts a new simulation epoch (stop ROS arm/Nav2 nodes, restart the
    ROS-TCP endpoint, restart Play, restart arm control) as ADR 0001 requires after a
    clock reset;
 2. stops the running Nav2 stack so no costmap survives the teleport;
 3. checks the start footprint is free in the static map, then teleports the stopped
    robot with `scenario_place` in the qualified pose the arm holds (restored with MoveIt
    first if a mission left the arm in an unqualified IK configuration);
 4. moves the arm to the scenario pose through home with the qualified 8 s transitions and
    places the scenario's unmapped obstacles and movers (removed again after the run;
    mover progress and waiting time go into the summary; a mover's dwell_s, phase 5C, is the
    MuJoCo plant's only: Unity's movers do not pause, so it is ignored here);
 5. checks /cmd_vel ownership (ADR 0006) and relaunches Nav2 (global planning for
    compute_path, the full navigation stack with the selected --controller for
    navigate_to_pose) with the scenario's footprint profile;
 6. records a rosbag, runs the scenario task, and writes a run summary. After a
    navigate_to_pose task it confirms the base has stopped and adds the controller
    server's loop-rate warnings and errors from the launch log.

A mission scenario (B3) also starts manipulation.launch.py after the teleport (MoveIt with
the scenario's obstacles, ReconfigurePanel starting from the scenario's footprint profile),
runs mission_scenario_task, records the arm in Unity for the physical checks
(arm.csv.gz, judged by tools/analyze_arm_qualification.py), and stops MoveIt afterwards.

B5 (--controller wholebody, Phase 4) runs the whole-body MPC as Nav2's FollowPath server
(navigation.launch.py controller:=wholebody scenario:=<name> references:=<--references>). A mission
scenario is then driven as one navigate_to_pose task from its start to its goal (no MoveIt, no
mission steps) with Unity's arm recorder; --references scripted gives the MPC the scenario's
scripted panel references (the control row, run directory suffix -ref). After the run the MPC's
timing summary (with "arm_trace": the measured joints, the panel's roll, pitch and yaw in
base_footprint and the tightness at 5 Hz; tools/arm_trace.py summarizes it, and the runner prints that
summary) is collected into summary.json as "mpc" and clearance_3d scores the minimum 3D
distance between the robot primitives and the known boxes over the recorded bag
("clearance_3d_m", with the link and obstacle at the minimum).

--arm-pose NAME starts a scenario in another qualified arm pose with the footprint profile of that
name (B5 drives overhead_course_nav, the B1/B2 vertical-carry drive, from home); B3/B4 missions keep
their own starting pose.

--slowdown-zone true|false (any controller; --no-slowdown-zone = false) sets navigation.launch.py's
slowdown_zone; unset keeps the launch default, on for B1-B4 (every recorded baseline) and off for B5 since
Phase 4B-A. The stop zone and FootprintApproach stay either way. A departure from the default adds a run
directory suffix: -noslow for B1-B4 without the zone, -slow for B5 with it (the slowdown ablation).

B5 options that override wholebody_mpc.yaml (each adds a run directory suffix when given and is
recorded in summary.json as "mpc_overrides"; the node records the values it used in "mpc"
"options"): --posture-mode blend|comfort_only|none (-posture<mode>), --comfort-pose home|carry
(-comfort<pose>; the default is carry since 2026-10-13), --clearance-weight W (-clear<W>; 0 is off),
--no-slack-gate (-nogate; the MPC executes every plan, also one that pushes into an obstacle; the
default slack gate holds instead). The runner prints the MPC's holding cycles and holds. On the 2026-10-13
code --comfort-pose home --no-slack-gate (with --mpc-rate-hz 50) reproduced the recorded B5; Phase 4B-A
changed defaults without a switch, so the recorded B5 is now reproduced from the tag baselines-2026-10-13
(running-the-stack.md gives the closest approximation on the frozen B5).

The scenario's site (scenario_spec "site", "scene", "disturbances") selects the Unity scene (a new Play epoch when the
active scene differs), the site:= launch argument of every launch and the summary's site keys; --plan-only plans a
navigate or mission scenario instead of driving it (run directory suffix -plan).

Output goes to experiment_runs/<UTC time>-<scenario>[-<controller>][-ref]/ (git-ignored).
Simulation only.
"""
import argparse
import collections
import datetime
import gzip
import json
import math
import os
import platform
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import arm_trace
import plant_stack
from analyze_arm_qualification import analyze as analyze_arm

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = "/workspaces/mm-motion-planning"
QUALIFIED_POSES = {
    "home": [0.0] * 6,
    "vertical_carry": [math.pi / 2, 0, 0, 0, math.pi / 2, 0],
    "carry": [0.0, 0.968, -1.735, 0.0, 0.767, 0.0],
    "vertical_carry_right": [-math.pi / 2, 0, 0, 0, math.pi / 2, 0],  # Phase 4B-A (B5's right swing)
    "fold": [0.0, 1.236, -2.156, 0.0, 0.920, 0.0],  # Phase 5A (the medium layer's lowered seed)
    "fold_back": [0.0, -0.883, 2.155, 0.0, -1.272, 0.0],  # Phase 5A (backward fold, panel top 1.18 m)
}
# Qualified poses that have a footprint profile of their name (footprint_profiles.yaml), so --arm-pose can start
# in them; vertical_carry_right, fold and fold_back have none (B5 and the medium layer reach them themselves).
FOOTPRINT_POSES = ("home", "vertical_carry", "carry")
NAV_PROCESSES = ["[g]lobal_planning.launch", "[n]avigation.launch", "[p]lanner_server",
                 "[m]ap_server", "[c]ontroller_server", "[b]ehavior_server", "[v]elocity_smoother",
                 "[c]ollision_monitor", "[b]t_navigator", "[l]ivox_robot_filter",
                 "[l]ifecycle_manager_global_planning", "[l]ifecycle_manager_navigation",
                 "[n]av_telemetry", "[d]ynamic_footprint_node", "[w]holebody_mpc_node"]
BAG_TOPICS = ["/clock", "/tf", "/tf_static", "/joint_states", "/odom", "/cmd_vel", "/plan",
              "/cmd_vel_nav", "/cmd_vel_smoothed", "/collision_monitor_state",
              "/local_costmap/costmap", "/local_costmap/published_footprint",
              "/global_costmap/costmap", "/global_costmap/published_footprint", "/map",
              "/scenario/movers"]
LAUNCH = {"compute_path": ("global_planning.launch.py", "planner_server"),
          "navigate_to_pose": ("navigation.launch.py", "bt_navigator"),
          "mission": ("navigation.launch.py", "bt_navigator")}
MANAGERS = {"compute_path": ["lifecycle_manager_global_planning"],
            "navigate_to_pose": ["lifecycle_manager_global_planning", "lifecycle_manager_navigation"],
            "mission": ["lifecycle_manager_global_planning", "lifecycle_manager_navigation"]}
# B5 streams the arm in every run: the JTC state (tracking error) and the streamed trajectories.
# /scenario/movers: what the MPC saw of the movers, for the replay bench (Phase 4B-B).
WHOLEBODY_BAG_TOPICS = ["/wholebody_mpc/cycle", "/wholebody_mpc/plan",
                        "/arm_controller/controller_state", "/arm_controller/joint_trajectory", "/scenario/movers",
                        "/wholebody_mpc/route"]
DEFAULT_MPC_RATE_HZ = 50.0  # B5's rate since the Phase 4B-B re-freeze (20 Hz before); every B5 run names its rate
MPC_STATS = "/tmp/mm_mpc_stats.json"  # written by wholebody_mpc_node when navigation.launch.py stops
MOVEIT_PROCESSES = ["[m]anipulation.launch", "[m]ove_group", "[r]econfigure_panel_server",
                    "[p]lanning_scene_loader"]
MISSION_BAG_TOPICS = ["/planning_scene", "/trajectory_execution_event", "/arm_controller/controller_state",
                      "/reconfigure_panel/_action/status"]
ARM_PROCESSES = ["[a]rm_control.launch", "[r]os2_control_node", "[c]ontrol_description",
                 "[c]ontroller_manager/spawner"]
CONTROLLERS = ("rpp", "dwb", "mppi", "wholebody")
LOOP_MISS = re.compile(r"Control loop missed its desired rate of [\d.]+ ?Hz\. "
                       r"Current loop rate is ([\d.]+) ?Hz")


DEFAULT_SITE = "construction_site"


def effective_slowdown(value, wholebody):
    """Whether the collision monitor's slowdown zone is on: the option, else the launch default (off for B5)."""
    return (not wholebody) if value is None else value


def slowdown_launch_argument(value):
    """navigation.launch.py's slowdown_zone argument for the option (nothing: the launch default)."""
    return "" if value is None else f" slowdown_zone:={'true' if value else 'false'}"


def slowdown_suffix(value, wholebody):
    """The run directory suffix of a departure from the default slowdown zone."""
    if value is None or value == effective_slowdown(None, wholebody):
        return ""
    return "-slow" if value else "-noslow"
PLAN_ONLY_PLANNERS = ["GridBased", "Lattice"]


class Runner:
    def __init__(self, container):
        self.container = container
        self.site = DEFAULT_SITE  # passed as site:= to every ros2 launch of the navigation and manipulation stacks
        self.domain = None  # --domain: ROS_DOMAIN_ID for every container command (spec 3: stacks side by side later)

    def unity(self, command, *parameters, timeout=60):
        for attempt in range(10):
            result = subprocess.run(["unity", "command", command, *parameters, "--format", "json"],
                                    text=True, capture_output=True, timeout=timeout)
            # The Pipeline server is briefly unreachable while the Editor enters Play.
            if "No Unity Editor instances found" not in result.stdout or attempt == 9:
                break
            time.sleep(3)
        if result.returncode:
            raise RuntimeError(f"unity {command} failed: {result.stdout}{result.stderr}")
        envelope = json.loads(result.stdout)
        if not envelope["success"]:
            raise RuntimeError(result.stdout)
        return envelope["data"]["result"]

    def ros(self, script, timeout=120, check=True):
        """Run a bash snippet in the container with the workspace sourced."""
        result = subprocess.run(
            ["docker", "exec", self.container, "bash", "-c",
             (f"export ROS_DOMAIN_ID={self.domain} && " if self.domain is not None else "")
             + 'source "$ROS_WS/install/setup.bash" && ' + script],
            text=True, capture_output=True, timeout=timeout)
        if check and result.returncode:
            raise RuntimeError(f"container command failed ({result.returncode}):\n{script}\n"
                               f"{result.stdout}\n{result.stderr}")
        return result

    def start(self, name, command):
        """Start a background process group in the container, recorded in /tmp/mm_<name>.pid."""
        self.ros(f"setsid nohup {command} > /tmp/mm_{name}.log 2>&1 & echo $! > /tmp/mm_{name}.pid")

    def stop(self, name, patterns):
        """Stop a recorded process group and any other matching process; fail if one survives.

        Patterns use the '[x]yz' form so they never match the shell running them.
        """
        self.ros(f'if [ -f /tmp/mm_{name}.pid ]; then kill -INT -- -$(cat /tmp/mm_{name}.pid) '
                 f'2>/dev/null; rm -f /tmp/mm_{name}.pid; fi', check=False)
        regex = "|".join(patterns)
        for attempt in range(40):
            alive = self.ros(f"ps -eo args | grep -E '{regex}' || true").stdout.strip()
            if not alive:
                return
            if attempt in (5, 20):  # processes started outside this runner, or stuck on SIGINT
                signal = "INT" if attempt == 5 else "TERM"
                self.ros(f"pkill -{signal} -f '{regex}' || true", check=False)
            time.sleep(1)
        raise RuntimeError(f"{name} processes still running; stop them before retrying:\n{alive}")

    def start_launch(self, name, package, launch_file, arguments=""):
        """Start `ros2 launch <package> <launch_file> <arguments>` for the current site (site:=)."""
        self.start(name, f"ros2 launch {package} {launch_file}" + (f" {arguments.strip()}" if arguments.strip() else "")
                   + f" site:={self.site}")

    def playing(self):
        try:
            return self.unity("arm_test_snapshot")["playing"]
        except RuntimeError as error:
            if "Enter Play" in str(error):
                return False
            raise

    def wait_for_hold(self, seconds=60):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            snapshot = self.unity("arm_test_snapshot")
            if snapshot["state"] == "HOLD" and 0 <= snapshot["age"] < 0.5:
                return snapshot
            time.sleep(1)
        raise RuntimeError("Arm did not reach fresh controlled HOLD: " + json.dumps(
            {key: snapshot[key] for key in ("state", "age", "accepted", "rejected")}))

    def restart_arm_control(self):
        """Restart arm control in the same Play epoch (no clock reset, so ADR 0001 allows it)."""
        self.stop("arm", ARM_PROCESSES)
        self.start("arm", "ros2 launch mobile_manipulator_control arm_control.launch.py")
        return self.wait_for_hold()

    def controller_log(self):
        """Loop-rate misses and errors the controller server logged since the last launch."""
        lines = [line for line in self.ros("cat /tmp/mm_nav.log 2>/dev/null || true").stdout.splitlines()
                 if line.startswith("[controller_server")]
        rates = [float(match.group(1)) for line in lines if (match := LOOP_MISS.search(line))]
        errors = collections.Counter(line.split("]: ", 1)[-1][:120] for line in lines if "[ERROR]" in line)
        return {"loop_rate_misses": len(rates),
                "lowest_loop_rate_hz": round(min(rates), 2) if rates else None,
                "errors": sum(errors.values()),
                "top_errors": [{"count": n, "message": text} for text, n in errors.most_common(5)]}

    def wait_until_stopped(self, seconds=10):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if self.unity("arm_test_snapshot")["speed"] < 0.05:
                return
            time.sleep(0.5)
        raise RuntimeError("Base did not stop after the navigation task")

    def ensure_scene(self, scene, site):
        """Make `scene` the open Unity scene for `site`; True when that took a new Play epoch.

        Play is restarted only when the active scene differs, so a batch of one site's scenarios
        keeps its epoch. The site is recorded in `self.site` for the launches either way.
        """
        self.site = site
        if self.unity("site_active")["scene"] == scene:
            return False
        self.new_epoch(scene=scene)
        return True

    def set_disturbances(self, enabled):
        """Activate or deactivate Environment/Disturbances (Play only)."""
        self.unity("site_disturbances", "--enabled", "true" if enabled else "false")

    def new_epoch(self, scene=None):
        """Restart Play and arm control; `scene` is opened (Edit mode) between the stop and the play."""
        self.stop("nav", NAV_PROCESSES)
        self.stop("arm", ARM_PROCESSES)
        if self.playing():
            self.unity("editor_stop")
            time.sleep(2)
        if scene is not None:
            self.unity("site_open", "--scene", scene)
        # A long-running endpoint was measured at higher CPU than a fresh one
        # (docs/experiments/lidar-transport); restart it so every epoch starts alike.
        self.stop("endpoint", ["[l]ib/mobile_manipulator_control/unity_control_endpoint",
                               "[r]os2 run mobile_manipulator_control unity_control_endpoint"])
        self.start("endpoint", "ros2 run mobile_manipulator_control unity_control_endpoint "
                               "--ros-args -p ROS_IP:=0.0.0.0 -p ROS_TCP_PORT:=10000")
        time.sleep(3)
        self.unity("editor_play")
        time.sleep(5)
        self.start("arm", "ros2 launch mobile_manipulator_control arm_control.launch.py")
        return self.wait_for_hold()

    def qualified_pose(self):
        """Name of the qualified pose the arm holds, or None."""
        held = self.wait_for_hold()["q"]
        return next((name for name, q in QUALIFIED_POSES.items()
                     if all(abs(a - b) <= 0.04 for a, b in zip(held, q))), None)

    def nearest_qualified_pose(self, tolerance=0.2):
        """Qualified pose within `tolerance` rad of the held state on every joint, or None."""
        held = self.wait_for_hold()["q"]
        return next((name for name, q in QUALIFIED_POSES.items()
                     if all(abs(a - b) <= tolerance for a, b in zip(held, q))), None)

    def restore_qualified_pose_with_moveit(self, poses=("vertical_carry", "home")):
        """Plan the arm into the first reachable qualified pose of `poses` with MoveIt.

        A mission that stops mid-way leaves the arm in MoveIt's IK solution for a panel pose,
        not a qualified pose; the qualified straight transition from there is neither
        qualified nor collision-checked, and scenario_place needs a qualified pose. Vertical
        carry is tried first because it fits where vertical-carry drives stop (a gate throat).
        Call it after leftover scenario boxes are removed: its scene has no scenario boxes.
        """
        self.stop("moveit", MOVEIT_PROCESSES)
        self.start_launch("moveit", "mobile_manipulator_manipulation", "manipulation.launch.py",
                          "initial_footprint_profile:=home")
        try:
            self.ros("for i in $(seq 1 90); do grep -q 'ReconfigurePanel ready' /tmp/mm_moveit.log && "
                     "grep -q 'Loaded [0-9]* static' /tmp/mm_moveit.log && exit 0; sleep 1; done; exit 1",
                     timeout=120)
            for pose in poses:
                result = self.ros(f"ros2 run mobile_manipulator_manipulation reconfigure_panel --named {pose} "
                                  f"--profile {pose} --planning-time 10", timeout=180, check=False)
                if result.returncode == 0:
                    break
        finally:
            self.stop("moveit", MOVEIT_PROCESSES)
        if result.returncode:
            raise RuntimeError(f"MoveIt could not reach a qualified pose:\n{result.stdout[-1500:]}")
        return self.qualified_pose()

    def move_arm(self, target):
        """Qualified transitions only: through home, 8 s synchronized cubic, zero end velocity."""
        def at(pose, q):
            return all(abs(a - b) <= 0.04 for a, b in zip(q, QUALIFIED_POSES[pose]))

        current = self.wait_for_hold()["q"]
        if at(target, current):
            return
        steps = ([] if at("home", current) else ["home"]) + ([] if target == "home" else [target])
        for pose in steps:
            q = QUALIFIED_POSES[pose]
            result = self.ros(
                "ros2 run mobile_manipulator_control arm_experiment "
                "--positions " + " ".join(str(v) for v in q) + " --duration 8 --hold-seconds 2",
                timeout=90)
            report = last_json(result, "arm_experiment")
            if report["status"] != 4 or report["error_code"] != 0:
                raise RuntimeError(f"Arm transition failed: {report}")
        self.wait_for_hold()


class DisturbanceScope:
    """Switches Environment/Disturbances off when a run ends, whether it succeeded or raised."""

    def __init__(self, runner):
        self.runner, self.on = runner, False

    def __enter__(self):
        return self

    def enable(self, spec):
        """Switch the disturbances on when the scenario asks for them (V1 scenarios never do)."""
        if spec.get("disturbances"):
            self.runner.set_disturbances(True)
            self.on = True

    def __exit__(self, *exc):
        if self.on:
            try:
                self.runner.set_disturbances(False)
            except Exception as error:  # must not replace the run's own exception
                print(f"   WARNING: could not switch the disturbances off: {error}", flush=True)
        return False


def site_summary(spec):
    """The summary's site keys from a scenario_spec result."""
    return {"site": spec["site"], "scene": spec["scene"], "disturbances": bool(spec.get("disturbances", False))}


def plan_only_scenario(scenario, args):
    """With --plan-only, a navigate_to_pose or mission scenario is planned (compute_path) instead of driven."""
    if not args.plan_only or scenario["task"] not in ("navigate_to_pose", "mission"):
        return scenario
    return {**scenario, "task": "compute_path", "planners": PLAN_ONLY_PLANNERS}


def last_json(result, what):
    """The last JSON object line a container command printed; fail loudly when there is none.

    A plain splitlines()[-1] once picked up a stray non-JSON line and crashed a batch with a
    bare JSONDecodeError that said nothing about the command.
    """
    for line in reversed(result.stdout.strip().splitlines()):
        if line.startswith("{"):
            try:
                return json.loads(line)
            except json.JSONDecodeError:
                break
    raise RuntimeError(f"{what} printed no JSON result (exit {result.returncode}):\n"
                       f"stdout: {result.stdout[-1500:]}\nstderr: {result.stderr[-1500:]}")


def container_oom_kills(runner):
    """Processes the kernel has killed in the container for lack of memory so far, else None."""
    events = runner.ros("cat /sys/fs/cgroup/memory.events 2>/dev/null || true", check=False).stdout
    match = re.search(r"^oom_kill (\d+)", events, re.M)
    return int(match.group(1)) if match else None


def machine_context(runner, probe_clock=True):
    """Host, container and simulation-speed context for comparing computation across phases. `probe_clock` False skips
    the /clock real-time-factor probe (a plant run's stack has stopped by then: spec 3, the whole-branch review I9)."""
    host = {"platform": platform.platform(), "machine": platform.machine(), "cpu_count": os.cpu_count()}
    host["cpu"] = platform.processor() or platform.machine()
    if sys.platform == "darwin" and shutil.which("sysctl"):  # the whole-branch review, C4: macOS only
        brand = subprocess.run(["sysctl", "-n", "machdep.cpu.brand_string"], text=True, capture_output=True)
        if brand.returncode == 0:
            host["cpu"] = brand.stdout.strip()
    container = {}
    probe = runner.ros("nproc; uname -m; cat /sys/fs/cgroup/cpu.max 2>/dev/null || echo -; "
                       "cat /sys/fs/cgroup/memory.max 2>/dev/null || echo -; "
                       "awk '/MemTotal/ {print $2}' /proc/meminfo; echo ${RMW_IMPLEMENTATION:-}", check=False)
    fields = probe.stdout.strip().splitlines()
    if len(fields) >= 5:
        container = {"cpus": int(fields[0]), "machine": fields[1], "cpu_max": fields[2],
                     "memory_max": fields[3], "mem_total_kb": int(fields[4]),
                     "rmw": fields[5] if len(fields) > 5 else ""}
    # Real-time factor: /clock advance over about 3 s of wall time.
    rtf = [] if not probe_clock else runner.ros("timeout 15 python3 -c \"import time, rclpy; from rosgraph_msgs.msg import Clock; "
                     "rclpy.init(); n = rclpy.create_node('rtf_probe'); s = []; "
                     "n.create_subscription(Clock, '/clock', lambda m: s.append((time.monotonic(), "
                     "m.clock.sec + m.clock.nanosec * 1e-9)), 100); t0 = time.monotonic(); "
                     "exec('while time.monotonic() - t0 < 3.5: rclpy.spin_once(n, timeout_sec=0.05)'); "
                     "print((s[-1][1] - s[0][1]) / (s[-1][0] - s[0][0]) if len(s) > 1 else 'nan')\"",
                     timeout=30, check=False).stdout.strip().splitlines()
    unity = (ROOT / "motion-planning-sim/ProjectSettings/ProjectVersion.txt").read_text().splitlines()[0]
    return {"host": host, "container": container, "unity": unity.split(":", 1)[-1].strip(),
            "real_time_factor": round(float(rtf[-1]), 3) if rtf and rtf[-1] not in ("nan", "") else None}


def host_last_wake():
    """Seconds since the epoch of the host's last wake from sleep (macOS), else None.

    A host sleep freezes the Docker VM and Unity; afterwards the container clock jumps and
    every wall-time check in the stack misfires, so a run spanning a sleep is not valid.
    """
    if sys.platform != "darwin":
        return None
    woke = subprocess.run(["sysctl", "-n", "kern.waketime"], text=True, capture_output=True)
    match = re.search(r"sec = (\d+)", woke.stdout)
    return int(match.group(1)) if match else None


def keep_host_awake():
    """Hold off idle sleep for this process's lifetime (macOS); see host_last_wake()."""
    if sys.platform == "darwin" and shutil.which("caffeinate"):
        subprocess.Popen(["caffeinate", "-i", "-w", str(os.getpid())])


def git_state():
    revision = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True,
                              capture_output=True).stdout.strip()
    dirty = bool(subprocess.run(["git", "status", "--porcelain"], cwd=ROOT, text=True,
                                capture_output=True).stdout.strip())
    return {"commit": revision, "dirty": dirty}


def spec_command(name, arm_pose=None, start_free_for=None):
    """scenario_spec for a scenario, resolved in the --arm-pose override's pose and profile if given."""
    return (f"ros2 run mobile_manipulator_navigation scenario_spec {name}"
            + (f" --arm-pose {arm_pose}" if arm_pose else "")
            + (f" --start-free-for {start_free_for}" if start_free_for else ""))


def check_arm_pose(args, mission_steps):
    """--arm-pose overrides the scenario's arm_pose and footprint_profile for any controller.

    B3/B4 mission steps are refused: mission_scenario_task and ReconfigurePanel read the scenario's
    own starting pose and profile. B5 drives a mission scenario as one navigate task and may override.
    """
    if args.arm_pose and mission_steps:
        raise RuntimeError("--arm-pose cannot override a mission with reconfigure steps (B3/B4): the mission "
                           "task starts from the scenario's own arm pose and footprint profile")


QUALIFIED_PAYLOAD = ROOT / "ros2_ws/src/mobile_manipulator_control/config/qualified_payload.json"
# launch argument -> run-name suffix
MPC_OPTIONS = {"posture_mode": "posture", "comfort_pose": "comfort", "clearance_weight": "clear", "slack_gate": "gate"}


def mpc_overrides(args, wholebody):
    """The B5 options given on the command line (launch argument -> value); the rest keep wholebody_mpc.yaml's.

    Refused without --controller wholebody, and a comfort pose missing from qualified_payload.json is
    refused here by name (the node would refuse it at start-up).
    """
    given = {name: getattr(args, name) for name in MPC_OPTIONS if getattr(args, name, None) is not None}
    if given and not wholebody:
        def flag(name):
            return "--no-slack-gate" if name == "slack_gate" else "--" + name.replace("_", "-")
        raise RuntimeError(", ".join(flag(name) for name in given) + " need --controller wholebody")
    if given.get("clearance_weight", 0.0) < 0.0 or not math.isfinite(given.get("clearance_weight", 0.0)):
        raise RuntimeError(f"--clearance-weight must be a finite weight >= 0, not {given['clearance_weight']}")
    pose = given.get("comfort_pose")
    if pose is not None:
        poses = json.loads(QUALIFIED_PAYLOAD.read_text())["poses_rad"]
        if pose not in poses:
            raise RuntimeError(f"--comfort-pose {pose}: qualified_payload.json poses_rad has no '{pose}' pose "
                               f"({', '.join(poses)}); qualify it and add it there first")
    return given


def check_mpc_config(args, wholebody):
    """--mpc-config needs --controller wholebody and a file inside the repository (the container sees only that)."""
    if args.mpc_config is None:
        return
    if not wholebody:
        raise RuntimeError("--mpc-config needs --controller wholebody")
    path = (ROOT / args.mpc_config).resolve()
    if not path.is_relative_to(ROOT.resolve()):
        raise RuntimeError(f"--mpc-config {args.mpc_config} must be inside the repository")
    if not path.is_file():
        raise RuntimeError(f"--mpc-config {args.mpc_config}: no such file")


def mpc_config_record(path):
    """The variant configuration as summary.json records it: relative to the repository (never a host path)."""
    if path is None:
        return None
    return (ROOT / path).resolve().relative_to(ROOT.resolve()).as_posix()


MEDIUM_BAG_TOPICS = ["/medium/plan", "/medium/cycle"]


def check_medium(args, wholebody):
    """--medium bezier needs --controller wholebody; --medium-config needs --medium bezier and a file inside the
    repository (the container sees only that)."""
    if args.medium != "none" and not wholebody:
        raise RuntimeError("--medium bezier needs --controller wholebody (the medium layer plans above B5)")
    if args.medium_config is None:
        return
    if args.medium == "none":
        raise RuntimeError("--medium-config needs --medium bezier")
    path = (ROOT / args.medium_config).resolve()
    if not path.is_relative_to(ROOT.resolve()):
        raise RuntimeError(f"--medium-config {args.medium_config} must be inside the repository")
    if not path.is_file():
        raise RuntimeError(f"--medium-config {args.medium_config}: no such file")


def medium_suffix(medium, config):
    """Run directory suffix of the medium layer (Phase 5A): -f2 (F2, piecewise Bezier), then -mcfg<stem> of a
    medium.yaml variant."""
    if medium == "none":
        return ""
    return "-f2" + ("" if config is None else "-mcfg" + Path(config).stem.replace("_", ""))


def medium_launch_arguments(medium, config):
    """navigation.launch.py's medium and medium_config_file (at its path in the container)."""
    if medium == "none":
        return ""
    text = f" medium:={medium}"
    if config is not None:
        text += f" medium_config_file:={WORKSPACE}/{mpc_config_record(config)}"
    return text


def medium_bag_topics(medium):
    """The medium plan and cycle, recorded with the medium layer on."""
    return [] if medium == "none" else list(MEDIUM_BAG_TOPICS)


MEDIUM_DEFAULT_CONFIG = "ros2_ws/src/mobile_manipulator_medium/config/medium.yaml"


def medium_scalar(text, key):
    """A top-level number of a medium.yaml (the host's Python has no YAML parser)."""
    match = re.search(rf"^{key}:\s*([0-9.eE+-]+)", text, re.MULTILINE)
    if not match:
        raise RuntimeError(f"medium configuration without {key}")
    return float(match.group(1))


def medium_record(medium, config, mpc_stats=None):
    """summary.json's medium: the layer, its configuration (repository-relative), its rate profile (rate_hz and
    solve_cap_s, from that file or the default medium.yaml: the timing criteria are relative to the period, and Mac and
    PC runs must not mix) and, from B5's stats file, the cycles B5 followed the plan and fell back by reason; valid
    false when it never followed one (the medium node never planned: the run is B5 alone and must not count as F2),
    None without B5's stats. None without the layer."""
    if medium == "none":
        return None
    text = (ROOT / (config or MEDIUM_DEFAULT_CONFIG)).read_text()
    record = {"layer": medium, "config_file": mpc_config_record(config), "rate_hz": medium_scalar(text, "rate_hz"),
              "solve_cap_s": medium_scalar(text, "solve_cap_s")}
    block = (mpc_stats or {}).get("medium")
    if block is None:
        return {**record, "following_cycles": None, "fallback_cycles": None, "valid": None}
    following = block.get("following_cycles", 0)
    return {**record, "following_cycles": following, "fallback_cycles": block.get("fallback_cycles"),
            "valid": following > 0}


def medium_node_wait_script():
    """Shell loop that waits for the medium node (navigation.launch.py medium:=bezier) to come up."""
    return ("for i in $(seq 1 60); do ros2 node list 2>/dev/null | grep -qx /medium_horizon && exit 0; sleep 1; done; "
            "tail -30 /tmp/mm_nav.log; exit 1")


def mpc_config_suffix(path):
    """Run directory suffix of a variant configuration: -cfg<file stem>."""
    return "" if path is None else "-cfg" + Path(path).stem.replace("_", "")


def rate_suffix(rate_hz, wholebody):
    """Run directory suffix of a B5 run's MPC rate, always given (-50hz, -20hz): runs before the Phase 4B-B re-freeze
    named only rates other than 20 Hz, so an unsuffixed B5 run is a 20 Hz one."""
    return f"-{rate_hz:g}hz" if wholebody else ""


def gravity_feedforward_suffix(enabled):
    """Run directory suffix of a run with the arm's gravity feedforward: -gff."""
    return "-gff" if enabled else ""


def set_arm_gravity_feedforward(runner, enabled):
    """Switch Unity's arm gravity feedforward (Play only); set on every run, whatever the epoch started with."""
    runner.unity("arm_gravity_feedforward", "--enabled", "true" if enabled else "false")


def friction_feedforward_suffix(enabled):
    """Run directory suffix of a run with the base's breakaway friction feedforward (Phase 5A): -bff."""
    return "-bff" if enabled else ""


def set_base_friction_feedforward(runner, enabled):
    """Switch Unity's base friction feedforward (Play only); set on every run, whatever the epoch started with."""
    runner.unity("base_friction_feedforward", "--enabled", "true" if enabled else "false")


def motion_feedforward_suffix(enabled):
    """Run directory suffix of a run with the arm's motion feedforward: -mff."""
    return "-mff" if enabled else ""


def set_arm_motion_feedforward(runner, enabled):
    """Switch Unity's arm motion feedforward (Play only; set on every run, whatever the epoch started with)."""
    runner.unity("arm_motion_feedforward", "--enabled", "true" if enabled else "false")


def setpoint_preview_suffix(enabled):
    """Run directory suffix of a run with the arm's setpoint preview: -spv."""
    return "-spv" if enabled else ""


def set_arm_setpoint_preview(runner, enabled):
    """Switch Unity's arm setpoint preview (Play only; set on every run, whatever the epoch started with)."""
    runner.unity("arm_setpoint_preview", "--enabled", "true" if enabled else "false")


def mpc_config_launch_argument(path):
    """The variant configuration as navigation.launch.py's mpc_config_file, at its path in the container."""
    if path is None:
        return ""
    relative = (ROOT / path).resolve().relative_to(ROOT.resolve())
    return f" mpc_config_file:={WORKSPACE}/{relative.as_posix()}"


def mpc_suffix(overrides):
    """Run directory suffix of the given B5 options, e.g. -posturecomfortonly-comfortcarry-nogate."""
    def text(name, value):
        if isinstance(value, bool):
            return MPC_OPTIONS[name] if value else "no" + MPC_OPTIONS[name]
        return MPC_OPTIONS[name] + (f"{value:g}" if isinstance(value, float) else str(value).replace("_", ""))
    return "".join(f"-{text(name, value)}" for name, value in overrides.items())


def mpc_launch_arguments(overrides):
    """The B5 options as navigation.launch.py arguments (booleans as true/false)."""
    def text(value):
        return ("true" if value else "false") if isinstance(value, bool) else value
    return "".join(f" {name}:={text(value)}" for name, value in overrides.items())


def footprint_mode(args, task):
    """The run's footprint owner: profiles (B3) for missions and static otherwise, unless set.

    B5 (--controller wholebody) drives every navigating scenario, missions included, with the
    wholebody mode (base-only costmap footprint, swept-hull slowdown zone), which nothing else may use.
    """
    if args.controller == "wholebody" and task in ("navigate_to_pose", "mission"):
        if args.footprint_mode not in (None, "wholebody"):
            raise RuntimeError(f"--controller wholebody uses the wholebody footprint mode, not {args.footprint_mode}")
        mode = "wholebody"
    elif args.footprint_mode == "wholebody":
        raise RuntimeError("--footprint-mode wholebody needs --controller wholebody")
    else:
        mode = args.footprint_mode or ("profiles" if task == "mission" else "static")
    if mode == "profiles" and task != "mission":
        raise RuntimeError("--footprint-mode profiles needs a mission scenario (ReconfigurePanel switches the profiles)")
    if args.footprint_profile and mode != "static":
        raise RuntimeError("--footprint-profile overrides the launch footprint in static mode only")
    return mode


def footprint_wait_command(mode, navigating, profile):
    """The footprint_wait call for a run's footprint owner (B3's profile switches are not waited for).

    wholebody (B5): only the global costmap exists, and it must show the footprint node's base-only
    footprint (/dynamic_footprint/footprint); the slowdown zone follows the plan and is not waited for.
    """
    if mode == "wholebody":
        return "ros2 run mobile_manipulator_navigation footprint_wait --mode dynamic --global-only --timeout 30"
    return ("ros2 run mobile_manipulator_navigation footprint_wait "
            + ("--mode dynamic" + (" --zones" if navigating else "") if mode == "dynamic"
               else f"--mode static --profile {profile}")
            + ("" if navigating else " --global-only") + " --timeout 30")


def end_arm_recording(runner, arm_stem, run_dir):
    """Stop Unity's arm recorder and keep its recording (gzip) as <run_dir>/arm.csv.gz."""
    runner.unity("arm_test_end")
    recording = ROOT / "docs/experiments/arm-controller/qualification" / (arm_stem + ".csv")
    if recording.exists():
        with recording.open("rb") as raw, gzip.open(ROOT / run_dir / "arm.csv.gz", "wb") as packed:
            shutil.copyfileobj(raw, packed)
        recording.unlink()


def measure_clearance_3d(runner, name, run_dir):
    """clearance_3d over the run's bag: the minimum 3D distance to the known boxes, or {} if none."""
    result = runner.ros(f"ros2 run mobile_manipulator_mpc clearance_3d --bag {WORKSPACE}/{run_dir}/bag "
                        f"--scenario {name} --output {WORKSPACE}/{run_dir}/clearance_3d.json",
                        timeout=300, check=False)
    if result.returncode:
        print(f"   clearance_3d gave no distance (exit {result.returncode}): {result.stderr.strip()[-300:]}",
              flush=True)
        return {}
    return last_json(result, "clearance_3d")


def clearance_summary(clearance):
    """summary.json's clearance fields from clearance_3d's report: the minimum to the known boxes and (Phase 4B-B) the
    panel's minimum to the arm links (None when not measured)."""
    return {"clearance_3d_m": clearance.get("min_distance_m"), "clearance_3d_link": clearance.get("link"),
            "clearance_3d_obstacle": clearance.get("obstacle"), "clearance_3d_time_s": clearance.get("time_s"),
            "clearance_self_m": clearance.get("self_min_m"), "clearance_self_link": clearance.get("self_link")}


def run_watching_contacts(runner, script, timeout):
    """Run a navigate or mission task; cancel every NavigateToPose goal at the first contact.

    Polls Unity's scenario contacts once a second, so a panel that touches a gate post stops
    the drive instead of leaving the robot wedged for the next run. Returns the completed
    process and the seconds from the start to the cancel (None without contact).
    """
    # Output goes to files: a pipe nobody reads fills up and blocks a chatty task.
    with tempfile.TemporaryFile("w+") as out, tempfile.TemporaryFile("w+") as err:
        process = subprocess.Popen(
            ["docker", "exec", runner.container, "bash", "-c", 'source "$ROS_WS/install/setup.bash" && ' + script],
            text=True, stdout=out, stderr=err)
        start = time.monotonic()
        canceled_at = None
        try:
            while process.poll() is None:
                if time.monotonic() - start > timeout:
                    raise RuntimeError(f"task did not finish within {timeout} s:\n{script}")
                time.sleep(1.0)
                if canceled_at is None:
                    try:
                        touched = runner.unity("scenario_contacts").get("contact")
                    except Exception:  # a transient Pipeline error must not stop the run
                        touched = False
                    if touched:
                        canceled_at = round(time.monotonic() - start, 2)
                        print(f"   contact after {canceled_at} s: canceling the drive", flush=True)
                        try:
                            runner.ros("ros2 service call /navigate_to_pose/_action/cancel_goal "
                                       "action_msgs/srv/CancelGoal '{}'", timeout=30, check=False)
                        except subprocess.TimeoutExpired:
                            print("   the cancel request timed out", flush=True)
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()
        out.seek(0)
        err.seek(0)
        return subprocess.CompletedProcess(process.args, process.returncode, out.read(), err.read()), canceled_at


PLANT_SITE = "construction_site_v2"


def out_root(args):
    """Where the run directories are made: experiment_runs, or --out-root (Phase 6: a stack's own directory, so that
    two stacks starting a run in the same second do not share one). Repository-relative: the container mounts the
    repository only."""
    root = getattr(args, "out_root", None) or "experiment_runs"
    if Path(root).is_absolute() or ".." in Path(root).parts:
        sys.exit(f"--out-root {root}: a directory inside the repository, relative to its root")
    return Path(root).as_posix()


def check_plant_args(args):
    """--sim plant runs B1-B4 on the MuJoCo plant (spec 3): site V2 only, no Unity epochs, B5 in process."""
    if getattr(args, "sim", "unity") != "plant":
        if getattr(args, "domain", None) is not None:
            sys.exit("--domain is for --sim plant (the Unity path's contact watch runs in the default domain)")
        if getattr(args, "seed", 1) != 1 or getattr(args, "real_time_factor", 1.0) != 1.0:
            sys.exit("--seed and --real-time-factor are for --sim plant (Unity has neither)")
        return
    if args.arm_pose:
        sys.exit("--sim plant starts the arm in the cell's own pose; --arm-pose would give Nav2 another footprint")
    if args.new_epoch:
        sys.exit("--sim plant starts a fresh plant stack for every run; --new-epoch is for Unity")
    if args.controller == "wholebody":
        sys.exit("--sim plant runs B1-B4; B5 runs in process (plant_campaign) or through the framework node")
    if args.site != PLANT_SITE:
        sys.exit(f"--sim plant needs --site {PLANT_SITE} (the plant is site V2)")


def unity_arm_suffix(args):
    """The run name's Unity arm and base feedforward switches (-gff, -mff, -pv, -bff); none for the plant, whose
    servo and base model are the robot profile's (spec 3)."""
    if getattr(args, "sim", "unity") == "plant":
        return ""
    return (gravity_feedforward_suffix(args.arm_gravity_feedforward)
            + motion_feedforward_suffix(args.arm_motion_feedforward)
            + setpoint_preview_suffix(args.arm_setpoint_preview)
            + friction_feedforward_suffix(args.base_friction_feedforward))


def check_plant_spec(spec):
    """A plant run's scenario must be a site V2 cell (a V1 scenario named with --site construction_site_v2 would only
    fail inside the bridge, after the stack's wait)."""
    if spec["site"] != PLANT_SITE:
        raise RuntimeError(f"--sim plant runs site V2 cells; this scenario is on {spec['site']}")


def check_upright_obstacles(name, scenario):
    """B1-B4 and the runner's B5 take upright, unturned obstacles only (campaign revision, design 5.1): Unity's
    scenario_obstacle is axis-aligned, and the baselines do not run on the tilted cells. Those cells run in process
    (tools/plant/plant_campaign.py)."""
    turned = [obstacle["name"] for obstacle in scenario.get("obstacles", [])
              if any(obstacle.get(angle, 0.0) != 0.0 for angle in ("roll", "pitch", "yaw"))]
    if turned:
        raise RuntimeError(f"Scenario {name} has turned obstacles ({', '.join(turned)}: roll, pitch or yaw set); the "
                           f"runner places upright boxes only. Run it with tools/plant/plant_campaign.py")


def plant_flagged(contacts):
    """A plant run to look at: a robot contact (a 50 Hz tick or a physics substep between ticks), or no finished ground
    truth (a missing file is not 'no contact')."""
    return (bool(contacts.get("plant_contacts")) or bool(contacts.get("plant_substep_contacts"))
            or contacts.get("plant_truth_finished") is not True)


def plant_suffix(args):
    """The run name's simulator and seed: -plant, -plant-s<N> for a seed other than 1; Unity runs none."""
    if getattr(args, "sim", "unity") != "plant":
        return ""
    return "-plant" + (f"-s{args.seed}" if args.seed != 1 else "")


DIED = re.compile(r"process has died \[pid \d+, exit code (-?\d+)")
STOP_SIGNALS = (-2, -15)  # the stop's own SIGINT and SIGTERM: a process ended by them did not die under the run


def process_deaths(log):
    """How many processes launch reports as died in a console log, the ones the stop's signals ended left out."""
    return sum(int(code) not in STOP_SIGNALS for code in DIED.findall(log))


def stack_process_deaths(runner, moveit):
    """Phase 6 (design 5.4): the processes of the run's stack (Nav2, the plant, and MoveIt when the run started it: a
    mission) that died under the run, read before the run's own stops; None when the logs cannot be read. A run that
    starts no MoveIt leaves its log out: the container still holds the last mission's, with the deaths of its stop."""
    logs = ["/tmp/mm_nav.log", "/tmp/mm_plant.log"] + (["/tmp/mm_moveit.log"] if moveit else [])
    result = runner.ros("cat " + " ".join(logs) + " 2>/dev/null || true", check=False)
    return process_deaths(result.stdout) if result.returncode == 0 else None


def plant_summary_fields(contacts, task, deaths=None):
    """The fields a plant run adds to its summary: the plant's ground truth (with the bridge's hostname as `host`, a
    string as plant_campaign writes it), the task's outcome in the in-process summaries' keys (spec 3, design 5.3),
    and the stack's faults the invalid-run rule reads (Phase 6, design 5.4): the processes that died under the run,
    and a goal Nav2 rejected in a mission (it had no robot pose; in a navigate cell that leaves no summary)."""
    return {"sim": "plant", **contacts, **plant_stack.task_outcome(task), "stack_process_deaths": deaths,
            "goal_rejected": any(step.get("status") == "rejected" for step in task.get("steps", []))}


def contact_line(contacts):
    """The run's contact line: Unity's contact pairs, or the plant's ground truth (spec 3)."""
    if "plant_contacts" in contacts:
        if contacts.get("plant_truth_finished") is not True:
            return "   WARNING: no finished plant ground truth (plant_truth.json missing or unfinished)"
        return (f"   plant: contact ticks {contacts['plant_contacts']}, substep contacts "
                f"{contacts['plant_substep_contacts']}, min clearance {contacts['plant_min_clearance_m']} m, self "
                f"{contacts['plant_min_self_clearance_m']} m; real-time factor {contacts['real_time_factor']}, "
                f"max lag {contacts['max_lag_s']} s, late steps {contacts['late_steps']} of {contacts['bridge_steps']}, "
                f"stalls {contacts['stalls']}")
    if contacts["contact"]:
        worst = contacts["contacts"][0]
        return (f"   CONTACT: {worst['robot']} with {worst['other']}, {worst['maxPenetration']} m at "
                f"t={worst['firstTime']} s ({len(contacts['contacts'])} pairs)")
    return "   no robot-environment contact"


def mission_contact_line(contacts):
    """A mission's contact line: Unity's worst pair (without its time), or the plant's ground truth (spec 3)."""
    if "plant_contacts" in contacts:
        return contact_line(contacts)
    if contacts["contact"]:
        worst = contacts["contacts"][0]
        return f"   CONTACT: {worst['robot']} with {worst['other']}, {worst['maxPenetration']} m"
    return "   no robot-environment contact"


def run_task(runner, plant, script, timeout):
    """A navigate or mission task. Unity: canceled at the first contact. The plant: run to its end, contacts
    counted from the plant's ground truth (spec 3, design 5.3: B1-B4 scored as the in-process runs are)."""
    if plant:
        return runner.ros(script, timeout=timeout, check=False), None
    return run_watching_contacts(runner, script, timeout)


def run_scenario(runner, name, args):
    with DisturbanceScope(runner) as disturbances, \
            plant_stack.PlantScope(runner, [("nav", NAV_PROCESSES), ("moveit", MOVEIT_PROCESSES)]) as plant_scope:
        return _run_scenario(runner, name, args, disturbances, plant_scope)


def _run_scenario(runner, name, args, disturbances, plant_scope):
    # With --arm-pose the scenario is resolved (start, goal and obstacle checks) in that pose's profile.
    resolved = runner.ros(spec_command(name, args.arm_pose), check=False)
    spec = last_json(resolved, f"scenario_spec {name}")
    plant = getattr(args, "sim", "unity") == "plant"  # spec 3: the MuJoCo plant through the bridge
    stack = None
    oom_kills_before = container_oom_kills(runner)
    if resolved.returncode:
        raise RuntimeError(f"Scenario {name} rejected: {spec}")
    scenario = plan_only_scenario(spec["scenario"], args)
    check_upright_obstacles(name, scenario)  # both backends, before either simulator is touched
    navigating = scenario["task"] in ("navigate_to_pose", "mission")
    mission = scenario["task"] == "mission"
    controller = args.controller if navigating else None
    wholebody = controller == "wholebody"
    # B3/B4 missions run MoveIt and the mission steps; B5 drives a mission scenario as one navigate task.
    mission_steps = mission and not wholebody
    check_arm_pose(args, mission_steps)
    overrides = mpc_overrides(args, wholebody)
    check_mpc_config(args, wholebody)
    check_medium(args, wholebody)
    if args.medium != "none" and args.references == "scripted":
        raise RuntimeError("--medium bezier does not support --references scripted (B5 refuses the pair)")
    if args.references != "none" and not (wholebody and mission):
        raise RuntimeError(f"--references {args.references} needs --controller wholebody and a mission scenario "
                           f"({name} is a {scenario['task']} scenario run with {controller or 'no controller'})")
    clearance_3d = wholebody if args.clearance_3d is None else args.clearance_3d
    mode = footprint_mode(args, scenario["task"])
    model = args.footprint_model if mode == "dynamic" else None
    nav2_profile = args.footprint_profile or scenario["footprint_profile"]
    # After the argument checks above, so a rejected invocation switches nothing; a new epoch when the
    # scene changes, before the stops below.
    if plant:
        check_plant_spec(spec)
        runner.site = spec["site"]  # no Unity scene: the bridge builds the cell
    else:
        runner.ensure_scene(spec["scene"], spec["site"])
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    run_dir = (f"{out_root(args)}/{stamp}-{name}" + (f"-{controller}" if navigating else "")
               + ("-ref" if args.references == "scripted" else "")
               + rate_suffix(args.mpc_rate_hz, wholebody)
               + ({"static": "-staticglobal", "live": "-liveglobal"}.get(args.global_obstacles, "")
                  if navigating else "")
               + ("-octomap" if mission_steps and args.scene_source == "octomap" else "")
               + ({"mesh": "-dyn", "disc": "-dyndisc"}[model] if mode == "dynamic" else "")
               + (f"-fp{args.footprint_profile}" if args.footprint_profile else "")
               + (f"-arm{args.arm_pose}" if args.arm_pose else "")
               + (slowdown_suffix(args.slowdown_zone, wholebody) if navigating else "")
               + ("-plan" if scenario is not spec["scenario"] else "")
               + mpc_suffix(overrides) + mpc_config_suffix(args.mpc_config)
               + unity_arm_suffix(args)
               + medium_suffix(args.medium, args.medium_config)
               + plant_suffix(args))
    (ROOT / run_dir).mkdir(parents=True)
    print(f"== {name}{f' ({controller})' if navigating else ''}: {scenario['description']}", flush=True)

    runner.stop("nav", NAV_PROCESSES)
    runner.stop("moveit", MOVEIT_PROCESSES)
    if plant:
        # A fresh plant stack per run: the bridge loads the cell's start (with the seed's perturbation), arm pose,
        # obstacles and movers (spec 3, design 5.3).
        arm_restarts, recovered_by_new_epoch = 0, False
        stack = plant_stack.PlantStack(runner, run_dir, name, args.seed, args.real_time_factor, arm_control=True)
        plant_scope.track(stack)
        stack.start()
    else:
        arm_restarts = 0
        try:
            runner.wait_for_hold(seconds=10)
        except RuntimeError as error:
            # The arm hardware latches a fault when Unity feedback pauses for more than 0.5 s
            # (seen at run transitions); restart arm control once before moving the arm.
            print(f"   {error}; restarting arm control", flush=True)
            runner.restart_arm_control()
            arm_restarts = 1
        runner.unity("scenario_obstacle_clear")  # leftovers from an interrupted run, before MoveIt moves the arm
        held_pose = runner.qualified_pose()
        near = runner.nearest_qualified_pose() if held_pose is None else None
        recovered_by_new_epoch = near is not None
        if near is not None:
            # A drive canceled at a contact leaves the panel pressed against the obstacle and the
            # arm deflected: MoveIt cannot plan from a state in collision and scenario_place needs
            # a qualified hold. A new Play epoch resets the scene with the arm in its pose.
            print(f"   arm deflected near {near} (a contact?); starting a new Play epoch", flush=True)
            runner.stop("moveit", MOVEIT_PROCESSES)
            runner.new_epoch()
            held_pose = runner.qualified_pose()
        if held_pose is None:
            print("   arm is not in a qualified pose (left by a mission); restoring one with MoveIt", flush=True)
            held_pose = runner.restore_qualified_pose_with_moveit()
        if held_pose != scenario["arm_pose"]:
            # The start is checked free for the scenario's profile; teleporting with another pose
            # needs that pose's profile to fit there too, otherwise change pose here with MoveIt.
            check = last_json(runner.ros(spec_command(name, args.arm_pose, start_free_for=held_pose), check=False),
                              f"scenario_spec {name} --start-free-for {held_pose}")
            if not check.get("start_free_for", {}).get("free", False):
                print(f"   start is not free for the held {held_pose} pose; changing to "
                      f"{scenario['arm_pose']} with MoveIt before the teleport", flush=True)
                try:
                    held_pose = runner.restore_qualified_pose_with_moveit((scenario["arm_pose"],))
                except RuntimeError:
                    # The previous run stopped where the scenario pose does not fit either (a vertical
                    # pose aborted in a 1.05 m door): a new Play epoch resets the robot and the arm.
                    print("   MoveIt cannot change pose where the robot stands; starting a new Play epoch",
                          flush=True)
                    runner.new_epoch()
                    held_pose = runner.qualified_pose()
        # Set every run, after any new Play epoch above: a previous run in this epoch may have switched it on.
        set_arm_gravity_feedforward(runner, args.arm_gravity_feedforward)
        set_arm_motion_feedforward(runner, args.arm_motion_feedforward)
        set_arm_setpoint_preview(runner, args.arm_setpoint_preview)
        set_base_friction_feedforward(runner, args.base_friction_feedforward)
        # Teleport with the pose the arm holds, then change pose at the free start: a previous run
        # may have ended where the scenario pose does not fit (a mission stopped in a gate).
        x, y, yaw = scenario["start"]
        runner.unity("scenario_place", "--x", str(x), "--y", str(y), "--yaw", str(yaw),
                     "--arm_pose", held_pose)
        runner.move_arm(scenario["arm_pose"])
        for obstacle in scenario.get("obstacles", []):
            runner.unity("scenario_obstacle", "--name", obstacle["name"],
                         *(arg for key in ("x", "y", "size_x", "size_y", "height", "z")
                           if key in obstacle for arg in (f"--{key}", str(obstacle[key]))))
        for mover in scenario.get("movers", []):
            runner.unity("scenario_mover", "--name", mover["name"],
                         "--start_x", str(mover["start"][0]), "--start_y", str(mover["start"][1]),
                         "--end_x", str(mover["end"][0]), "--end_y", str(mover["end"][1]),
                         "--size_x", str(mover["size_x"]), "--size_y", str(mover["size_y"]),
                         "--height", str(mover["height"]), "--speed", str(mover["speed_mps"]),
                         "--trigger_distance", str(mover["trigger_distance_m"]),
                         "--crossings", str(mover["crossings"]))
        disturbances.enable(spec)
    time.sleep(1.0)
    runner.ros("ros2 run mobile_manipulator_navigation check_cmd_vel_ownership")
    if mission_steps:
        # After placement: the server learns the profile Nav2 starts with, and the scene loader
        # adds this scenario's obstacles.
        runner.start_launch("moveit", "mobile_manipulator_manipulation", "manipulation.launch.py",
                            f"scenario:={name} initial_footprint_profile:={scenario['footprint_profile']} "
                            f"scene_source:={args.scene_source} "
                            f"footprint_mode:={'dynamic' if mode == 'dynamic' else 'profiles'} "
                            f"footprint_model:={model or 'mesh'}")
        runner.ros("for i in $(seq 1 90); do grep -q 'Loaded [0-9]* static' /tmp/mm_moveit.log && "
                   "grep -q 'ReconfigurePanel ready' /tmp/mm_moveit.log && exit 0; sleep 1; done; "
                   "tail -30 /tmp/mm_moveit.log; exit 1", timeout=120)

    launch_file, last_node = LAUNCH[scenario["task"]]
    runner.ros(f"rm -f /tmp/mm_dynamic_footprint_stats.json {MPC_STATS}")
    for attempt in (1, 2):
        runner.start_launch("nav", "mobile_manipulator_navigation", launch_file,
                            f"footprint_profile:={nav2_profile} footprint_mode:={mode}"
                            + (f" footprint_model:={model}" if model else "")
                            + (f" controller:={controller}" if navigating else "")
                            + (f" global_obstacles:={args.global_obstacles}" if navigating else "")
                            + (slowdown_launch_argument(args.slowdown_zone) if navigating else "")
                            + (f" scenario:={name} references:={args.references} mpc_stats_file:={MPC_STATS}"
                               f" mpc_rate_hz:={args.mpc_rate_hz}" if wholebody else "")
                            + mpc_launch_arguments(overrides) + mpc_config_launch_argument(args.mpc_config)
                            + medium_launch_arguments(args.medium, args.medium_config))
        try:
            runner.ros(f"for i in $(seq 1 60); do ros2 lifecycle get /{last_node} 2>/dev/null "
                       "| grep -q '^active' && exit 0; sleep 1; done; exit 1", timeout=90)
            # Every manager must report all its nodes active: a planner whose costmap failed
            # to activate still accepts goals and plans on an empty costmap.
            for manager in MANAGERS[scenario["task"]]:
                reply = runner.ros(f"timeout 20 ros2 service call /{manager}/is_active "
                                   "std_srvs/srv/Trigger", timeout=40, check=False).stdout
                if "success=True" not in reply:
                    raise RuntimeError(f"{manager} did not bring up all its nodes")
            if args.medium != "none":  # Task 11 review: B5 alone must not be recorded as an F2 run
                if runner.ros(medium_node_wait_script(), timeout=90, check=False).returncode != 0:
                    raise RuntimeError("the medium node did not come up")
            break
        except (RuntimeError, subprocess.TimeoutExpired):
            # A lifecycle reply lost during DDS discovery leaves a Jazzy lifecycle manager
            # waiting forever (it has no service timeout), and a costmap whose transform wait
            # starts before /clock arrives times out at once; relaunch the stack once.
            print(f"   Nav2 did not come up (attempt {attempt}); relaunching", flush=True)
            runner.stop("nav", NAV_PROCESSES)
            if attempt == 2:
                raise
    count = runner.ros("ps -eo args | grep -c '[p]lanner_server'").stdout.strip()
    if count != "1":
        raise RuntimeError(f"Expected one planner_server, found {count}")
    # Exactly one owner of the footprint and zone topics (ADR 0010).
    runner.ros(f"ros2 run mobile_manipulator_navigation check_footprint_ownership --mode {mode}", timeout=60)
    if not mission_steps:
        # The costmaps must use the strategy's footprint (a full update cycle on it) before the task.
        runner.ros(footprint_wait_command(mode, navigating, nav2_profile), timeout=60)
    if wholebody:
        # The MPC is the only command source upstream of the collision monitor (ADR 0006); there is no
        # Nav2 controller whose parameters could be misspelled.
        runner.ros("ros2 run mobile_manipulator_navigation check_cmd_vel_ownership "
                   "--expect collision_monitor --expect-upstream wholebody_mpc", timeout=60)
    elif navigating:
        # A misspelled controller parameter would be ignored silently; refuse the run instead.
        runner.ros(f"ros2 run mobile_manipulator_navigation check_controller_params {controller}",
                   timeout=60)
    if navigating:
        # Label the run in the Unity telemetry window (best effort; not part of the result).
        runner.ros(f"timeout 15 ros2 param set /nav_telemetry scenario {name}", check=False)

    octomap_check = None
    deaths = None
    if mission_steps and args.scene_source == "octomap":
        # What the lidar Octomap holds in each scenario box, with the robot stopped at the start
        # where the first reconfiguration happens (evidence of perception, e.g. a blind-zone box).
        time.sleep(3.0)
        checked = runner.ros(f"ros2 run mobile_manipulator_manipulation octomap_box_check --scenario {name}",
                             timeout=60, check=False)
        octomap_check = last_json(checked, "octomap_box_check") if checked.returncode == 0 else None
        print(f"   octomap at the start: {octomap_check}", flush=True)
    topics = (BAG_TOPICS + (["/livox/lidar"] if args.record_lidar else [])
              + (MISSION_BAG_TOPICS if mission_steps else []) + (WHOLEBODY_BAG_TOPICS if wholebody else [])
              + medium_bag_topics(args.medium))
    runner.start("bag", f"ros2 bag record -o {WORKSPACE}/{run_dir}/bag " + " ".join(topics))
    time.sleep(2.0)
    started = time.monotonic()
    started_epoch = time.time()
    contacts = movers = contact_cancel_s = footprint_stats = mpc_stats = None
    start, goal = scenario["start"], scenario["goal"]
    poses = f"--start {start[0]} {start[1]} {start[2]} --goal {goal[0]} {goal[1]} {goal[2]}"
    try:
        if scenario["task"] == "compute_path":
            runner.ros("ros2 run mobile_manipulator_navigation plan_scenario_task "
                       f"{poses} --planners {' '.join(scenario['planners'])} "
                       f"--repeats {args.repeats} --output {WORKSPACE}/{run_dir}/task.json",
                       timeout=300)
        elif scenario["task"] == "navigate_to_pose" or (mission and wholebody):
            if not plant:
                runner.unity("scenario_contacts_reset")
            arm_stem = None
            if mission:
                # B5 on a mission scenario: the arm recorder gives the physical checks as for B3/B4.
                arm_stem = f"mission-{stamp}-{name}-wholebody".replace("_", "-")
                runner.unity("arm_test_record", "--name", arm_stem)
            try:
                # Exit code 3 means the goal ran but did not succeed; that is a result, not an error.
                # --footprint-profile stays the scenario's own (the real robot) for the metrics.
                # B5 has no local costmap: the preflight watches the global one.
                result, contact_cancel_s = run_task(
                    runner, plant, "ros2 run mobile_manipulator_navigation navigate_scenario_task "
                    f"{poses} --footprint-profile {scenario['footprint_profile']} "
                    f"--timeout {scenario['timeout_s']} "
                    f"--obstacles '{json.dumps(scenario.get('obstacles', []))}' "
                    f"--movers '{json.dumps(scenario.get('movers', []))}' "
                    + ("--costmap-topic /global_costmap/costmap " if wholebody else "")
                    + f"--output {WORKSPACE}/{run_dir}/task.json",
                    timeout=scenario["timeout_s"] * 4 + 120)
            finally:
                if arm_stem:
                    end_arm_recording(runner, arm_stem, run_dir)
            if result.returncode not in (0, 3):
                raise RuntimeError(f"Navigation task failed to run:\n{result.stdout}\n{result.stderr}")
        elif mission_steps:
            if not plant:
                runner.unity("scenario_contacts_reset")
            # Unity's arm recorder gives the physical checks (panel ground clearance, base tilt,
            # watchdog) for the whole mission; it writes under the arm qualification directory.
            arm_stem = None if plant else f"mission-{stamp}-{name}".replace("_", "-")  # [A-Za-z0-9-] only
            if arm_stem:
                runner.unity("arm_test_record", "--name", arm_stem)
            drives = sum("navigate" in step for step in scenario["steps"])
            try:
                result, contact_cancel_s = run_task(
                    runner, plant, "ros2 run mobile_manipulator_navigation mission_scenario_task "
                    f"--scenario {name} --output {WORKSPACE}/{run_dir}/task.json "
                    f"--footprint-mode {'dynamic' if mode == 'dynamic' else 'profiles'}",
                    timeout=scenario["timeout_s"] * drives * 4 + 600)
            finally:
                if arm_stem:
                    end_arm_recording(runner, arm_stem, run_dir)
            if result.returncode not in (0, 3):
                raise RuntimeError(f"Mission task failed to run:\n{result.stdout}\n{result.stderr}")
        else:
            raise RuntimeError(f"Unsupported task {scenario['task']}")
    finally:
        if plant:  # before the stops: what died under the run, and Nav2's console output beside the plant's
            deaths = stack_process_deaths(runner, moveit=bool(mission_steps))
            runner.ros("cp /tmp/mm_nav.log " + f"{WORKSPACE}/{run_dir}/nav.log", check=False)
        runner.stop("bag", ["[r]os2 bag record"])
        if mission_steps:
            runner.ros("cp /tmp/mm_moveit.log " + f"{WORKSPACE}/{run_dir}/moveit.log", check=False)
            runner.stop("moveit", MOVEIT_PROCESSES)
        if plant:
            # Nav2 first, then the stack: the bridge writes the run's ground truth as it stops.
            runner.stop("nav", NAV_PROCESSES)
            stack.stop()
            contacts = plant_stack.truth_summary(stack.truth())
        elif navigating:
            contacts = runner.unity("scenario_contacts")
            if scenario.get("movers"):
                movers = runner.unity("scenario_movers")["movers"]
            runner.wait_until_stopped()
        if not plant and (scenario.get("obstacles") or scenario.get("movers")):
            runner.unity("scenario_obstacle_clear")
        if mode == "dynamic":
            # The node writes its timing and publish statistics when it shuts down (a plant run stopped it above).
            if not plant:
                runner.stop("nav", NAV_PROCESSES)
            stats = runner.ros("cat /tmp/mm_dynamic_footprint_stats.json", check=False)
            footprint_stats = json.loads(stats.stdout) if stats.returncode == 0 and stats.stdout.strip() else None
        if wholebody:
            # The MPC writes its per-stage timing summary when it shuts down.
            runner.stop("nav", NAV_PROCESSES)
            stats = runner.ros(f"cat {MPC_STATS}", check=False)
            mpc_stats = json.loads(stats.stdout) if stats.returncode == 0 and stats.stdout.strip() else None
            if mpc_stats is None:
                print(f"   WARNING: wholebody_mpc wrote no timing summary to {MPC_STATS}", flush=True)
    clearance = measure_clearance_3d(runner, name, run_dir) if clearance_3d and navigating else {}
    task = json.loads((ROOT / run_dir / "task.json").read_text())
    if "preflight_failed" in task:
        raise RuntimeError(f"Navigation preflight failed: {task['preflight_failed']}")
    arm_physical = None
    if mission and (ROOT / run_dir / "arm.csv.gz").exists():
        # The analyzer expects an action record next to the recording (B5 has no reconfigure steps).
        (ROOT / run_dir / "arm.json").write_text(json.dumps({
            "status": 4 if task["status"] == "succeeded" else 6, "error_code": 0 if task["status"] == "succeeded" else 1,
            "hold_max_error": [s["result"].get("hold_error_rad") for s in task.get("steps", [])
                               if s["type"] == "reconfigure" and isinstance(s.get("result"), dict)] or [0.0],
            "disturbance": "mission"}) + "\n")
        arm_physical = analyze_arm(ROOT / run_dir / "arm.csv.gz")
    woke = host_last_wake()
    oom_kills_after = container_oom_kills(runner)
    if None not in (oom_kills_before, oom_kills_after) and oom_kills_after > oom_kills_before:
        print(f"   WARNING: the container killed {oom_kills_after - oom_kills_before} process(es) "
              "for lack of memory during this run", flush=True)
    summary = {"scenario": scenario, **site_summary(spec), "footprint_polygon": spec["polygon"], "git": git_state(),
               "machine": machine_context(runner, probe_clock=not plant),
               "controller": controller, "references": args.references if wholebody else None,
               # B5 options given on the command line (the rest are wholebody_mpc.yaml's; "mpc" "options"
               # has the values the node used).
               "mpc_overrides": overrides if wholebody else None,
               "mpc_config_file": mpc_config_record(args.mpc_config) if wholebody else None,
               # --arm-pose: the scenario's arm_pose and footprint_profile above are this override.
               "arm_pose_override": args.arm_pose,
               "arm_gravity_feedforward": None if plant else args.arm_gravity_feedforward,
               "arm_motion_feedforward": None if plant else args.arm_motion_feedforward,
               "arm_setpoint_preview": None if plant else args.arm_setpoint_preview,
               "base_friction_feedforward": None if plant else args.base_friction_feedforward,
               "medium": medium_record(args.medium, args.medium_config, mpc_stats),
               "nav_launch_attempts": attempt,
               "global_obstacles": args.global_obstacles if navigating else None,
               # The collision monitor's slowdown zone as launched (the option, else the launch default: on for
               # B1-B4, every recorded baseline; off for B5 since Phase 4B-A).
               "slowdown_zone": effective_slowdown(args.slowdown_zone, wholebody) if navigating else None,
               "arm_control_restarts": arm_restarts,
               # The arm was left deflected (a contact) and a new Play epoch reset the scene.
               "recovered_by_new_epoch": recovered_by_new_epoch,
               "controller_log": runner.controller_log() if navigating and not wholebody else None,
               "contacts": contacts if navigating else None,
               "contact_cancel_s": contact_cancel_s,
               "footprint": {"mode": mode, "model": model, "nav2_profile": nav2_profile},
               "footprint_stats": footprint_stats,
               # B5: the MPC's timing summary, and the minimum 3D distance of the robot primitives to the
               # known boxes over the bag (negative: penetration; link and obstacle at the minimum).
               "mpc": mpc_stats,
               **clearance_summary(clearance),
               "movers": movers,
               "utc": stamp, "wall_seconds": round(time.monotonic() - started, 2),
               "host_woke_during_run": None if woke is None else woke > started_epoch,
               # Any process the kernel killed for memory (a Nav2 node, a task) invalidates the run.
               "container_oom_kills_during_run": None if None in (oom_kills_before, oom_kills_after)
               else oom_kills_after - oom_kills_before,
               "bag": f"{run_dir}/bag", "task": task, "arm_physical": arm_physical,
               "scene_source": args.scene_source if mission_steps else None, "octomap_check": octomap_check}
    if plant:
        # the measures shared with the in-process runs, in plant_campaign's keys (spec 3, design 5.3)
        summary.update(plant_summary_fields(contacts, task, deaths))
    (ROOT / run_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    if mission_steps:
        print(f"   mission {task['status']} in {task['total_time_s']} s (drives {task['drive_time_s']} s, "
              f"reconfigurations {task['reconfigure_time_s']} s)"
              + (f", failed at step {task['failed_step']}" if task["failed_step"] else ""), flush=True)
        for step in task["steps"]:
            if step["type"] == "navigate":
                print(f"   step {step['step']} drive {step['status']} in {step.get('time_s')} s, "
                      f"path {step.get('path_length_m')} m, min clearance "
                      f"{step.get('min_footprint_clearance_to_static_map_m')} m, profile {step['footprint_profile']}",
                      flush=True)
            else:
                r = step["result"]
                print(f"   step {step['step']} reconfigure {r.get('error_code')} "
                      f"(plan {r.get('planning_time_s')} s, motion {r.get('trajectory_duration_s')} s, "
                      f"clearance {r.get('min_planned_clearance_m')} m) -> {r.get('applied_footprint_profile')}",
                      flush=True)
        if arm_physical:
            print(f"   arm: panel bottom >= {arm_physical['min_panel_bottom_m']:.3f} m, tilt <= "
                  f"{arm_physical['max_base_tilt_degrees']:.2f} deg, path error <= "
                  f"{arm_physical['max_path_error_rad']:.3f} rad, checks "
                  f"{'pass' if arm_physical['passed'] else [k for k, v in arm_physical['checks'].items() if not v]}",
                  flush=True)
        print(mission_contact_line(contacts), flush=True)
    elif scenario["task"] == "compute_path":
        for planner, result in task["planners"].items():
            best = result["runs"][0]
            print(f"   {planner:10s} success={result['success_rate']:.2f} length={best['length_m']} m "
                  f"clearance={best['min_static_clearance_m']} m", flush=True)
    else:
        cross = task["cross_track_m"] or {}
        print(f"   {task['status']} in {task['time_s']} s, path {task['path_length_m']} m, "
              f"final error {task['final_position_error_m']} m / {task['final_yaw_error_rad']} rad, "
              f"cross-track p95 {cross.get('p95')} m, min clearance "
              f"{task['min_footprint_clearance_to_static_map_m']} m"
              + (f" (obstacles {task['min_footprint_clearance_to_obstacles_m']} m)"
                 if task.get("min_footprint_clearance_to_obstacles_m") is not None else "")
              + (f" (movers {task['min_footprint_clearance_to_movers_m']} m)"
                 if task.get("min_footprint_clearance_to_movers_m") is not None else "")
              + f", recoveries {task['recoveries']}, "
              f"monitor {len(task['collision_monitor_activations'])}, "
              f"lidar gaps>0.5s {task['lidar_gaps_over_0p5s']}", flush=True)
        if wholebody:
            total = ((mpc_stats or {}).get("total_s") or {})
            print(f"   controller wholebody: cpu {task['cpu_percent_of_core'].get('wholebody_mpc_node')} % "
                  f"of a core, MPC cycle p99 {total.get('p99', float('nan')) * 1e3:.1f} ms, "
                  f"deadline misses {(mpc_stats or {}).get('deadline_misses')}, "
                  f"near-misses {(mpc_stats or {}).get('near_misses')}, "
                  f"arm re-anchors {(mpc_stats or {}).get('arm_reanchors')}, arm reference offset p99 "
                  f"{((mpc_stats or {}).get('arm_reference_offset_rad') or {}).get('p99')} rad", flush=True)
            options = (mpc_stats or {}).get("options") or {}
            print(f"   slack gate {'on' if options.get('slack_gate', False) else 'off'}: "
                  f"holding cycles {(mpc_stats or {}).get('holding_cycles')} in "
                  f"{(mpc_stats or {}).get('holding_events')} holds, plans failing the gate "
                  f"{(mpc_stats or {}).get('gate_unsafe_cycles')}, largest slack beyond the current violation "
                  f"{(mpc_stats or {}).get('gate_max_excess_m')} m", flush=True)
            if (mpc_stats or {}).get("arm_trace"):
                lines = arm_trace.text(arm_trace.summarize(mpc_stats["arm_trace"])).splitlines()
                print("   arm trace (tools/arm_trace.py):", *("   " + line for line in lines), sep="\n", flush=True)
        else:
            log = summary["controller_log"]
            print(f"   controller {controller}: cpu {task['cpu_percent_of_core'].get('controller_server')} % "
                  f"of a core, loop-rate misses {log['loop_rate_misses']} "
                  f"(lowest {log['lowest_loop_rate_hz']} Hz), errors {log['errors']}", flush=True)
        print(contact_line(contacts), flush=True)
        for mover in movers or []:
            print(f"   mover {mover['name']}: triggered at t={mover['triggerTime']} s, walked {mover['walked']} m, "
                  f"waited {mover['blockedSeconds']} s for the robot", flush=True)
    if clearance.get("min_distance_m") is not None:
        print(f"   3D clearance {clearance['min_distance_m']} m ({clearance['link']} to {clearance['obstacle']}) "
              f"at t={clearance['time_s']} s", flush=True)
    if plant:
        return run_dir, plant_flagged(contacts)
    return run_dir, bool(contacts and contacts["contact"])


def begin_epoch(runner, name):
    """--new-epoch: one new Play epoch, opened on the scene of the first scenario."""
    resolved = runner.ros(spec_command(name), check=False)
    spec = last_json(resolved, f"scenario_spec {name}")
    if resolved.returncode:
        raise RuntimeError(f"Scenario {name} rejected: {spec}")
    runner.site = spec["site"]
    runner.new_epoch(scene=spec["scene"])


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("scenarios", nargs="*", help="scenario names (default: all)")
    parser.add_argument("--container", default=os.environ.get("MM_CONTAINER", "mm-motion-planning-ma-robot-sim-1"),
                        help="%(default)s by default: the container of the stack ($MM_CONTAINER when it is set, else "
                             "mm-motion-planning-ma-robot-sim-1)")
    parser.add_argument("--new-epoch", action="store_true",
                        help="restart Play and arm control before the first scenario")
    parser.add_argument("--repeats", type=int, default=3,
                        help="planner queries per planner (compute_path tasks)")
    parser.add_argument("--runs", type=int, default=1, help="runs per scenario")
    parser.add_argument("--sim", choices=("unity", "plant"), default="unity",
                        help="unity (default): Unity in Play; plant: the MuJoCo plant through the bridge, a fresh "
                             "plant stack per run, contacts counted not canceled (spec 3; B1-B4 on site V2)")
    parser.add_argument("--seed", type=int, default=1, help="--sim plant: the plant's seed (start perturbation, noise)")
    parser.add_argument("--real-time-factor", type=float, default=1.0,
                        help="--sim plant: the bridge's pacing against the wall clock")
    parser.add_argument("--out-root", default="experiment_runs",
                        help="the directory the run directories are made in, relative to the repository's root")
    parser.add_argument("--domain", type=int, default=None,
                        help="ROS_DOMAIN_ID for every container command (stacks side by side)")
    parser.add_argument("--site", default=DEFAULT_SITE,
                        help="with no scenario names: run every scenario of this site (default construction_site; "
                             "construction_site_v2 for the V2 scenarios); named scenarios run in their own site")
    parser.add_argument("--controller", choices=CONTROLLERS, default="rpp",
                        help="local controller for navigate_to_pose scenarios; wholebody is B5 (the whole-body MPC), "
                             "which also drives mission scenarios as one navigate task")
    parser.add_argument("--global-obstacles", choices=("persistent", "live", "static"), default="persistent",
                        help="lidar obstacles in the global costmap: persistent ones (default), all "
                             "(live, 10 s decay), or none (static, the Phase 1 baseline)")
    parser.add_argument("--static-global-costmap", action="store_const", dest="global_obstacles",
                        const="static", help="same as --global-obstacles static")
    parser.add_argument("--scene-source", choices=("known", "octomap"), default="known",
                        help="MoveIt collision world for mission scenarios: known geometry (default) or "
                             "the lidar Octomap (scenario boxes are then not given to MoveIt)")
    parser.add_argument("--footprint-mode", choices=("static", "profiles", "dynamic"), default=None,
                        help="footprint owner (ADR 0010): static (the launch profile stays; default "
                             "for navigate and plan-only scenarios), profiles (ReconfigurePanel, B3; "
                             "default for missions), or dynamic (dynamic_footprint_node, B4)")
    parser.add_argument("--footprint-model", choices=("mesh", "disc"), default="mesh",
                        help="dynamic footprint model (with --footprint-mode dynamic)")
    parser.add_argument("--footprint-profile", default=None,
                        help="Nav2 launch footprint in static mode instead of the scenario's profile, e.g. "
                             "base_only or home (the footprint strategies of the Phase 3 reproduction)")
    parser.add_argument("--references", choices=("none", "scripted"), default="none",
                        help="B5 panel references: none (default, unscripted) or scripted (the mission "
                             "scenario's reconfigure steps as references; the control row, directory suffix -ref)")
    parser.add_argument("--mpc-config", default=None,
                        help="--controller wholebody: a wholebody_mpc.yaml variant inside the repository (a relative "
                             "path is relative to the repository root) replacing the installed one (Phase 4B-B "
                             "campaigns); run directory suffix -cfg<stem>")
    parser.add_argument("--medium", choices=["none", "bezier"], default="none",
                        help="--controller wholebody: the medium layer above B5 (Phase 5A; bezier: F2, piecewise "
                             "Bezier; B5's reference_source becomes medium); run directory suffix -f2")
    parser.add_argument("--medium-config", default=None,
                        help="--medium bezier: a medium.yaml variant inside the repository (e.g. "
                             "ros2_ws/src/mobile_manipulator_medium/config/medium_4joint.yaml, the 4-joint option); run "
                             "directory suffix -mcfg<stem>")
    parser.add_argument("--arm-gravity-feedforward", action=argparse.BooleanOptionalAction, default=True,
                        help="Unity's arm gravity feedforward (default on since Phase 4B-B; --no-arm-gravity-feedforward "
                             "is the frozen arm of the recorded baselines); run directory suffix -gff when on")
    parser.add_argument("--arm-motion-feedforward", action=argparse.BooleanOptionalAction, default=True,
                        help="Unity's arm motion feedforward (Phase 4B-B, ADR 0014; default on since 2026-10-24); run "
                             "directory suffix -mff when on")
    parser.add_argument("--base-friction-feedforward", action=argparse.BooleanOptionalAction, default=True,
                        help="Unity's base breakaway friction feedforward (Phase 5A, default on; "
                             "--no-base-friction-feedforward is the base of every earlier run); run directory suffix "
                             "-bff when on")
    parser.add_argument("--arm-setpoint-preview", action=argparse.BooleanOptionalAction, default=False,
                        help="Unity's arm setpoint preview: each command carried to the end of the physics step "
                             "(Phase 4B-B, ADR 0014; off: it extrapolates past the MPC's re-plans, and B5 leads its "
                             "stream instead, arm_stream_lead_s); run directory suffix -spv when on")
    parser.add_argument("--mpc-rate-hz", type=float, default=DEFAULT_MPC_RATE_HZ,
                        help="--controller wholebody: MPC loop rate (default 50 since the Phase 4B-B re-freeze, 20 "
                             "before); every B5 run adds -<rate>hz to the run directory")
    parser.add_argument("--clearance-3d", action=argparse.BooleanOptionalAction, default=None,
                        help="score the minimum 3D clearance to the known boxes over the bag with clearance_3d "
                             "(default: for --controller wholebody only)")
    parser.add_argument("--plan-only", action="store_true",
                        help="run a navigate_to_pose or mission scenario as a compute_path task (planners "
                             "GridBased and Lattice) after the usual placement; run directory suffix -plan")
    parser.add_argument("--record-lidar", action="store_true",
                        help="also record /livox/lidar (large bags)")
    parser.add_argument("--arm-pose", choices=tuple(p for p in QUALIFIED_POSES if p in FOOTPRINT_POSES), default=None,
                        help="start in this qualified arm pose with the footprint profile of that name instead of "
                             "the scenario's arm_pose and footprint_profile, for any controller (e.g. B5 drives "
                             "overhead_course_nav from home); not for B3/B4 missions; run directory suffix -arm<pose>")
    parser.add_argument("--slowdown-zone", dest="slowdown_zone", choices=(True, False), default=None,
                        type=lambda v: {"true": True, "false": False}[v.lower()],
                        help="navigate and mission scenarios, any controller: true or false sets the collision "
                             "monitor's slowdown zone (navigation.launch.py slowdown_zone; stop zone and "
                             "FootprintApproach stay); unset: the launch default (on for B1-B4, off for B5); run "
                             "directory suffix -noslow (B1-B4 off) or -slow (B5 on)")
    parser.add_argument("--no-slowdown-zone", dest="slowdown_zone", action="store_const", const=False,
                        help="the same as --slowdown-zone false")
    parser.add_argument("--posture-mode", choices=("blend", "comfort_only", "none"), default=None,
                        help="--controller wholebody: the posture preference (default wholebody_mpc.yaml's, "
                             "blend); run directory suffix -posture<mode>")
    parser.add_argument("--comfort-pose", choices=("home", "carry"), default=None,
                        help="--controller wholebody: the comfort pose (default wholebody_mpc.yaml's, carry; the "
                             "recorded B5 used home, reproduced from the tag baselines-2026-10-13); "
                             "the pose must be in qualified_payload.json poses_rad; run directory suffix "
                             "-comfort<pose>")
    parser.add_argument("--clearance-weight", type=float, default=None,
                        help="--controller wholebody: weight of the optional clearance cost (default "
                             "wholebody_mpc.yaml's, 0 = off); run directory suffix -clear<W>")
    parser.add_argument("--no-slack-gate", dest="slack_gate", action="store_const", const=False, default=None,
                        help="--controller wholebody: execute every plan, also one that pushes deeper into an "
                             "obstacle (slack_gate:=false, as the recorded B5 did; the recorded B5 itself is reproduced "
                             "from the tag baselines-2026-10-13); run directory suffix -nogate")
    return parser


def list_command(site):
    """scenario_spec call listing the names of one site's scenarios."""
    return f"ros2 run mobile_manipulator_navigation scenario_spec --list --site {site}"


def main():
    args = build_parser().parse_args()

    check_plant_args(args)
    out_root(args)  # refused here, before anything is started
    keep_host_awake()
    runner = Runner(args.container)
    runner.domain = args.domain
    names = args.scenarios or json.loads(runner.ros(list_command(args.site)).stdout.strip().splitlines()[-1])
    if args.sim == "plant":
        pass  # every run starts its own plant stack
    elif args.new_epoch:
        begin_epoch(runner, names[0]) if names else runner.new_epoch()
    elif not runner.playing():
        sys.exit("Unity is not in Play; use --new-epoch")
    runs = [run_scenario(runner, name, args) for name in names for _ in range(args.runs)]
    print("Runs written:", *(run for run, _ in runs), sep="\n  ")
    touched = [run for run, contact in runs if contact]
    if touched:
        sys.exit(("Robot-environment contact or no finished plant ground truth in: " if args.sim == "plant"
                  else "Robot-environment contact in: ") + ", ".join(touched))


if __name__ == "__main__":
    main()
