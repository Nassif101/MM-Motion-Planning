"""Spec 3 Task 3: the runner's plant backend (tools/plant_stack.py and run_nav_scenario.py --sim plant), without Docker.

Run in the container: python3 -m pytest tools/test_plant_stack.py
"""
import argparse
import json
import subprocess
import sys
import types

import pytest

sys.modules.setdefault("analyze_arm_qualification", types.SimpleNamespace(analyze=None))
import plant_stack  # noqa: E402
import run_nav_scenario as rns  # noqa: E402


class RecordingRunner:
    def __init__(self):
        self.started, self.stopped, self.scripts = [], [], []

    def start(self, name, command):
        self.started.append((name, command))

    def stop(self, name, patterns):
        self.stopped.append((name, tuple(patterns)))

    def ros(self, script, timeout=120, check=True):
        self.scripts.append(script)
        return subprocess.CompletedProcess(script, 0, "", "")


def test_start_launches_the_plant_stack_with_the_cell_and_seed(tmp_path):
    runner = RecordingRunner()
    stack = plant_stack.PlantStack(runner, "experiment_runs/x", "v2_open_yard_nav", 3, 1.0, False, root=tmp_path)
    stack.start()
    assert runner.stopped and runner.stopped[0][0] == "plant"  # leftovers of an interrupted run first
    assert len(runner.started) == 1
    name, command = runner.started[0]
    assert name == "plant"
    assert command.startswith("ros2 launch mobile_manipulator_plant_ros plant_stack.launch.py ")
    for part in ("cell:=v2_open_yard_nav", "seed:=3", "real_time_factor:=1.0",
                 "run_dir:=/workspaces/mm-motion-planning/experiment_runs/x", "arm_control:=false"):
        assert part in command.split()
    assert any("/odom" in script for script in runner.scripts)  # waits for the bridge's state


def test_truth_merges_the_shared_keys(tmp_path):
    run_dir = "experiment_runs/x"
    (tmp_path / run_dir).mkdir(parents=True)
    (tmp_path / run_dir / "plant_truth.json").write_text(json.dumps({
        "cell": "v2_open_yard_nav", "seed": 1, "finished": True, "plant_contacts": 2, "plant_substep_contacts": 9,
        "plant_min_clearance_m": 0.04, "plant_min_self_clearance_m": 0.16, "real_time_factor": 0.99,
        "max_lag_s": 0.02, "site_checksum": "sha256:abc", "start": [1, 2, 3], "scan_mode": "instant",
        "steps": 20000, "late_steps": 12, "stalls": 0, "profile": "/p/profile.yaml", "plant_profile": "mujoco-realistic",
        "real_time_factor_set": 1.0, "sim_time_s": 40.0, "host": "container-1", "first_contact_t": None,
        "plant_min_clearance_t": 12.3}))
    stack = plant_stack.PlantStack(RecordingRunner(), run_dir, "v2_open_yard_nav", 1, 1.0, False, root=tmp_path)
    truth = plant_stack.truth_summary(stack.truth())
    assert truth == {"plant_contacts": 2, "plant_substep_contacts": 9, "plant_min_clearance_m": 0.04,
                     "plant_min_self_clearance_m": 0.16, "real_time_factor": 0.99, "max_lag_s": 0.02,
                     "plant_truth_finished": True, "seed": 1, "site_checksum": "sha256:abc", "plant_start": [1, 2, 3],
                     "scan_mode": "instant", "bridge_steps": 20000, "late_steps": 12, "stalls": 0,
                     "cell": "v2_open_yard_nav", "profile": "/p/profile.yaml", "plant_profile": "mujoco-realistic",
                     "real_time_factor_set": 1.0, "sim_time_s": 40.0, "mover_status": None, "host": "container-1",
                     "first_contact_t": None, "plant_min_clearance_t": 12.3}


def test_a_missing_truth_file_is_reported_not_hidden(tmp_path):
    stack = plant_stack.PlantStack(RecordingRunner(), "experiment_runs/none", "c", 1, 1.0, False, root=tmp_path)
    assert plant_stack.truth_summary(stack.truth())["plant_truth_finished"] is None


def test_the_task_gives_reached_and_time():
    assert plant_stack.task_outcome({"status": "succeeded", "time_s": 31.5}) == {"reached": True, "time_s": 31.5}
    assert plant_stack.task_outcome({"status": "aborted", "time_s": 0.4}) == {"reached": False, "time_s": 0.4}
    assert plant_stack.task_outcome({"status": "succeeded", "total_time_s": 80.2}) == {"reached": True, "time_s": 80.2}


def plant_args(**overrides):
    values = dict(sim="plant", new_epoch=False, controller="dwb", site="construction_site_v2", seed=1, arm_pose=None,
                  domain=None, real_time_factor=1.0)
    values.update(overrides)
    return argparse.Namespace(**values)


@pytest.mark.parametrize("overrides", [{"new_epoch": True}, {"controller": "wholebody"},
                                       {"site": "construction_site"}, {"arm_pose": "vertical_carry"},
                                       {"sim": "unity", "domain": 3}, {"sim": "unity", "seed": 2},
                                       {"sim": "unity", "real_time_factor": 2.0}])
def test_plant_refuses_what_it_cannot_run(overrides):
    with pytest.raises(SystemExit):
        rns.check_plant_args(plant_args(**overrides))


def test_plant_accepts_b1_to_b4_on_site_v2():
    for controller in ("dwb", "mppi", "rpp"):
        rns.check_plant_args(plant_args(controller=controller))
    rns.check_plant_args(argparse.Namespace(sim="unity", new_epoch=True, controller="wholebody",
                                            site="construction_site", seed=1, arm_pose="home",
                                            domain=None, real_time_factor=1.0))  # Unity: not checked here
    rns.check_plant_args(plant_args(domain=3))


def test_plant_runs_are_named_by_simulator_and_seed():
    assert rns.plant_suffix(plant_args()) == "-plant"
    assert rns.plant_suffix(plant_args(seed=4)) == "-plant-s4"
    assert rns.plant_suffix(plant_args(sim="unity")) == ""


def test_the_domain_prefixes_every_container_command(monkeypatch):
    seen = []
    monkeypatch.setattr(rns.subprocess, "run", lambda command, **kwargs: seen.append(command)
                        or subprocess.CompletedProcess(command, 0, "", ""))
    runner = rns.Runner("container")
    runner.domain = 7
    runner.ros("ros2 topic list")
    assert "export ROS_DOMAIN_ID=7 && " in seen[-1][-1]
    runner.domain = None
    runner.ros("ros2 topic list")
    assert "ROS_DOMAIN_ID" not in seen[-1][-1]


def test_the_contact_line_reports_the_plants_ground_truth():
    line = rns.contact_line({"plant_contacts": 0, "plant_substep_contacts": 0, "plant_min_clearance_m": None,
                             "plant_min_self_clearance_m": 0.163, "real_time_factor": 0.9998, "max_lag_s": 0.017,
                             "late_steps": 3, "bridge_steps": 20000, "stalls": 0, "plant_truth_finished": True})
    assert line == ("   plant: contact ticks 0, substep contacts 0, min clearance None m, self 0.163 m; "
                    "real-time factor 0.9998, max lag 0.017 s, late steps 3 of 20000, stalls 0")
    assert rns.contact_line({"contact": False}) == "   no robot-environment contact"
    unity = rns.contact_line({"contact": True, "contacts": [
        {"robot": "panel", "other": "post", "maxPenetration": 0.01, "firstTime": 3.0}]})
    assert unity == "   CONTACT: panel with post, 0.01 m at t=3.0 s (1 pairs)"


def test_unitys_arm_feedforward_switches_do_not_name_plant_runs():
    args = argparse.Namespace(sim="plant", seed=1, arm_gravity_feedforward=True, arm_motion_feedforward=True,
                              arm_setpoint_preview=False, base_friction_feedforward=True)
    assert rns.unity_arm_suffix(args) == ""
    args.sim = "unity"
    assert rns.unity_arm_suffix(args) == "-gff-mff-bff"


def test_the_plant_summary_takes_the_truth_and_the_outcome():
    fields = rns.plant_summary_fields({"plant_contacts": 0, "cell": "c", "host": "container-1"},
                                      {"status": "succeeded", "time_s": 36.0})
    # host: the bridge's hostname, a string as plant_campaign writes it (the machine context stays under "machine")
    assert fields == {"sim": "plant", "plant_contacts": 0, "cell": "c", "host": "container-1", "reached": True,
                      "time_s": 36.0, "stack_process_deaths": None, "goal_rejected": False}  # Phase 6: the stack's faults


def test_a_failure_after_the_start_stops_nav2_and_the_stack(tmp_path):
    runner = RecordingRunner()
    with pytest.raises(RuntimeError, match="Nav2 failed"):
        with plant_stack.PlantScope(runner, [("nav", ["[n]av2"]), ("moveit", ["[m]ove_group"])]) as scope:
            stack = plant_stack.PlantStack(runner, "r", "c", 1, 1.0, False, root=tmp_path)
            scope.track(stack)
            stack.start()
            raise RuntimeError("Nav2 failed to start twice")
    names = [name for name, _ in runner.stopped]
    assert names == ["plant", "nav", "moveit", "plant"]  # leftovers at the start; then Nav2, MoveIt, the stack


def test_a_stack_stopped_by_its_run_is_not_stopped_again(tmp_path):
    runner = RecordingRunner()
    with plant_stack.PlantScope(runner, [("nav", ["[n]av2"])]) as scope:
        stack = plant_stack.PlantStack(runner, "r", "c", 1, 1.0, False, root=tmp_path)
        scope.track(stack)
        stack.start()
        stack.stop()
    assert [name for name, _ in runner.stopped] == ["plant", "plant"]


def test_a_scenario_from_another_site_is_refused_before_the_stack_starts():
    rns.check_plant_spec({"site": "construction_site_v2"})
    with pytest.raises(RuntimeError, match="site V2"):
        rns.check_plant_spec({"site": "construction_site"})


def test_a_run_without_a_finished_ground_truth_is_flagged():
    truth = plant_stack.truth_summary({})
    assert rns.contact_line(truth).startswith("   WARNING: no finished plant ground truth")
    assert rns.plant_flagged(truth)
    clean = {"plant_contacts": 0, "plant_truth_finished": True}
    assert not rns.plant_flagged(clean)
    assert rns.plant_flagged({"plant_contacts": 3, "plant_truth_finished": True})
    assert rns.plant_flagged({"plant_contacts": 0, "plant_substep_contacts": 2, "plant_truth_finished": True})


def test_stopping_keeps_the_bridge_log_with_the_run(tmp_path):
    runner = RecordingRunner()
    stack = plant_stack.PlantStack(runner, "experiment_runs/x", "c", 1, 1.0, False, root=tmp_path)
    stack.start()
    stack.stop()
    assert any("cp /tmp/mm_plant.log /workspaces/mm-motion-planning/experiment_runs/x/plant.log" in script
               for script in runner.scripts)


def test_the_movers_status_comes_from_the_truth():
    assert plant_stack.truth_summary({"movers": [{"name": "w1", "walked_m": 4.0}]})["mover_status"] == [
        {"name": "w1", "walked_m": 4.0}]  # the in-process summaries' key


def test_with_arm_control_the_stack_waits_for_the_arm_controllers(tmp_path):
    runner = RecordingRunner()
    stack = plant_stack.PlantStack(runner, "experiment_runs/x", "c", 1, 1.0, True, root=tmp_path)
    stack.start()
    assert "arm_control:=true" in runner.started[0][1].split()
    waits = [script for script in runner.scripts if "list_controllers" in script]
    assert waits and "arm_controller" in waits[0] and "arm_joint_state_broadcaster" in waits[0]


def test_the_mission_contact_line_takes_the_plants_ground_truth():
    plant = {"plant_contacts": 0, "plant_substep_contacts": 0, "plant_min_clearance_m": 0.1,
             "plant_min_self_clearance_m": 0.16, "real_time_factor": 1.0, "max_lag_s": 0.02, "late_steps": 0,
             "bridge_steps": 10, "stalls": 0, "plant_truth_finished": True}
    assert rns.mission_contact_line(plant) == rns.contact_line(plant)
    assert rns.mission_contact_line({"contact": False}) == "   no robot-environment contact"
    assert rns.mission_contact_line({"contact": True, "contacts": [
        {"robot": "panel", "other": "post", "maxPenetration": 0.01}]}) == "   CONTACT: panel with post, 0.01 m"


@pytest.mark.parametrize("line, active", [
    ("arm_controller              joint_trajectory_controller/JointTrajectoryController  active  ", True),
    ("arm_controller              joint_trajectory_controller/JointTrajectoryController  inactive", False),
    ("arm_controller              joint_trajectory_controller/JointTrajectoryController  unconfigured", False),
])
def test_the_controller_wait_matches_active_and_not_inactive(line, active):
    pattern = plant_stack.active_pattern("arm_controller")
    result = subprocess.run(["grep", "-Eq", pattern], input=line + "\n", text=True)
    assert (result.returncode == 0) == active


def test_starting_a_plant_stack_stops_any_other_arm_control_first(tmp_path):
    runner = RecordingRunner()
    plant_stack.PlantStack(runner, "r", "c", 1, 1.0, True, root=tmp_path).start()
    stopped = runner.stopped[0][1]
    for pattern in ("[r]os2_control_node", "[c]ontrol_description", "[c]ontroller_manager/spawner",
                    "[a]rm_recovery_supervisor"):
        assert pattern in stopped


class ContextRunner(RecordingRunner):
    def ros(self, script, timeout=120, check=True):
        self.scripts.append(script)
        out = "4\naarch64\nmax 100000\nmax\n8000000\nrmw_cyclonedds_cpp\n" if "nproc" in script else "2.0\n"
        return subprocess.CompletedProcess(script, 0, out, "")


def test_the_machine_context_asks_sysctl_only_on_macos(monkeypatch):
    calls = []
    monkeypatch.setattr(rns.subprocess, "run", lambda command, **kw: calls.append(command)
                        or subprocess.CompletedProcess(command, 0, "Apple M4\n", ""))
    monkeypatch.setattr(rns.sys, "platform", "linux")
    context = rns.machine_context(ContextRunner())
    assert not any(c and c[0] == "sysctl" for c in calls)  # the whole-branch review, C4: no sysctl off macOS
    assert "cpu" in context["host"]
    monkeypatch.setattr(rns.sys, "platform", "darwin")
    monkeypatch.setattr(rns.shutil, "which", lambda name: "/usr/sbin/sysctl")
    assert rns.machine_context(ContextRunner())["host"]["cpu"] == "Apple M4"


def test_a_plant_runs_context_skips_the_clock_probe():
    runner = ContextRunner()
    context = rns.machine_context(runner, probe_clock=False)  # the stack has stopped: nothing publishes /clock
    assert not any("/clock" in script for script in runner.scripts)
    assert context["real_time_factor"] is None


def test_a_truncated_truth_file_reads_as_missing(tmp_path):
    (tmp_path / "experiment_runs/x").mkdir(parents=True)
    (tmp_path / "experiment_runs/x/plant_truth.json").write_text('{"plant_contacts": 0, "fini')  # cut off mid-write
    stack = plant_stack.PlantStack(RecordingRunner(), "experiment_runs/x", "c", 1, 1.0, False, root=tmp_path)
    assert stack.truth() == {}  # flagged as no finished ground truth, not a crash
