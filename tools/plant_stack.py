"""The MuJoCo plant as the ROS stack's simulator for run_nav_scenario.py --sim plant (spec 3, design 5.3).

One plant stack per run: the bridge on the run's cell and seed plus the description launch
(mobile_manipulator_plant_ros plant_stack.launch.py). The bridge loads the scenario's obstacles and movers itself and
writes the run's ground truth to <run_dir>/plant_truth.json when it stops.
"""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = "/workspaces/mm-motion-planning"
# Everything plant_stack.launch.py starts, and any other arm control: a leftover Unity or mock ros2_control_node,
# description or recovery supervisor would put a second /controller_manager and /arm/robot_description beside the
# bridge's (the review of Task 4, I2; one stack per container). '[x]yz' so a pattern never matches the shell running it.
PLANT_PROCESSES = ["[p]lant_stack.launch.py", "[p]lant_bridge", "[r]obot_state_publisher",
                   "[s]tatic_transform_publisher", "[r]os2_control_node", "[c]ontrol_description",
                   "[c]ontroller_manager/spawner", "[a]rm_recovery_supervisor"]
# The keys the run summary takes from plant_truth.json (renamed where the summary already has the plain name).
TRUTH_KEYS = {"plant_contacts": "plant_contacts", "plant_substep_contacts": "plant_substep_contacts",
              "plant_min_clearance_m": "plant_min_clearance_m",
              "plant_min_self_clearance_m": "plant_min_self_clearance_m", "real_time_factor": "real_time_factor",
              "max_lag_s": "max_lag_s", "finished": "plant_truth_finished", "seed": "seed",
              "site_checksum": "site_checksum", "start": "plant_start", "scan_mode": "scan_mode",
              # the pacing: 2 ms steps, those more than 20 ms late, stalls (more than 0.1 s late; the pacer restarts
              # its schedule after one)
              "steps": "bridge_steps", "late_steps": "late_steps", "stalls": "stalls",
              # the run's identity as in-process summaries name it: profile the robot profile's path, plant_profile
              # the plant's mode; the set factor next to the achieved one (spec 5.6: a lowered factor is not a lag)
              "cell": "cell", "profile": "profile", "plant_profile": "plant_profile",
              "real_time_factor_set": "real_time_factor_set", "sim_time_s": "sim_time_s",
              # each mover's end state (name, position, walked_m, blocked_s, triggered, finished), in plant_campaign's key
              "movers": "mover_status",
              # the bridge's hostname (a string, as plant_campaign's), and when the first contact and the smallest
              # clearance happened (sim time: the record covers the stack's whole life, the task's window is in task)
              "host": "host", "first_contact_t": "first_contact_t", "plant_min_clearance_t": "plant_min_clearance_t"}


class PlantStack:
    def __init__(self, runner, run_dir, cell, seed, real_time_factor, arm_control, root=ROOT):
        self.runner, self.run_dir, self.cell, self.seed = runner, run_dir, cell, seed
        self.real_time_factor, self.arm_control, self.root = real_time_factor, arm_control, Path(root)
        self.running = False

    def start(self):
        """Start the stack on the cell and wait until the bridge publishes the robot's state."""
        self.runner.stop("plant", PLANT_PROCESSES)  # an interrupted run's stack
        self.running = True  # from here on a failure must stop it (PlantScope)
        self.runner.start("plant", "ros2 launch mobile_manipulator_plant_ros plant_stack.launch.py "
                          f"cell:={self.cell} seed:={self.seed} real_time_factor:={self.real_time_factor} "
                          f"run_dir:={WORKSPACE}/{self.run_dir} arm_control:={'true' if self.arm_control else 'false'}")
        self.runner.ros("for i in $(seq 1 60); do timeout 3 ros2 topic echo --once /odom >/dev/null 2>&1 && exit 0; "
                        "sleep 1; done; tail -30 /tmp/mm_plant.log; exit 1", timeout=120)
        if self.arm_control:  # the JTC holds the arm, as arm control did in Unity (spec 3, Task 4)
            self.runner.ros("for i in $(seq 1 60); do out=$(RCUTILS_COLORIZED_OUTPUT=0 timeout 5 "
                            "ros2 control list_controllers 2>/dev/null); "
                            f"echo \"$out\" | grep -Eq '{active_pattern('arm_controller')}' && "
                            f"echo \"$out\" | grep -Eq '{active_pattern('arm_joint_state_broadcaster')}' && exit 0; "
                            "sleep 1; done; tail -30 /tmp/mm_plant.log; exit 1", timeout=150)

    def stop(self):
        """Stop the stack; the bridge writes its ground truth on the way out. Its log goes with the run."""
        self.runner.stop("plant", PLANT_PROCESSES)
        self.running = False
        self.runner.ros(f"cp /tmp/mm_plant.log {WORKSPACE}/{self.run_dir}/plant.log", check=False)

    def truth(self):
        """plant_truth.json as the bridge wrote it ({} when it is missing: the summary shows that)."""
        path = self.root / self.run_dir / "plant_truth.json"
        try:  # a missing or cut-off record reads as none: the run is flagged, the runner goes on
            return json.loads(path.read_text())
        except (OSError, ValueError):
            return {}


class PlantScope:
    """Stops a run's processes and its plant stack however the run ends (the review of Tasks 1-3, I1): a run that
    fails after the stack started (the /odom wait, a check, Nav2 failing to start) must not leave the bridge stepping
    MuJoCo and casting scans on the host. `also_stop`: (name, patterns) pairs stopped first, Nav2 and MoveIt."""

    def __init__(self, runner, also_stop):
        self.runner, self.also_stop, self.stack = runner, also_stop, None

    def __enter__(self):
        return self

    def track(self, stack):
        self.stack = stack

    def __exit__(self, *exc):
        if self.stack is not None and self.stack.running:
            try:
                for name, patterns in self.also_stop:
                    self.runner.stop(name, patterns)
                self.stack.stop()
            except Exception as error:  # must not replace the run's own exception
                print(f"   WARNING: could not stop the plant stack: {error}", flush=True)
        return False


def active_pattern(controller):
    """An extended regex for `ros2 control list_controllers`' line of an active controller: its state column says
    active, not inactive (the review of Task 4, I1: 'arm_controller .*active' matched 'inactive')."""
    return f"^{controller} +[^ ]+ +active *$"


def truth_summary(truth):
    """The ground-truth keys of a run summary, in the in-process summaries' names (None where missing)."""
    return {name: truth.get(key) for key, name in TRUTH_KEYS.items()}


def task_outcome(task):
    """reached and time_s from a navigate task (time_s) or a mission task (total_time_s)."""
    return {"reached": task.get("status") == "succeeded", "time_s": task.get("time_s", task.get("total_time_s"))}
