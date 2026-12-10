"""Tests of visual_check.py's Unity capture on a fake runner (campaign revision, slice 1 review)."""
import pytest

import visual_check as vc


# --- campaign revision, slice 1 review (minor 4): Unity's scenario_obstacle is axis-aligned ---------------------------

class FakeRunner:
    """The runner's calls that reach Unity or the container, recorded; the scenario_spec answer is SPEC."""
    made = []
    spec = {}

    def __init__(self, *args, **kwargs):
        self.calls, self.site = [], None
        FakeRunner.made.append(self)

    def ros(self, command, **kwargs):
        import json
        import types
        return types.SimpleNamespace(stdout=json.dumps({"scenario": FakeRunner.spec}))

    def unity(self, *args, **kwargs):
        self.calls.append(args)

    def playing(self):
        return True

    def __getattr__(self, name):
        return lambda *args, **kwargs: "carry"


def fake_runner(monkeypatch, tools_dir, obstacles):
    import sys
    sys.path.insert(0, str(tools_dir))
    import run_nav_scenario
    FakeRunner.made, FakeRunner.spec = [], {"arm_pose": "carry", "obstacles": obstacles}
    monkeypatch.setattr(run_nav_scenario, "Runner", FakeRunner)
    return FakeRunner


def test_capture_unity_refuses_a_scenario_with_a_turned_obstacle(monkeypatch):
    fake = fake_runner(monkeypatch, vc.ROOT / "tools", [
        {"name": "pallet", "x": 1.5, "y": -7.6, "size_x": 1.2, "size_y": 0.8, "height": 0.15, "yaw": 0.6}])
    poses = [{"name": "p", "scenario": "tilt_fixture_nav", "pose": [0.0, 0.0, 0.0], "back": 3.0, "up": 2.0, "pitch": 20.0}]
    with pytest.raises(RuntimeError, match="turned obstacles"):
        vc.capture_unity(poses, vc.ROOT / "experiment_runs" / "never-written", "container")
    assert not any(call[0] == "scenario_obstacle" for call in fake.made[0].calls)
    assert ("editor_stop",) in fake.made[0].calls
