"""Tests of compare_lidar.py on synthetic point sets (MuJoCo plant plan Task 10)."""
import math

import numpy as np
import pytest

import compare_lidar as cl

EYE = np.eye(3).tolist()


def box(label, pos, half, yaw=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    return dict(kind="box", label=label, pos=list(pos), rot=[[c, -s, 0], [s, c, 0], [0, 0, 1]], size=list(half))


def cylinder(label, pos, radius, half_height):
    return dict(kind="cylinder", label=label, pos=list(pos), rot=EYE, size=[radius, half_height, 0.0])


def test_class_fractions():
    fractions = cl.class_fractions(np.array(["ground", "ground", "ground", "site"]))
    assert fractions["ground"] == pytest.approx(0.75) and fractions["site"] == pytest.approx(0.25)
    assert fractions["robot"] == 0.0 and fractions["panel"] == 0.0
    assert sum(fractions.values()) == pytest.approx(1.0)


def test_label_unity_points():
    wall = box("site", (5.0, 0.0, 1.0), (0.1, 2.0, 1.0), yaw=0.3)
    wheel = cylinder("robot", (0.3, 0.3, 0.15), 0.15, 0.05)
    panel = box("panel", (0.0, 0.0, 1.2), (0.4, 0.3, 0.01))
    face = np.array([5.0, 0.0, 1.0]) + 0.11 * np.array([math.cos(0.3), math.sin(0.3), 0.0])  # 1 cm off the face
    points = np.array([face,
                       [9.0, 9.0, 0.01],     # the ground, far from any box
                       [0.3, 0.46, 0.15],    # 1 cm off the wheel's rim
                       [0.1, 0.1, 1.22],     # 1 cm above the panel
                       [3.0, 3.0, 2.0],      # nothing within the tolerance
                       [5.0, 0.0, 2.02]])    # 2 cm above the wall's top: the wall, nearer than nothing else
    labels = cl.label_unity_points(points, [wall], [wheel, panel], tol=0.03)
    assert labels.tolist() == ["site", "ground", "robot", "panel", "other", "site"]


def test_label_unity_points_takes_the_nearest():
    # a point 1 cm above the ground and 2.5 cm from a box's face: the ground is nearer
    low = box("site", (0.0, 0.0, 0.5), (0.5, 0.5, 0.5))
    assert cl.label_unity_points(np.array([[0.525, 0.0, 0.01]]), [low], [], tol=0.03).tolist() == ["ground"]


def pose_set(lidar, labels, base_offset=(0.24, 0.0, 0.5)):
    lidar = np.asarray(lidar, dtype=float)
    return dict(lidar=lidar, base=lidar + np.asarray(base_offset), labels=np.asarray(labels), scans=1)


def test_compare_flags_fraction_gap():
    ground = [[5.0, 0.1 * i, -0.5] for i in range(50)]  # -5.7 deg: inside the field of view
    walls = [[6.0, 0.1 * i, 0.5] for i in range(50)]
    self_hits = [[-1.0, 0.05 * i, 0.3] for i in range(10)]
    unity = {"open": pose_set(ground + walls + self_hits, ["ground"] * 50 + ["site"] * 50 + ["robot"] * 10)}
    same = cl.compare(unity, {"open": pose_set(ground + walls + self_hits, ["ground"] * 50 + ["site"] * 50 + ["robot"] * 10)})
    row = same["open"]
    assert row["fractions_pass"] and row["self_hit_jaccard"] == pytest.approx(1.0) and row["pass"]
    assert row["min_range_violations"] == {"unity": 0, "plant": 0} and row["blind_zone_violations"] == {"unity": 0, "plant": 0}

    tilted = cl.compare(unity, {"open": pose_set(ground[:20] + walls + walls[:30] + self_hits,
                                                 ["ground"] * 20 + ["site"] * 80 + ["robot"] * 10)})["open"]
    assert not tilted["fractions_pass"] and not tilted["pass"]
    assert tilted["fraction_gap_pp"]["ground"] == pytest.approx(-100 * 30 / 110)


def test_compare_counts_range_and_blind_zone_violations():
    ok = [[3.0, 0.0, 0.0]] * 4
    near = [[0.05, 0.0, 0.0]]                                                    # inside the 0.1 m minimum range
    steep = [[math.cos(math.radians(70)), 0.0, math.sin(math.radians(70))]]      # above the 52 deg field of view
    unity = {"p": pose_set(ok + near + steep, ["site"] * 6)}
    plant = {"p": pose_set(ok + [[0.0, 0.0, 0.0]], ["site"] * 5)}                # a zero point is "no return"
    row = cl.compare(unity, plant)["p"]
    assert row["min_range_violations"] == {"unity": 1, "plant": 0}
    assert row["blind_zone_violations"] == {"unity": 1, "plant": 0}
    assert not row["pass"]


def test_load_unity_moves_the_robot_to_unitys_pose(tmp_path):
    # the plant stands at x 0, Unity 5 mm further and turned 0.01 rad: a point on Unity's robot is still the robot
    def pose(x, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([[c, -s, 0, x], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], float)
    base_p, base_u = pose(0.0, 0.0), pose(0.005, 0.01)
    lidar_in_base = pose(0.24, 0.0)
    lidar_in_base[2, 3] = 0.5
    header = {"base": base_p.tolist(), "prims": [box("panel", (-0.5, 0.0, 1.2), (0.4, 0.3, 0.01)),
                                                 box("site", (6.0, 0.0, 1.0), (0.1, 2.0, 1.0))]}
    # Unity's panel top at (-0.5, 0, 1.21) in its base frame; the wall face at x 5.9 in the world; a miss
    panel_base = np.array([-0.5, 0.0, 1.21, 1.0])
    to_lidar = np.linalg.inv(base_u @ lidar_in_base)
    points = [(np.linalg.inv(lidar_in_base) @ panel_base)[:3], (to_lidar @ np.array([5.9, 0.3, 1.0, 1.0]))[:3], [0.0, 0.0, 0.0]]
    np.savez(tmp_path / "unity.npz", points=np.array(points, np.float32), counts=np.array([3]), base=base_u,
             lidar_in_base=lidar_in_base, q=np.zeros(6), frame="livox_frame")
    pose_set, _ = cl.load_unity(tmp_path / "unity.npz", header)
    assert pose_set["labels"].tolist() == ["panel", "site", "other"]
    assert np.allclose(pose_set["base"][0], panel_base[:3], atol=1e-6)


def test_both_simulators_are_labelled_alike():
    # range noise (sigma 2 cm) puts points beyond 3 cm of their surface: the plant's true labels against Unity's
    # proximity labels would bias the fractions, so both get proximity labels with a 4-sigma tolerance
    wall = box("site", (5.0, 0.0, 1.0), (0.1, 2.0, 1.0))
    noisy = np.array([[4.84, 0.0, 1.0], [4.95, 0.5, 1.2]])  # 6 cm and 5 cm off the face (3 sigma, 2.5 sigma)
    assert cl.TOL_M == pytest.approx(4 * 0.02)
    assert cl.label_unity_points(noisy, [wall], [], tol=cl.TOL_M).tolist() == ["site", "site"]
    header = {"base": np.eye(4).tolist(), "lidar_in_base": np.eye(4).tolist(), "prims": [wall]}
    labelled = cl.relabel(dict(lidar=noisy, base=noisy, labels=np.array(["site", "site"]), scans=1), header, np.eye(4))
    assert labelled["labels"].tolist() == ["site", "site"] and labelled["true_labels"].tolist() == ["site", "site"]


def test_load_unity_takes_the_urdf_mount_without_static_tf(tmp_path):
    # the runner starts no robot_state_publisher: no /tf_static in the bag, so the export stores NaN and the URDF's mount
    # (the plant's header, generated from the same URDF) places the lidar
    mount = np.eye(4)
    mount[:3, 3] = [0.24, 0.0, 0.5]
    header = {"base": np.eye(4).tolist(), "lidar_in_base": mount.tolist(), "prims": [box("site", (6.0, 0.0, 1.0), (0.1, 2.0, 1.0))]}
    np.savez(tmp_path / "unity.npz", points=np.array([[5.9 - 0.24, 0.0, 0.5]], np.float32), counts=np.array([1]), base=np.eye(4),
             lidar_in_base=np.full((4, 4), np.nan), q=np.zeros(6), frame="livox_frame")
    pose_set, _ = cl.load_unity(tmp_path / "unity.npz", header)
    assert pose_set["labels"].tolist() == ["site"] and np.allclose(pose_set["base"][0], [5.9, 0.0, 1.0])


def test_compare_gates_points_on_geometry_only_one_simulator_has():
    # a box only Unity has: its points label "other" (both simulators are labelled against the plant's primitives), so
    # "other" is gated too (0.0 / 0.0 at every recorded pose)
    walls = [[6.0, 0.05 * i, 0.5] for i in range(96)]
    extra = [[3.0, 0.05 * i, 0.5] for i in range(4)]
    unity = {"p": pose_set(walls + extra, ["site"] * 96 + ["other"] * 4)}
    plant = {"p": pose_set(walls + walls[:4], ["site"] * 100)}
    row = cl.compare(unity, plant)["p"]
    assert all(abs(row["fraction_gap_pp"][c]) <= 5 for c in ("site", "ground", "robot", "panel", "scenario"))
    assert not row["fractions_pass"] and not row["pass"]


def test_self_hit_threshold_is_above_the_noise_floor():
    # CP4 (user, 2026-11-07): Jaccard >= 0.8 (Unity's own half-against-half floor 0.79; a 3 cm mount error gives 0.77)
    ground = [[5.0, 0.01 * i, -0.5] for i in range(1000)]
    robot_u = [[-1.0, 0.1 * i, 0.3] for i in range(10)]          # 10 voxels
    robot_p = robot_u[:8] + [[-1.0, 2.0, 0.3]]                    # 8 shared + 1 of its own: 8 / 11 = 0.73
    unity = {"p": pose_set(ground + robot_u, ["ground"] * 1000 + ["robot"] * 10)}
    plant = {"p": pose_set(ground + robot_p, ["ground"] * 1000 + ["robot"] * 9)}
    row = cl.compare(unity, plant)["p"]
    assert cl.JACCARD_MIN == 0.8
    assert row["fractions_pass"] and row["self_hit_jaccard"] == pytest.approx(8 / 11) and not row["pass"]


def test_record_stops_play_when_its_setup_fails(monkeypatch, tmp_path):
    # the fanless host: a failed recording must never leave Unity in Play
    import sys
    import types
    calls = []

    class Runner:
        site = ""
        def __init__(self, container): pass
        def stop(self, *a): calls.append("stop")
        def playing(self): return True
        def ensure_scene(self, *a): raise RuntimeError("scene switch failed")
        def unity(self, cmd, *a, **k): calls.append(cmd)

    fake = types.ModuleType("run_nav_scenario")
    fake.Runner, fake.NAV_PROCESSES, fake.ARM_PROCESSES = Runner, [], []
    fake.last_json = fake.spec_command = fake.check_upright_obstacles = None
    monkeypatch.setitem(sys.modules, "run_nav_scenario", fake)
    import pytest
    with pytest.raises(RuntimeError, match="scene switch failed"):
        cl.record(cl.ROOT / "experiment_runs" / "x")
    assert "editor_stop" in calls


def _plant_log(path, base, lidar_in_base, q, prims, points, classes):
    import json as _json
    import struct
    import zlib
    sys_path = str(cl.Path(cl.__file__).parent)
    import sys
    sys.path.insert(0, sys_path)
    import plant_stream as ps
    hello = ps.encode(ps.HELLO, {"schema": 1, "base": base, "lidar_in_base": lidar_in_base, "q": q, "prims": prims}, [])
    scan = ps.encode(ps.SCAN, {"scan": 0}, [list(np.asarray(points).ravel()), list(classes)])
    raw = hello + scan
    packed = zlib.compress(raw)
    path.write_bytes(b"MMRUNLG1" + struct.pack("<II", len(raw), len(packed)) + packed)


def test_compare_dir_fails_an_arm_gap_and_writes_no_nan(monkeypatch, tmp_path):
    eye = np.eye(4).tolist()
    mount = np.eye(4)
    mount[:3, 3] = [0.24, 0.0, 0.5]
    wall = box("site", (6.0, 0.0, 1.0), (0.1, 2.0, 1.0))
    pts = [[5.9 - 0.24, 0.1 * i, 0.5] for i in range(20)]
    d = tmp_path / "f"
    d.mkdir()
    _plant_log(d / "plant.mmlog", eye, mount.tolist(), [0.0] * 6, [wall], pts, [0] * 20)  # class 0: site
    np.savez(d / "unity.npz", points=np.array(pts, np.float32), counts=np.array([20]), base=np.eye(4),
             lidar_in_base=np.full((4, 4), np.nan), q=np.array([0.0, 0.02, 0, 0, 0, 0]), frame="livox_frame")
    monkeypatch.setattr(cl, "fixtures", lambda: [{"name": "f"}])
    rows = cl.compare_dir(tmp_path)
    assert rows["f"]["arm_gap_rad"] == pytest.approx(0.02, abs=1e-6)
    assert not rows["f"]["pass"]  # the arms differed by 20 mrad: not the same scene
    text = (tmp_path / "comparison.json").read_text()
    assert "NaN" not in text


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


def test_record_refuses_a_scenario_with_a_turned_obstacle(monkeypatch):
    fake = fake_runner(monkeypatch, cl.ROOT / "tools", [
        {"name": "beam", "x": 0.0, "y": 0.0, "size_x": 0.2, "size_y": 3.0, "height": 0.2, "z": 1.5, "roll": 0.15}])
    monkeypatch.setattr(cl, "fixtures", lambda: [{"name": "f", "scenario": "tilt_fixture_nav", "pose": [0.0, 0.0, 0.0]}])
    with pytest.raises(RuntimeError, match="turned obstacles"):
        cl.record(cl.ROOT / "experiment_runs" / "never-written")
    assert not any(call[0] == "scenario_obstacle" for call in fake.made[0].calls)  # refused before a box is placed
    assert ("editor_stop",) in fake.made[0].calls  # and Play is stopped all the same
