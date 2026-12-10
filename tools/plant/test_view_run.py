"""Tests of view_run.py's pure parts (MuJoCo plant plan Task 9)."""
import json

import view_run as vr


def corpus(tmp_path):
    path = tmp_path / "corpus.json"
    path.write_text(json.dumps({"cells": [{"cell": "v2_door_105_nav", "scenario": "v2_door_105_nav", "bag": "runs/door/bag"},
                                          {"cell": "v2_door_then_beam_nav", "scenario": "v2_door_then_beam_nav", "bag": None}]}))
    return path


def test_live_takes_the_recorded_route_of_a_corpus_cell(tmp_path):
    # a straight start-goal line runs through walls (door_105: into the south wall): a cell's recorded route instead
    assert vr.route_source("v2_door_105_nav", None, False, corpus(tmp_path)) == ("runs/door/bag", "recorded")


def test_explicit_bag_or_straight_wins(tmp_path):
    assert vr.route_source("v2_door_105_nav", "my/bag", False, corpus(tmp_path)) == ("my/bag", "recorded")
    assert vr.route_source("v2_door_105_nav", None, True, corpus(tmp_path)) == ("", "straight")


def test_cells_without_a_recording_go_straight(tmp_path):
    assert vr.route_source("v2_door_then_beam_nav", None, False, corpus(tmp_path)) == ("", "straight")
    assert vr.route_source("v2_open_yard_nav", None, False, corpus(tmp_path)) == ("", "straight")


def test_scan_colours_follow_the_hit_classes():
    assert set(vr.CLASS_RGBA) == set(range(len(vr.ps.HIT_CLASSES)))
    assert vr.CLASS_RGBA[vr.ps.HIT_CLASSES.index("ground")] == vr.CLASS_COLOURS["ground"]


class StubClient:
    def __init__(self, frames):
        self.frames = list(frames)

    def next(self, timeout=None):
        return self.frames.pop(0) if self.frames else None


def test_session_hello_raises_on_an_error_event():
    # a failed reset (unknown scenario, a bag the server cannot find) must not leave the viewer waiting forever
    import pytest
    client = StubClient([(vr.ps.EVENT, {"event": "error", "reason": "no bag at experiment_runs/x"}, [])])
    with pytest.raises(RuntimeError, match="no bag"):
        vr.session_hello(client, timeout_s=1.0)


def test_session_hello_times_out_and_returns_the_hello():
    import pytest
    hello = {"schema": 1, "scenario": "v2_open_yard_nav"}
    assert vr.session_hello(StubClient([(vr.ps.STATE, {}, []), (vr.ps.HELLO, hello, [])]), timeout_s=1.0) == hello
    with pytest.raises(TimeoutError):
        vr.session_hello(StubClient([]), timeout_s=0.2)


def test_scene_places_moved_reserved_bodies():
    # needs mujoco: the host's .venv-plant (the container has none), run directly:
    #   .venv-plant/bin/python -c "import sys; sys.path.insert(0, 'tools/plant'); import test_view_run as t; t.test_scene_places_moved_reserved_bodies()"
    import pytest
    pytest.importorskip("mujoco")
    hello = {"boxes": [], "movers": [], "reserved": [{"name": "reserved/0", "size": [0.6, 0.6, 1.8]}]}
    scene = vr.Scene(hello)
    state = [0.0] * 9
    scene.apply(vr.ps.STATE, {"t": 0.1, "movers": [], "bodies": [["reserved/0", 2.0, -3.0, 0.5]]}, [state, state, [0.0] * 8])
    body = scene.data.body("reserved/0")
    assert abs(body.xpos[0] - 2.0) < 1e-9 and abs(body.xpos[1] + 3.0) < 1e-9


def test_parked_reserved_bodies_do_not_push_the_near_clip_away():
    # bodies parked 1 km out inflate the model's extent, and MuJoCo's clip planes scale with it: the near plane must
    # stay a few centimetres from the camera, or nothing near the robot is drawn
    import pytest
    pytest.importorskip("mujoco")
    model, _ = vr.build_scene({"boxes": [], "movers": [], "reserved": [{"name": "reserved/0", "size": [0.6, 0.6, 1.8]}]})
    assert model.vis.map.znear * model.stat.extent <= 0.1
    assert model.vis.map.zfar * model.stat.extent >= 150.0


def test_live_refuses_a_server_with_another_site(tmp_path):
    import pytest
    site = tmp_path / "site.xml"
    site.write_text('<mujoco>\n  <custom>\n    <text name="site_checksum" data="abc123"/>\n  </custom>\n</mujoco>\n')
    assert vr.site_checksum(site) == "abc123"
    vr.check_site({"site_checksum": "abc123"}, site)
    with pytest.raises(RuntimeError, match="site"):
        vr.check_site({"site_checksum": "other"}, site)


def test_a_hello_without_rpy_draws_as_before():
    # campaign revision Task 4 (the plan's Review Focus 5): every old log and every upright box has no "rpy"
    import math
    box = {"name": "post", "center": [1.0, 2.0, 1.0], "size": [0.2, 0.2, 2.0], "yaw": 0.5}
    assert vr.box_quat(box) == [math.cos(0.25), 0, 0, math.sin(0.25)]
    assert vr.box_quat(dict(box, yaw=0.0)) == [1.0, 0, 0, 0.0]


def test_a_tilted_box_is_drawn_tilted():
    # "rpy": [roll, pitch, yaw], fixed axes: R = Rz(yaw) Ry(pitch) Rx(roll)
    import math
    import pytest
    box = {"name": "beam", "center": [0.0, 0.0, 1.0], "size": [2.0, 0.2, 0.2], "yaw": 0.4, "rpy": [0.2, 0.3, 0.4]}
    w, x, y, z = vr.box_quat(box)
    assert w * w + x * x + y * y + z * z == pytest.approx(1.0, abs=1e-12)
    # the box's own x axis in the map frame, from the quaternion: the first column of Rz(0.4) Ry(0.3) Rx(0.2)
    axis = [1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)]
    assert axis == pytest.approx([math.cos(0.4) * math.cos(0.3), math.sin(0.4) * math.cos(0.3), -math.sin(0.3)], abs=1e-12)
    # and its z axis: the third column
    up = [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)]
    cr, sr, cp, sp, cy, sy = math.cos(0.2), math.sin(0.2), math.cos(0.3), math.sin(0.3), math.cos(0.4), math.sin(0.4)
    assert up == pytest.approx([cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr], abs=1e-12)
    # pitch alone: the +x end goes down
    w, x, y, z = vr.box_quat(dict(box, yaw=0.0, rpy=[0.0, 0.3, 0.0]))
    assert [w, x, y, z] == pytest.approx([math.cos(0.15), 0.0, math.sin(0.15), 0.0], abs=1e-15)


def test_the_scene_has_the_tilted_geom():
    # needs mujoco (the host's .venv-plant), as test_scene_places_moved_reserved_bodies
    import pytest
    pytest.importorskip("mujoco")
    hello = {"boxes": [{"name": "beam", "center": [0.0, -5.5, 1.6], "size": [0.2, 3.0, 0.2], "yaw": 0.0, "rpy": [0.15, 0.0, 0.0]},
                       {"name": "pallet", "center": [1.5, -7.6, 0.075], "size": [1.2, 0.8, 0.15], "yaw": 0.6}],
             "movers": [], "reserved": []}
    model, _ = vr.build_scene(hello)
    import math
    assert list(model.geom("scenario/beam").quat) == pytest.approx([math.cos(0.075), math.sin(0.075), 0.0, 0.0], abs=1e-12)
    assert list(model.geom("scenario/pallet").quat) == pytest.approx([math.cos(0.3), 0.0, 0.0, math.sin(0.3)], abs=1e-12)


def test_a_null_or_short_rpy_draws_by_the_yaw():
    # the second whole-branch review's M4: as the Unity viewer does
    upright = vr.box_quat({"yaw": 0.4})
    assert vr.box_quat({"yaw": 0.4, "rpy": None}) == upright
    assert vr.box_quat({"yaw": 0.4, "rpy": [0.1, 0.2]}) == upright
