"""Tests of panel_clearance.py (Phase 5B Task 12: the panel's clearance to a door's frame and its width across it)."""
import math
import struct
import zlib

import pytest

import panel_clearance as pc
import plant_stream as ps

CARRY = [0.0, 0.968, -1.735, 0.0, 0.767, 0.0]  # qualified_payload.json
VERTICAL_CARRY = [math.pi / 2, 0.0, 0.0, 0.0, math.pi / 2, 0.0]
BLEND = [0.48, 0.84, -1.42, 0.97, 1.65, 0.12]  # the posture the robot passed door B with (viewer session 2026-11-28)


def extents(points):
    return [(points[:, i].min(), points[:, i].max()) for i in range(3)]


def test_carry_panel_is_the_footprint_profiles_projection():
    # footprint_profiles.yaml's carry polygon (x -0.70..0.54, y +-0.62) is the panel's projection plus 0.02 m; its top
    # 1.32 m (the profile's comment)
    robot = pc.load_robot()
    (x0, x1), (y0, y1), (_, z1) = extents(pc.panel_points(robot, 0.0, 0.0, 0.0, CARRY))
    assert (x0, x1) == (pytest.approx(-0.68, abs=0.005), pytest.approx(0.52, abs=0.005))
    assert (y0, y1) == (pytest.approx(-0.60, abs=0.005), pytest.approx(0.60, abs=0.005))
    assert z1 == pytest.approx(1.32, abs=0.005)


def test_vertical_carry_panel_stays_within_the_wheels():
    # footprint_profiles.yaml: "panel vertical and aligned with the chassis X axis; width is set by the wheels" (+-0.385)
    robot = pc.load_robot()
    _, (y0, y1), _ = extents(pc.panel_points(robot, 0.0, 0.0, 0.0, VERTICAL_CARRY))
    assert -0.385 < y0 < y1 < 0.385
    _, (y0, y1), _ = extents(pc.panel_points(robot, 0.0, 0.0, 0.0, [-VERTICAL_CARRY[0]] + VERTICAL_CARRY[1:]))
    assert -0.385 < y0 < y1 < 0.385


def write_log(path, frames):
    raw = b"".join(frames)
    packed = zlib.compress(raw)
    path.write_bytes(b"MMRUNLG1" + struct.pack("<II", len(raw), len(packed)) + packed)
    return path


def through_door_b(tmp_path, q, name):
    """The base centred in door B (x 16.275), heading north, from y 4.4 to 6.8 at 0.2 m/s with the arm at q."""
    frames = [ps.encode(ps.HELLO, {"schema": 3}, [])]
    for k in range(121):
        t = round(0.1 * k, 6)
        frames.append(ps.encode(ps.STATE, {"t": t, "status": "ok", "fallback": "", "gate": [0.0, 0.0, 0]},
                                [[16.275, 4.4 + 0.02 * k, math.pi / 2] + list(q), [0.0] * 9, [0.0] * 8]))
    import medium_diag as md
    return md.frames_of(write_log(tmp_path / name, frames))


def test_crossing_door_b_upright_against_the_blend(tmp_path):
    # Measured 2026-11-28 with the base centred: vertical_carry clears its jamb by 0.28 m, the blend by 0.059 m (the
    # executed pass got 0.063 m); the blend's panel is about half a metre across the door, the upright one a few cm.
    up = pc.crossing(through_door_b(tmp_path, VERTICAL_CARRY, "a.mmlog"), "DoorFrame105")
    blend = pc.crossing(through_door_b(tmp_path, BLEND, "b.mmlog"), "DoorFrame105")
    assert up["clearance_m"] == pytest.approx(0.18, abs=0.01)  # its header (2.10 m) binds: the panel's top is 1.92 m
    assert up["jamb_clearance_m"] == pytest.approx(0.28, abs=0.01)
    assert blend["jamb_clearance_m"] == pytest.approx(0.059, abs=0.01)
    assert up["width_m"] < 0.1 < 0.4 < blend["width_m"] < 0.65


def test_crossing_without_the_base_near_the_door_is_none(tmp_path):
    frames = through_door_b(tmp_path, CARRY, "c.mmlog")
    assert pc.crossing(frames, "DoorR4Frame") is None  # R4's door is far from door B


def test_signed_distance_to_a_yawed_box():
    # a 2 x 0.2 x 1 m box turned 90 degrees (DoorSFrame's proxies are yawed): long along y, thin along x
    import numpy as np
    box = ("b", np.array([0.0, 0.0, 0.5]), np.array([1.0, 0.1, 0.5]), np.pi / 2)
    pts = np.array([[0.3, 0.0, 0.5], [0.0, 1.3, 0.5], [0.0, 0.0, 0.5], [0.05, 0.9, 0.5]])
    assert pc.signed_distance(pts, box) == pytest.approx([0.2, 0.3, -0.1, -0.05])
