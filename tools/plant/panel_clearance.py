"""Phase 5B Task 12: the carried panel's clearance to a door's frame and its width across the door while the base
crosses, from a run log's true states, by forward kinematics of the plant's robot model (robots/mobile_manipulator/
robot.xml: body positions and orientations, slide and hinge joints) and the site's boxes (construction_site_v2.boxes.yaml).

The panel is the box geom robot/panel; distances are sampled on its surface (a grid of PANEL_GRID per face edge) to the
door's boxes (every box named <door>/proxy_*: two jambs and the header), so they are good to a few millimetres.

    python3 tools/plant/panel_clearance.py RUN_DIR [--door DoorR4Frame]
"""
import argparse
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
ROBOT_XML = ROOT / "ros2_ws/src/mobile_manipulator_plant/robots/mobile_manipulator/robot.xml"
BOXES_YAML = ROOT / "ros2_ws/src/mobile_manipulator_navigation/maps/construction_site_v2.boxes.yaml"
ARM_JOINTS = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
              "wrist_3_joint")  # the order of a State's q
PANEL_GEOM = "robot/panel"
PANEL_GRID = 25  # samples per face edge (5 cm on the 1.2 m panel)
NEAR_DOOR_M = 1.2  # the base within this of the door's centre is crossing it (the panel reaches 0.68 m behind the base)


def _vec(text, default):
    return np.array([float(v) for v in text.split()]) if text else np.array(default, dtype=float)


def _quat(text):
    """A rotation matrix from an MJCF quat (w x y z); identity when absent."""
    if not text:
        return np.eye(3)
    w, x, y, z = _vec(text, [1, 0, 0, 0])
    n = np.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _axis_rotation(axis, angle):
    a = axis / np.linalg.norm(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def load_robot(path=ROBOT_XML):
    """The body tree of robot.xml: for each body (pos, rotation, joints [(name, type, axis)], geoms, children)."""
    world = ET.parse(path).getroot().find("worldbody")

    def body(el):
        return {"pos": _vec(el.get("pos"), [0, 0, 0]), "rot": _quat(el.get("quat")),
                "joints": [(j.get("name"), j.get("type", "hinge"), _vec(j.get("axis"), [0, 0, 1]))
                           for j in el.findall("joint")],
                "geoms": [g for g in el.findall("geom")], "children": [body(c) for c in el.findall("body")]}

    return [body(b) for b in world.findall("body")]


def _find_geom(robot, values, name):
    """The world (rotation, centre, half sizes) of the box geom `name` with the joints at `values` (name -> value)."""
    def walk(b, R, p):
        p = p + R @ b["pos"]
        R = R @ b["rot"]
        for jname, jtype, axis in b["joints"]:
            v = values.get(jname, 0.0)
            if jtype == "slide":
                p = p + R @ (axis * v)
            else:
                R = R @ _axis_rotation(axis, v)
        for g in b["geoms"]:
            if g.get("name") == name:
                return R @ _quat(g.get("quat")), p + R @ _vec(g.get("pos"), [0, 0, 0]), _vec(g.get("size"), [0, 0, 0])
        for c in b["children"]:
            found = walk(c, R, p)
            if found is not None:
                return found
        return None

    for b in robot:
        found = walk(b, np.eye(3), np.zeros(3))
        if found is not None:
            return found
    raise ValueError(f"no geom {name} in the robot model")


def _box_surface(R, c, half, n):
    g = np.linspace(-1.0, 1.0, n)
    u, v = np.meshgrid(g, g)
    pts = []
    for axis in range(3):
        o = [a for a in range(3) if a != axis]
        for sign in (-1.0, 1.0):
            loc = np.zeros((u.size, 3))
            loc[:, axis] = sign * half[axis]
            loc[:, o[0]] = u.ravel() * half[o[0]]
            loc[:, o[1]] = v.ravel() * half[o[1]]
            pts.append(loc)
    return c + np.vstack(pts) @ R.T


def panel_points(robot, x, y, yaw, q, n=PANEL_GRID):
    """Points on the panel's surface (world) with the base at (x, y, yaw) and the arm at q (ARM_JOINTS order)."""
    values = {"base_x": x, "base_y": y, "base_yaw": yaw, **dict(zip(ARM_JOINTS, q))}
    R, c, half = _find_geom(robot, values, PANEL_GEOM)
    return _box_surface(R, c, half, n)


def load_boxes(prefix, path=BOXES_YAML):
    """The site boxes named <...>/<prefix>/proxy_*: (name, centre, half sizes, yaw)."""
    out = []
    for b in yaml.safe_load(Path(path).read_text())["boxes"]:
        parts = b["name"].split("/")
        if len(parts) >= 2 and parts[-2] == prefix:
            out.append((parts[-1], np.array(b["center"], float), np.array(b["size"], float) / 2, float(b.get("yaw", 0.0))))
    return out


def signed_distance(points, box):
    """Each point's signed distance to a yawed box (negative inside)."""
    _, c, half, yaw = box
    cs, sn = np.cos(yaw), np.sin(yaw)
    rel = points - c
    loc = np.stack([cs * rel[:, 0] + sn * rel[:, 1], -sn * rel[:, 0] + cs * rel[:, 1], rel[:, 2]], axis=1)
    d = np.abs(loc) - half
    return np.linalg.norm(np.maximum(d, 0.0), axis=1) + np.minimum(d.max(axis=1), 0.0)


def crossing(frames, door, robot=None, boxes_path=BOXES_YAML):
    """The panel against the door `door` (its proxy boxes) over the States with the base within NEAR_DOOR_M of the
    door's centre: clearance_m, the least distance to any of its boxes, and t, when; jamb_clearance_m, the least to
    its jambs (proxy_0, proxy_1); width_m, the panel's extent along the jamb-to-jamb line when the jamb clearance is
    least. None when the base never comes that near (or the door has no jambs)."""
    import medium_diag as md
    boxes = load_boxes(door, boxes_path)
    jambs = [b for b in boxes if b[0] in ("proxy_0", "proxy_1")]
    if len(jambs) != 2:
        return None
    centre = 0.5 * (jambs[0][1] + jambs[1][1])
    across = (jambs[1][1] - jambs[0][1])[:2]
    across = across / np.linalg.norm(across)
    robot = robot if robot is not None else load_robot()
    best = None
    for s in md.states(frames):
        if np.hypot(s["x"] - centre[0], s["y"] - centre[1]) > NEAR_DOOR_M:
            continue
        pts = panel_points(robot, s["x"], s["y"], s["yaw"], s["q"])
        d_all = min(signed_distance(pts, b).min() for b in boxes)
        d_jamb = min(signed_distance(pts, b).min() for b in jambs)
        proj = pts[:, :2] @ across
        if best is None:
            best = {"clearance_m": d_all, "t": s["t"], "jamb_clearance_m": d_jamb, "width_m": proj.max() - proj.min()}
        if d_all < best["clearance_m"]:
            best.update(clearance_m=d_all, t=s["t"])
        if d_jamb < best["jamb_clearance_m"]:
            best.update(jamb_clearance_m=d_jamb, width_m=proj.max() - proj.min())
    return best


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("run", help="a run directory (run.mmlog) or a run log")
    ap.add_argument("--door", default="DoorR4Frame")
    args = ap.parse_args(argv)
    import medium_diag as md
    path = Path(args.run)
    frames = md.frames_of(path / "run.mmlog" if path.is_dir() else path)
    print(json.dumps(crossing(frames, args.door)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
