"""Tests of stack_extremes.py (perception Task 6b: the stop check qualification's moments)."""
import math
import struct
import zlib

import plant_stream as ps
import stack_extremes as se


def write_log(path, states):
    """A run log of a Hello and one State per (t, x, y, yaw, arm speeds)."""
    raw = ps.encode(ps.HELLO, {"schema": 3}, [])
    for t, x, y, yaw, arm in states:
        true = [x, y, yaw] + [0.0] * 6
        raw += ps.encode(ps.STATE, {"t": t}, [true, true, [0.0, 0.0] + list(arm)])
    packed = zlib.compress(raw)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(b"MMRUNLG1" + struct.pack("<II", len(raw), len(packed)) + packed)


def drive(path, speeds, yaw_rates, arms):
    """A run that drives at speeds[k] and turns at yaw_rates[k] over step k (0.02 s), the arm at arms[k]."""
    x = y = yaw = 0.0
    states = [(0.0, x, y, yaw, [0.0] * 6)]
    for k, (v, w, arm) in enumerate(zip(speeds, yaw_rates, arms)):
        x += v * 0.02 * math.cos(yaw)
        y += v * 0.02 * math.sin(yaw)
        yaw += w * 0.02
        states.append((round(0.02 * (k + 1), 2), x, y, yaw, [arm, -arm / 2] + [0.0] * 4))
    write_log(path, states)


def test_moments_take_the_speed_and_the_yaw_rate_from_the_poses(tmp_path):
    log = tmp_path / "run" / "run.mmlog"
    drive(log, [0.3, 0.4], [0.0, 0.0], [0.1, 0.6])
    got = list(se.moments(log))
    assert len(got) == 2
    # the blocks are 32-bit floats
    assert got[1][0] == 0.04 and abs(got[1][1] - 0.4) < 1e-5 and abs(got[1][2]) < 1e-5 and abs(got[1][3] - 0.6) < 1e-6


def test_the_strongest_moment_passes_the_filters(tmp_path):
    # mutants caught: a filter ignored; the yaw rate's sign kept (a right turn passing no --min-yaw)
    log = tmp_path / "run" / "run.mmlog"
    drive(log, [0.45, 0.30, 0.20], [0.0, -0.2, 0.0], [0.1, 0.6, 0.6])
    assert se.strongest(log)[1] > 0.449  # the fastest base: the first step
    t, v, yaw_rate, arm = se.strongest(log, min_arm=0.5, min_yaw=0.15)
    assert t == 0.04 and abs(v - 0.30) < 1e-5 and yaw_rate < -0.19 and abs(arm - 0.6) < 1e-6
    assert se.strongest(log, min_arm=0.7) is None


def test_main_ranks_the_runs(tmp_path, capsys):
    drive(tmp_path / "a-lattice-s1" / "run.mmlog", [0.2], [0.0], [0.0])
    drive(tmp_path / "b-lattice-s2" / "run.mmlog", [0.4], [0.0], [0.0])
    drive(tmp_path / "c-s3" / "run.mmlog", [0.5], [0.0], [0.0])
    assert se.main([str(tmp_path), "--glob", "*lattice*"]) == 0
    lines = capsys.readouterr().out.splitlines()
    assert lines[0] == "2 runs pass the filters"
    assert lines[1].startswith("b-lattice-s2:") and lines[2].startswith("a-lattice-s1:")
