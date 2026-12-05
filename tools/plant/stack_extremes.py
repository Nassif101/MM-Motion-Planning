"""The strongest moments of a corpus's closed loop, for the stop check's plant qualification (perception Task 6b).

For every run log (run.mmlog) under ROOT whose run directory matches --glob, per 50 Hz state after the first: the base's
measured forward speed and yaw rate, from the differences of successive true poses, and the arm reference's fastest
joint (the executed block's arm part). Per run, the state with the fastest base among those that pass the filters;
the runs ranked by it.

The qualification's moments (ros2_ws/src/mobile_manipulator_campaign/test/test_stop_check_qualification.cpp) were
chosen from the given ensembles' lattice runs with, from tools/plant:

    python3 stack_extremes.py ../../experiment_runs/perception/base_given --glob '*lattice*'
    python3 stack_extremes.py ../../experiment_runs/perception/base_given --glob '*lattice*' --min-arm 0.5
    python3 stack_extremes.py ../../experiment_runs/perception/base_given --glob '*lattice*' --min-arm 0.55 --min-yaw 0.15

and then confirmed on the live plant (the plant's own speed differs from the poses' differences by a few mm/s).
"""
import argparse
import math
import sys
from pathlib import Path

import plant_stream as ps


def moments(log_path):
    """(t, v, yaw rate, arm) per state after the first: v and the yaw rate from the true poses' differences, arm the
    executed block's fastest joint."""
    previous = None
    for kind, header, blocks in ps.RunLog(log_path).frames():
        if kind != ps.STATE:
            continue
        t, true, executed = header["t"], blocks[0], blocks[2]
        if previous is not None and t > previous[0]:
            dt = t - previous[0]
            x, y, yaw = previous[1][0], previous[1][1], previous[1][2]
            v = ((true[0] - x) * math.cos(yaw) + (true[1] - y) * math.sin(yaw)) / dt
            yaw_rate = math.remainder(true[2] - yaw, 2.0 * math.pi) / dt
            yield t, v, yaw_rate, max(abs(q) for q in executed[2:])
        previous = (t, true)


def strongest(log_path, min_arm=0.0, min_yaw=0.0, min_speed=-math.inf):
    """The moment with the fastest base among those with a joint at `min_arm` or more, a yaw rate of `min_yaw` or more
    in magnitude and a speed of `min_speed` or more; None when no state passes."""
    best = None
    for t, v, yaw_rate, arm in moments(log_path):
        if arm >= min_arm and abs(yaw_rate) >= min_yaw and v >= min_speed and (best is None or v > best[1]):
            best = (t, v, yaw_rate, arm)
    return best


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("root", type=Path)
    parser.add_argument("--glob", default="*", help="the run directories to read (default: all)")
    parser.add_argument("--min-arm", type=float, default=0.0)
    parser.add_argument("--min-yaw", type=float, default=0.0)
    parser.add_argument("--min-speed", type=float, default=-math.inf)
    parser.add_argument("--top", type=int, default=10)
    args = parser.parse_args(argv)
    rows = []
    for log in sorted(args.root.rglob(f"{args.glob}/run.mmlog")):
        best = strongest(log, args.min_arm, args.min_yaw, args.min_speed)
        if best is not None:
            rows.append((best, log.parent.name))
    rows.sort(key=lambda row: row[0][1], reverse=True)
    print(f"{len(rows)} runs pass the filters")
    for (t, v, yaw_rate, arm), name in rows[:args.top]:
        print(f"{name}: t {t:.2f} s, v {v:.3f} m/s, yaw rate {yaw_rate:.3f} rad/s, fastest joint {arm:.3f} rad/s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
