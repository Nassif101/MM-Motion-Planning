#!/usr/bin/env python3
"""Phase 6: the variant configuration files (design 3 and 5.6). A variant is a copy of a shipped configuration that
differs in the ablated keys only: the copy is made line by line (comments and every other value stay as written), and
the parsed result is checked against the base.

    python3 tools/phase6/variants.py write [--profile 25_1]   # docs/experiments/phase6/configs/*.yaml

The exception is the four-joint profile (medium_4joint.yaml, qualified in Phase 5A): it is used as shipped."""
import argparse
import json
import re
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIGS = "docs/experiments/phase6/configs"
MEDIUM = "ros2_ws/src/mobile_manipulator_medium/config/medium.yaml"
MEDIUM_5HZ = "ros2_ws/src/mobile_manipulator_medium/config/medium_5hz.yaml"
MEDIUM_4JOINT = "ros2_ws/src/mobile_manipulator_medium/config/medium_4joint.yaml"
B5 = "ros2_ws/src/mobile_manipulator_mpc/config/wholebody_mpc.yaml"
# The main-table profile's configuration (run_matrix.PROFILES) and the keys it differs from medium.yaml in.
PROFILE_BASE = {"25_1": MEDIUM, "25_4": f"{CONFIGS}/medium_ps4.yaml", "50_1": MEDIUM_5HZ, "50_4": f"{CONFIGS}/medium_5hz_ps4.yaml"}
PROFILE_KEYS = {"25_1": {}, "25_4": {"parallel_seeds": 4}, "50_1": {"rate_hz": 5.0, "solve_cap_s": 0.14},
                "50_4": {"rate_hz": 5.0, "solve_cap_s": 0.14, "parallel_seeds": 4}}
PROFILE_TAG = {"25_1": None, "25_4": "ps4", "50_1": "hz5", "50_4": "hz5ps4"}


def specs(profile="25_1"):
    """File name -> (base, changes) for a main-table profile: the two candidates' files, the medium layer's ablations
    derived from the profile's configuration, B5's from the shipped one."""
    base = PROFILE_BASE[profile]
    out = {"medium_ps4.yaml": (MEDIUM, {"parallel_seeds": 4}),
           "medium_5hz_ps4.yaml": (MEDIUM_5HZ, {"parallel_seeds": 4}),
           "medium_notilt.yaml": (base, {"passage.tilt_seeds": []}),
           "medium_contact.yaml": (base, {"contact_points": True}),
           "medium_f1.yaml": (base, {"bezier.segments": 50}),               # dense: one segment per 0.16 s sample
           "medium_f3.yaml": (base, {"bezier.degree": 5, "bezier.continuity": 4}),  # quintic C4: MINCO at fixed durations
           "b5_midstage.yaml": (B5, {"collision.midstage_rows": True}),
           "b5_osqp.yaml": (B5, {"solver.backend": "osqp"}),
           "b5_h10.yaml": (B5, {"horizon": 10}),
           "b5_h30.yaml": (B5, {"horizon": 30})}
    if PROFILE_KEYS[profile]:  # the four-joint profile on another rate or worker count
        out[f"medium_4joint_{PROFILE_TAG[profile]}.yaml"] = (MEDIUM_4JOINT, dict(PROFILE_KEYS[profile]))
    return out


def flatten(tree, prefix=""):
    """A parsed configuration as dotted key -> value (a list is a value)."""
    out = {}
    for key, value in (tree or {}).items():
        if isinstance(value, dict):
            out.update(flatten(value, f"{prefix}{key}."))
        else:
            out[f"{prefix}{key}"] = value
    return out


def changed_keys(base, variant):
    """The dotted keys in which two configuration files differ (a key one of them leaves out counts)."""
    a, b = flatten(yaml.safe_load(Path(base).read_text())), flatten(yaml.safe_load(Path(variant).read_text()))
    return {key for key in set(a) | set(b) if key not in a or key not in b or a[key] != b[key]}


def _indent(line):
    return len(line) - len(line.lstrip(" "))


def _is_content(line):
    return bool(line.strip()) and not line.lstrip().startswith("#")


def _code(line):
    """A line without its comment (no '#' stands inside a value of these files' flow lists)."""
    return re.sub(r"\s+#.*$", "", line.rstrip("\n")) if not line.lstrip().startswith("#") else ""


def _locate(lines, dotted):
    """Where a dotted key stands: (index of its line, its indentation), or (None, (index to insert at, indentation))
    when the last part is missing under an existing parent. ValueError for a missing parent."""
    parts = dotted.split(".")
    lo, hi, indent = 0, len(lines), 0
    for depth, part in enumerate(parts):
        found = next((i for i in range(lo, hi) if _is_content(lines[i]) and _indent(lines[i]) == indent
                      and re.match(rf"{re.escape(part)}\s*:", lines[i].lstrip())), None)
        last = depth == len(parts) - 1
        if found is None:
            if not last:
                raise ValueError(f"{dotted}: no {'.'.join(parts[:depth + 1])} in the base")
            return None, (hi if depth == 0 else lo, indent)
        if last:
            return found, indent
        end = next((i for i in range(found + 1, hi) if _is_content(lines[i]) and _indent(lines[i]) <= indent), hi)
        children = [i for i in range(found + 1, end) if _is_content(lines[i])]
        lo, hi, indent = found + 1, end, (_indent(lines[children[0]]) if children else indent + 2)
    raise AssertionError("unreachable")


def _value_end(lines, start):
    """One past the last line of the value that starts on line `start`: a scalar's line, or a flow list or mapping up
    to its closing bracket. ValueError for a block value (nothing after the colon)."""
    text = _code(lines[start]).split(":", 1)[1].strip()
    if not text:
        raise ValueError(f"{lines[start].strip()}: a block value is not replaced (name its keys)")
    depth, i = 0, start
    while True:
        code = _code(lines[i]) if i > start else text
        depth += sum(code.count(c) for c in "[{") - sum(code.count(c) for c in "]}")
        i += 1
        if depth <= 0 or i >= len(lines):
            return i


def derive(base, changes, out):
    """Writes `out`: the text of `base` with the dotted keys of `changes` set (a key the base leaves out is added under
    its parent). ValueError unless the parsed files then differ in exactly these keys, with these values."""
    base, out = Path(base), Path(out)
    lines = base.read_text().splitlines()
    for dotted, value in changes.items():
        text = f"{dotted.split('.')[-1]}: {json.dumps(value)}  # Phase 6 variant"
        found, where = _locate(lines, dotted)
        if found is None:
            at, indent = where
            lines.insert(at, " " * indent + text)
        else:
            lines[found:_value_end(lines, found)] = [" " * where + text]
    try:
        shown = base.resolve().relative_to(ROOT).as_posix()
    except ValueError:
        shown = base.name
    header = f"# Phase 6 variant of {shown}: {', '.join(changes)} (tools/phase6/variants.py; not edited by hand)"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text("\n".join([header] + lines) + "\n")
    differs = changed_keys(base, out)
    flat = flatten(yaml.safe_load(out.read_text()))
    wrong = sorted(differs ^ set(changes)) + sorted(k for k in changes if k in flat and flat[k] != changes[k])
    if wrong:
        out.unlink()
        raise ValueError(f"{out.name}: not the base with {', '.join(changes)} changed: {', '.join(wrong)}")


def write_all(profile="25_1"):
    """The files of specs(profile); the two candidates' files first (a profile's configuration may be one of them)."""
    for name, (base, changes) in specs(profile).items():
        derive(ROOT / base, changes, ROOT / CONFIGS / name)
        print(f"{CONFIGS}/{name}: {base} with {', '.join(changes)}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="step", required=True)
    w = sub.add_parser("write")
    w.add_argument("--profile", choices=sorted(PROFILE_BASE), default="25_1")
    args = ap.parse_args()
    write_all(args.profile)
    return 0


if __name__ == "__main__":
    sys.exit(main())
