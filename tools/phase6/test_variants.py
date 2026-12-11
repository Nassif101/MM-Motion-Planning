"""Phase 6 Task 1: a variant configuration differs from its base in the ablated keys only (design 3, 5.6)."""
import json
from pathlib import Path

import pytest
import yaml

import variants

ROOT = Path(__file__).resolve().parents[2]
SPECS = variants.specs()
PROFILE = json.loads((ROOT / "docs/experiments/phase6/run_matrix.json").read_text())["profile"]


def test_the_variant_files_of_the_default_profile():
    assert sorted(SPECS) == ["b5_h10.yaml", "b5_h30.yaml", "b5_midstage.yaml", "b5_osqp.yaml", "medium_5hz_ps4.yaml",
                             "medium_contact.yaml", "medium_f1.yaml", "medium_f3.yaml", "medium_notilt.yaml",
                             "medium_ps4.yaml"]
    assert SPECS["medium_ps4.yaml"] == (variants.MEDIUM, {"parallel_seeds": 4})
    assert SPECS["medium_5hz_ps4.yaml"] == (variants.MEDIUM_5HZ, {"parallel_seeds": 4})
    assert SPECS["medium_notilt.yaml"] == (variants.MEDIUM, {"passage.tilt_seeds": []})
    assert SPECS["medium_contact.yaml"] == (variants.MEDIUM, {"contact_points": True})
    assert SPECS["medium_f1.yaml"] == (variants.MEDIUM, {"bezier.segments": 50})
    assert SPECS["medium_f3.yaml"] == (variants.MEDIUM, {"bezier.degree": 5, "bezier.continuity": 4})
    assert SPECS["b5_midstage.yaml"] == (variants.B5, {"collision.midstage_rows": True})
    assert SPECS["b5_osqp.yaml"] == (variants.B5, {"solver.backend": "osqp"})
    assert SPECS["b5_h10.yaml"] == (variants.B5, {"horizon": 10})
    assert SPECS["b5_h30.yaml"] == (variants.B5, {"horizon": 30})


@pytest.mark.parametrize("name", sorted(SPECS))
def test_each_variant_differs_from_its_base_in_the_listed_keys_only(name):
    base, changes = SPECS[name]
    committed = ROOT / variants.CONFIGS / name
    assert variants.changed_keys(ROOT / base, committed) == set(changes)
    flat = variants.flatten(yaml.safe_load(committed.read_text()))
    for key, value in changes.items():
        assert flat[key] == value


def test_the_four_joint_profile_is_the_named_exception():
    four = ROOT / "ros2_ws/src/mobile_manipulator_medium/config/medium_4joint.yaml"
    assert variants.changed_keys(ROOT / variants.MEDIUM, four) == {"arm_joints", "bezier.segments", "passage.tilt_seeds"}


def test_the_shipped_5hz_profile_differs_in_rate_and_cap_only():
    keys = variants.changed_keys(ROOT / variants.MEDIUM, ROOT / variants.MEDIUM_5HZ)
    assert keys - {"margins.plan_extra_arm"} == {"rate_hz", "solve_cap_s"}  # plan_extra_arm: left out there, 0.0 here


def test_derive_replaces_a_nested_key_and_keeps_the_rest(tmp_path):
    base = tmp_path / "base.yaml"
    base.write_text("a: 1  # one\nb:\n  c: [1,\n      2]   # two lines\n  d: x\ne: true\n")
    out = tmp_path / "out.yaml"
    variants.derive(base, {"b.c": [], "e": False}, out)
    assert yaml.safe_load(out.read_text()) == {"a": 1, "b": {"c": [], "d": "x"}, "e": False}
    assert "a: 1  # one" in out.read_text()
    assert variants.changed_keys(base, out) == {"b.c", "e"}


def test_derive_adds_a_key_the_base_leaves_out(tmp_path):
    base = tmp_path / "base.yaml"
    base.write_text("a: 1\nb:\n  # a comment\n  d: x\ne: true\n")
    out = tmp_path / "out.yaml"
    variants.derive(base, {"b.c": True, "f": 2}, out)
    assert yaml.safe_load(out.read_text()) == {"a": 1, "b": {"c": True, "d": "x"}, "e": True, "f": 2}


def test_derive_refuses_a_change_that_changes_nothing(tmp_path):
    base = tmp_path / "base.yaml"
    base.write_text("a: 1\n")
    with pytest.raises(ValueError, match="a"):
        variants.derive(base, {"a": 1}, tmp_path / "out.yaml")


def test_derive_refuses_a_block_value(tmp_path):
    base = tmp_path / "base.yaml"
    base.write_text("a:\n  b: 1\n")
    with pytest.raises(ValueError):
        variants.derive(base, {"a": 2}, tmp_path / "out.yaml")


def test_the_committed_configurations_are_the_committed_matrixs_profiles(tmp_path):
    # Task 1 review I2: the matrix and the configurations are written together; a matrix rebuilt for another profile
    # with the old files beside it fails here
    specs = variants.specs(PROFILE)
    committed = sorted(p.name for p in (ROOT / variants.CONFIGS).glob("*.yaml"))
    assert committed == sorted(specs)
    for name, (base, changes) in specs.items():
        variants.derive(ROOT / base, changes, tmp_path / name)
        assert (tmp_path / name).read_text() == (ROOT / variants.CONFIGS / name).read_text(), name


@pytest.mark.parametrize("profile, extra", [("25_4", "medium_4joint_ps4.yaml"), ("50_1", "medium_4joint_hz5.yaml"),
                                            ("50_4", "medium_4joint_hz5ps4.yaml")])
def test_another_profile_derives_the_medium_ablations_from_its_configuration(profile, extra):
    specs = variants.specs(profile)
    assert specs["medium_notilt.yaml"][0] == variants.PROFILE_BASE[profile]
    assert specs["b5_h10.yaml"][0] == variants.B5 and extra in specs
    assert specs[extra] == (variants.MEDIUM_4JOINT, variants.PROFILE_KEYS[profile])

