"""Campaign revision Task 10: the fixed-margin configs of E3's sweep on the tilted cells are today's configs with the
one value changed (E3's own copies date from 2026-11-16: before 5B, 5C and the tilt seeds)."""
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIGS = ROOT / "docs/experiments/campaign-revision/configs"
B5 = ROOT / "ros2_ws/src/mobile_manipulator_mpc/config/wholebody_mpc.yaml"
MEDIUM = ROOT / "ros2_ws/src/mobile_manipulator_medium/config/medium.yaml"
MARGINS = {"040": 0.04, "030": 0.03, "020": 0.02}


def load(path):
    return yaml.safe_load(Path(path).read_text())


@pytest.mark.parametrize("tag", MARGINS)
def test_the_b5_copy_is_the_adopted_config_with_the_arm_and_panel_margin_changed(tag):
    copy, adopted = load(CONFIGS / f"b5_margin_{tag}.yaml"), load(B5)
    assert "margin_m" not in adopted["collision"]  # the adopted config leaves the 0.05 m default
    assert copy["collision"].pop("margin_m") == MARGINS[tag]
    assert copy == adopted


@pytest.mark.parametrize("tag", MARGINS)
def test_the_medium_copy_is_the_adopted_config_with_the_arm_and_panel_margin_changed(tag):
    copy, adopted = load(CONFIGS / f"medium_margin_{tag}.yaml"), load(MEDIUM)
    assert adopted["margins"]["arm"] == 0.05
    assert copy["margins"]["arm"] == MARGINS[tag]
    copy["margins"]["arm"] = 0.05
    assert copy == adopted
    assert copy["passage"]["tilt_seeds"]  # the tilted cells are passed with the tilt seeds (Task 7)


def test_the_sweep_script_runs_the_tilted_corpus_with_these_configs():
    script = (ROOT / "docs/experiments/campaign-revision/e3_tilt.sh").read_text()
    assert "docs/experiments/campaign-revision/corpus_tilt.json" in script
    assert "docs/experiments/campaign-revision/configs" in script
    assert "execution-fixes/configs" not in script
    sweep = script.split("  sweep)")[1].split("  control)")[0]
    assert "corpus_e3_tight" not in sweep and "${corpus}" in sweep


def test_the_control_stage_runs_two_of_e3s_cells_on_the_installed_configs():
    # review M8: E3's numbers date from 2026-11-18; a difference on the tilted cells is the tilt's only against the
    # same cells of E3 run on today's stack
    control = (ROOT / "docs/experiments/campaign-revision/e3_tilt.sh").read_text().split("  control)")[1]
    assert "docs/experiments/execution-fixes/corpus_e3_tight.json" in control
    assert "--cells e3_beam_straight_1,e3_gap_straight_1" in control
    assert "--tag m050" in control and "--row-trace" in control and "--mode realistic" in control
    assert "--b5-config" not in control and "--medium-config" not in control
    assert "e3_tilt/control" in control and "e3_tilt/sweep" not in control


def test_each_leg_records_what_it_ran_on_before_and_after():
    # review I2: nothing pins the binary under a sweep but a record of it; the commit, the tree's state and the
    # installed binary's hash go into the leg's directory on both sides of its runs
    script = (ROOT / "docs/experiments/campaign-revision/e3_tilt.sh").read_text()
    body = script.split("provenance() {")[1].split("\n}")[0]
    assert "git rev-parse HEAD" in body and "git status --porcelain" in body and "sha256sum" in body
    for stage in (script.split("  sweep)")[1].split("  control)")[0], script.split("  control)")[1]):
        assert stage.count("provenance ") == 2
        assert stage.index("provenance ") < stage.index("plant_campaign.py run") < stage.rindex("provenance ")
