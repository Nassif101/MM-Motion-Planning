"""Campaign revision Task 10: the fixed-margin configs of E3's sweep on the tilted cells are the sweep's day's configs
with the one value changed (E3's own copies date from 2026-11-16: before 5B, 5C and the tilt seeds). The sweep ran on
2026-12-10; since then the copies are its record: their bytes are pinned, and they are held to the adopted files only
while those are still the sweep's (review M5: a later change of an adopted config is not a fault of the copies)."""
import hashlib
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIGS = ROOT / "docs/experiments/campaign-revision/configs"
B5 = ROOT / "ros2_ws/src/mobile_manipulator_mpc/config/wholebody_mpc.yaml"
MEDIUM = ROOT / "ros2_ws/src/mobile_manipulator_medium/config/medium.yaml"
MARGINS = {"040": 0.04, "030": 0.03, "020": 0.02}
# sha256 at the sweep (the runs' summaries record the same for the copies: b5_config_sha256, medium_config_sha256)
SWEEP = {"wholebody_mpc.yaml": "975b13b79fcf95957df86c8d2fc72fee45596aa2891e01c1299ba32d20d6e258",
         "medium.yaml": "998bee3d97e231e08a72c0129b50a0c9127436c8ebaf52c48de94bd8ad04e597",
         "b5_margin_040.yaml": "55b9d0c2822557341ac3bf12b76b680771aba1fcc164045fd7d748f9d648230e",
         "b5_margin_030.yaml": "693384526ef08ee6d1d137e2e6b5bac80e9f753b5357dd17c5578e99dd204e67",
         "b5_margin_020.yaml": "44359f01ff3a02591689231a2eb314bd82af1d91baab73079935927dbb907563",
         "medium_margin_040.yaml": "bfa0958cf431b853658b9df3884a190774d3ae8e301814c5bd5c7713054b3707",
         "medium_margin_030.yaml": "2a3cfba8b09631d9600c3abd31728c1bdc745f6f501a92f9319f6201e6365e11",
         "medium_margin_020.yaml": "59fce249a8e35aee6d616e80e64d1c087ddf30882c86ce9ad5f80967a3787a0f"}


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def adopted_as_at_the_sweep(path):
    if sha256(path) != SWEEP[Path(path).name]:
        pytest.skip(f"{Path(path).name} changed after the sweep: the copies are its record")


def load(path):
    return yaml.safe_load(Path(path).read_text())


@pytest.mark.parametrize("tag", MARGINS)
def test_the_b5_copy_is_the_adopted_config_with_the_arm_and_panel_margin_changed(tag):
    adopted_as_at_the_sweep(B5)
    copy, adopted = load(CONFIGS / f"b5_margin_{tag}.yaml"), load(B5)
    assert "margin_m" not in adopted["collision"]  # the adopted config leaves the 0.05 m default
    assert copy["collision"].pop("margin_m") == MARGINS[tag]
    assert copy == adopted


@pytest.mark.parametrize("tag", MARGINS)
def test_the_medium_copy_is_the_adopted_config_with_the_arm_and_panel_margin_changed(tag):
    adopted_as_at_the_sweep(MEDIUM)
    copy, adopted = load(CONFIGS / f"medium_margin_{tag}.yaml"), load(MEDIUM)
    assert adopted["margins"]["arm"] == 0.05
    assert copy["margins"]["arm"] == MARGINS[tag]
    copy["margins"]["arm"] = 0.05
    assert copy == adopted
    assert copy["passage"]["tilt_seeds"]  # the tilted cells are passed with the tilt seeds (Task 7)


@pytest.mark.parametrize("name", [n for n in SWEEP if "margin" in n])
def test_a_copy_is_the_file_the_sweep_ran_with(name):
    assert sha256(CONFIGS / name) == SWEEP[name]
    kind, _, tag = name[:-5].split("_")
    config = load(CONFIGS / name)
    assert (config["collision"]["margin_m"] if kind == "b5" else config["margins"]["arm"]) == MARGINS[tag]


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


def test_the_runs_use_the_container_whose_binary_is_recorded():
    # the second whole-branch review's I5: CONTAINER named the container of the recorded hash only; the runs went to
    # plant_campaign.py's default. A leg that does not exist writes no record
    script = (ROOT / "docs/experiments/campaign-revision/e3_tilt.sh").read_text()
    assert script.count("plant_campaign.py run") == 2
    for call in script.split("plant_campaign.py run")[1:]:
        assert '--container "${container}"' in call.split("\n    provenance")[0]
    sweep = script.split("  sweep)")[1].split("  control)")[0]
    assert sweep.index("leg: realistic | ideal\" >&2; exit 2") < sweep.index("provenance ")
