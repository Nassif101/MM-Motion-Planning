"""Phase 6 Task 1: the run matrix derived from the final corpus (design 5.2 item 4, 5.3 to 5.7)."""
import json
import re
from pathlib import Path

import pytest

import run_matrix

ROOT = Path(__file__).resolve().parents[2]
CORPUS = json.loads((ROOT / run_matrix.CORPUS).read_text())
COMMITTED = json.loads((ROOT / "docs/experiments/phase6/run_matrix.json").read_text())
MATRIX = run_matrix.build(CORPUS, COMMITTED["profile"])  # the main-table profile is named at checkpoint 1
SETS = {s["name"]: s for s in MATRIX["run_sets"]}
CELLS = {c["cell"]: c for c in CORPUS["cells"]}
CORE_NAV = [c["cell"] for c in CORPUS["cells"] if c["set"] == "core" and "f2" in c["methods"]]
IN_PROCESS = [s for s in MATRIX["run_sets"] if s["method"] in ("f2", "b5", "f2_4joint")]


def of_set(name):
    return [c["cell"] for c in CORPUS["cells"] if c["set"] == name]


def flat(invocations):
    return [a for inv in invocations for a in inv]


def test_f2_and_b5_run_43_cells_and_no_mission():
    for name in ("f2_25_1_given", "f2_25_1_perc", "f2_50_4_perc", "b5_given", "b5_perc"):
        cells = SETS[name]["cells"]
        assert len(cells) == 43 and not [c for c in cells if c.endswith("_mission")], name


def test_b1_b2_run_20_cells_without_cut_in_and_walk_in():
    for name in ("b1", "b2"):
        cells = SETS[name]["cells"]
        assert len(cells) == 20
        assert "v2_worker_cuts_in_nav" not in cells and "v2_worker_walks_in_nav" not in cells


def test_b3_b4_run_the_three_missions_only():
    missions = ["v2_door_105_mission", "v2_through_building_mission", "v2_scaffold_tunnel_mission"]
    assert SETS["b3"]["cells"] == missions and SETS["b4"]["cells"] == missions


def test_f2_4joint_runs_the_two_tilted_cells():
    for name in ("f2_4joint_given", "f2_4joint_perc"):
        assert SETS[name]["cells"] == ["tilt_beam_nav", "tilt_gap_nav"]
        assert SETS[name]["medium_config"].endswith("medium_4joint.yaml")


def test_own_route_cells_get_no_routes_argument():
    for inv in run_matrix.invocations(SETS["f2_25_1_perc"], CORPUS, jobs=2):
        cells = inv[inv.index("--cells") + 1].split(",")
        routes = {CELLS[c]["routes"] for c in cells}
        assert len(routes) == 1
        assert ("--routes" in inv) == (routes == {"lattice"})
        if routes == {"lattice"}:
            assert inv[inv.index("--routes") + 1] == "lattice"
    own = [c for inv in run_matrix.invocations(SETS["f2_25_1_perc"], CORPUS, jobs=2) if "--routes" not in inv
           for c in inv[inv.index("--cells") + 1].split(",")]
    assert sorted(own) == sorted(of_set("tightness") + of_set("tilted"))


def test_no_yield_cells_get_their_own_invocation_with_the_flag():
    for name in ("f2_25_1_given", "b5_perc"):
        with_flag = [inv for inv in run_matrix.invocations(SETS[name], CORPUS, jobs=2) if "--movers-no-yield" in inv]
        assert len(with_flag) == 1
        assert with_flag[0][with_flag[0].index("--cells") + 1] == "v2_worker_cuts_in_nav,v2_worker_walks_in_nav"


def test_every_cell_of_a_run_set_is_in_exactly_one_invocation():
    for run_set in IN_PROCESS:
        cells = [c for inv in run_matrix.invocations(run_set, CORPUS, jobs=2) for c in inv[inv.index("--cells") + 1].split(",")]
        assert sorted(cells) == sorted(run_set["cells"]), run_set["name"]


def test_every_in_process_run_set_of_record_has_the_stop_check_but_a10_nostop():
    for run_set in IN_PROCESS:
        assert ("--stop-check" in run_set["options"]) == (not run_set["name"].endswith("a10_nostop")), run_set["name"]
        assert run_set["options"][:2] == ["--mode", "realistic"]


def test_given_has_no_lidar_and_perceived_has_lidar_and_decimation_100():
    for run_set in IN_PROCESS:
        options = run_set["options"]
        if run_set["condition"] == "given":
            assert "--lidar" not in options and "--perception" not in options, run_set["name"]
        else:
            assert run_set["condition"] == "perceived"
            assert options[options.index("--perception") + 1] == "perceived" and "--lidar" in options
            assert options[options.index("--scan-decimation") + 1] == "100"


def test_b5_run_sets_have_no_worker_policy_option():
    for run_set in IN_PROCESS:
        if run_set["method"] == "b5":
            args = flat(run_matrix.invocations(run_set, CORPUS, jobs=2))
            assert "--worker-policy" not in args and "--no-worker-policy" not in args
            assert args[args.index("--kinds") + 1] == "b5"


def test_every_run_set_name_is_unique_and_one_condition():
    names = [s["name"] for s in MATRIX["run_sets"]]
    assert len(names) == len(set(names))
    for run_set in MATRIX["run_sets"]:
        assert re.fullmatch(r"[a-z0-9_]+", run_set["name"])
        assert run_set["condition"] in ("given", "perceived", "ros")
        assert run_set["stage"] in ("s1", "final", "abl", "timing", "probe")
        assert len(run_set["cells"]) == len(set(run_set["cells"])) and run_set["cells"]


def test_every_ablation_holds_the_13_core_navigate_cells():
    assert len(CORE_NAV) == 13
    ablations = [s for s in MATRIX["run_sets"] if s["stage"] == "abl"]
    assert sorted(s["name"] for s in ablations) == [
        "a04_4joint", "a05_f1", "a05_f3", "a06_midstage", "a07_contact", "a08_osqp", "a09_h10", "a09_h30",
        "a10_nostop", "a11_nomodel", "a12_nopolicy", "a14_notilt"]
    for run_set in ablations:
        assert set(CORE_NAV) <= set(run_set["cells"]), run_set["name"]
        assert run_set["condition"] == "perceived" and run_set["seeds"] == 20


@pytest.mark.parametrize("name, sets", [
    ("a04_4joint", ["tightness", "low_passes"]),  # the tilted rows are final/f2_4joint_perc's
    ("a05_f1", ["tightness"]), ("a05_f3", ["tightness"]),
    ("a06_midstage", ["tightness", "tilted", "low_passes"]), ("a07_contact", ["tightness"]),
    ("a08_osqp", ["tightness"]), ("a09_h10", ["tightness", "workers"]), ("a09_h30", ["tightness", "workers"]),
    ("a10_nostop", ["workers", "unknown"]), ("a11_nomodel", ["tightness", "tilted"]),
    ("a12_nopolicy", ["workers"]), ("a14_notilt", ["tilted", "tightness", "low_passes"])])
def test_an_ablation_runs_its_named_sets_beside_the_core(name, sets):
    expected = set(CORE_NAV)
    for s in sets:
        expected |= set(of_set(s))
    assert set(SETS[name]["cells"]) == expected


def test_the_switch_of_each_ablation():
    def args(name):
        return flat(run_matrix.invocations(SETS[name], CORPUS, jobs=2))
    assert args("a11_nomodel")[args("a11_nomodel").index("--tracking-model") + 1] == "none"
    assert "--no-worker-policy" in args("a12_nopolicy")
    assert SETS["a14_notilt"]["medium_config"].endswith("configs/medium_notilt.yaml")
    assert SETS["a07_contact"]["medium_config"].endswith("configs/medium_contact.yaml")
    assert SETS["a05_f1"]["medium_config"].endswith("configs/medium_f1.yaml")
    assert SETS["a05_f3"]["medium_config"].endswith("configs/medium_f3.yaml")
    assert SETS["a06_midstage"]["b5_config"].endswith("configs/b5_midstage.yaml")
    assert SETS["a08_osqp"]["b5_config"].endswith("configs/b5_osqp.yaml")
    assert SETS["a09_h10"]["b5_config"].endswith("configs/b5_h10.yaml")
    assert SETS["a09_h30"]["b5_config"].endswith("configs/b5_h30.yaml")
    serial = args("t_a03_serial120")
    assert serial[serial.index("--iteration-budget") + 1] == "120"


def test_a_run_set_with_a_config_has_a_tag_without_hyphen():
    for run_set in IN_PROCESS:
        args = flat(run_matrix.invocations(run_set, CORPUS, jobs=2))
        if run_set["medium_config"] or run_set["b5_config"] or "--iteration-budget" in args:
            assert run_set["variant"] and "-" not in run_set["variant"], run_set["name"]
            assert args[args.index("--tag") + 1] == run_set["variant"]
        if run_set["medium_config"]:
            assert args[args.index("--medium-config") + 1] == run_set["medium_config"]
            assert (ROOT / run_set["medium_config"]).is_file(), run_set["medium_config"]
        if run_set["b5_config"]:
            assert args[args.index("--b5-config") + 1] == run_set["b5_config"]
            assert (ROOT / run_set["b5_config"]).is_file(), run_set["b5_config"]


def test_the_four_candidates_of_stage_1():
    configs = {"f2_25_1": None, "f2_25_4": "docs/experiments/phase6/configs/medium_ps4.yaml",
               "f2_50_1": "ros2_ws/src/mobile_manipulator_medium/config/medium_5hz.yaml",
               "f2_50_4": "docs/experiments/phase6/configs/medium_5hz_ps4.yaml"}
    for name, config in configs.items():
        for condition in ("given", "perc"):
            run_set = SETS[f"{name}_{condition}"]
            assert run_set["stage"] == "s1" and run_set["medium_config"] == config and run_set["seeds"] == 20
            timed = SETS[f"t_{name}_{condition}"]
            assert timed["stage"] == "timing" and timed["timing"] and timed["seeds"] == 5
            assert timed["medium_config"] == config and len(timed["cells"]) == 8
            assert timed["options"] == run_set["options"] + ["--profile-timing"]


def test_timing_run_sets_profile_and_the_others_do_not():
    for run_set in IN_PROCESS:
        assert ("--profile-timing" in run_set["options"]) == run_set["timing"] == (run_set["stage"] == "timing")


def test_the_timing_ablations_take_three_seeds_and_the_open_yard():
    for name in ("t_a04_4joint", "t_a06_midstage", "t_a07_contact", "t_a08_osqp", "t_a09_h10", "t_a09_h30",
                 "t_a10_nostop", "t_a14_notilt", "t_a03_serial120", "t_a05_f1", "t_a05_f3"):
        assert SETS[name]["seeds"] == 3 and {"v2_open_yard_nav", "v2_door_105_nav"} <= set(SETS[name]["cells"]), name
        assert set(SETS[name]["cells"]) <= set(run_matrix.TIMING_CELLS)


def test_the_probe_set():
    probe = SETS["probe_f2_perc"]
    assert probe["stage"] == "probe" and probe["condition"] == "perceived" and probe["seeds"] == 20
    assert probe["medium_config"] is None and len(probe["cells"]) == 11
    assert {"tilt_beam_nav", "tilt_gap_nav"} <= set(probe["cells"])


def test_seeds_and_jobs_reach_the_invocation():
    inv = run_matrix.invocations(SETS["f2_25_1_given"], CORPUS, jobs=6)[0]
    assert inv[0] == "run" and inv[inv.index("--corpus") + 1] == run_matrix.CORPUS
    assert inv[inv.index("--seeds") + 1] == "20" and inv[inv.index("--jobs") + 1] == "6"
    assert "--out" not in inv
    two = run_matrix.invocations(SETS["f2_25_1_given"], CORPUS, jobs=6, seeds=2)[0]
    assert two[two.index("--seeds") + 1] == "2"


def test_baseline_runs():
    runs = run_matrix.baseline_runs(SETS["b1"])
    assert len(runs) == 20 * 20 and runs[0] == {"cell": SETS["b1"]["cells"][0], "method": "b1", "seed": 1,
                                                "controller_args": ["--controller", "dwb"]}
    assert run_matrix.baseline_runs(SETS["b2"])[0]["controller_args"] == ["--controller", "mppi"]
    assert run_matrix.baseline_runs(SETS["b3"])[0]["controller_args"] == ["--controller", "rpp"]
    assert run_matrix.baseline_runs(SETS["b4"])[0]["controller_args"] == ["--controller", "rpp", "--footprint-mode", "dynamic"]
    assert len(run_matrix.baseline_runs(SETS["b4"], seeds=2)) == 3 * 2
    with pytest.raises(ValueError):
        run_matrix.baseline_runs(SETS["b5_given"])
    with pytest.raises(ValueError):
        run_matrix.invocations(SETS["b1"], CORPUS, jobs=1)


def test_the_committed_matrix_equals_build_of_the_committed_corpus():
    assert COMMITTED == json.loads(json.dumps(MATRIX))
    assert COMMITTED["tag"] == "pipeline-frozen-2026-12-11" and COMMITTED["profile"] in run_matrix.PROFILES


@pytest.mark.parametrize("profile", sorted(run_matrix.PROFILES))
def test_every_profile_builds_and_a3_runs_one_worker_at_the_profiles_rate(profile):
    # Task 1 review I1: A3 times the plans of the profile's rate (its fingerprints are checked against that rate's
    # four-worker candidate)
    matrix = run_matrix.build(CORPUS, profile)
    sets = {s["name"]: s for s in matrix["run_sets"]}
    serial = sets["t_a03_serial120"]
    hz5 = profile.startswith("50")
    assert serial["medium_config"] == ("ros2_ws/src/mobile_manipulator_medium/config/medium_5hz.yaml" if hz5 else None)
    assert serial["variant"] == ("hz5_ser120" if hz5 else "ser120")
    four = sets["a04_4joint"]["medium_config"]
    assert four.endswith("medium_4joint.yaml") if profile == "25_1" else four.startswith("docs/experiments/phase6/configs/medium_4joint_")
    for run_set in matrix["run_sets"]:
        if run_set["method"] in run_matrix.KINDS and run_set["stage"] == "abl":
            assert (run_set["medium_config"] is None) == (profile == "25_1" and run_set["name"] in
                                                         ("a06_midstage", "a08_osqp", "a09_h10", "a09_h30", "a10_nostop",
                                                          "a11_nomodel", "a12_nopolicy")), run_set["name"]


def test_the_campaign_tool_accepts_every_invocation(monkeypatch):
    # Task 1 review M6: each invocation through plant_campaign.py's own parser and runs_of: cells x seeds runs, no bag
    import sys
    sys.path.insert(0, str(ROOT / "tools/plant"))
    import plant_campaign as pc
    monkeypatch.chdir(ROOT)
    for run_set in IN_PROCESS:
        names = []
        for invocation in run_matrix.invocations(run_set, CORPUS, jobs=1):
            runs = pc.runs_for(pc.build_parser().parse_args(invocation + ["--out", "x"]))
            assert not [r for r in runs if "--bag" in r["args"]]
            names += [r["name"] for r in runs]
        assert len(names) == len(set(names)) == len(run_set["cells"]) * run_set["seeds"], run_set["name"]

