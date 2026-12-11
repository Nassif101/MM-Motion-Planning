"""Phase 6 Task 7: the dry run's plan and its table commands."""
import dry_run
import run_matrix
import run_sets


def test_every_in_process_run_set_gets_few_cells_of_its_own():
    rows = dry_run.plan()
    names = [run_set["name"] for run_set, _ in rows]
    matrix = run_matrix.load()["run_sets"]
    assert names == [r["name"] for r in matrix if r["method"] not in run_matrix.CONTROLLERS]
    for run_set, cells in rows:
        assert cells and set(cells) <= set(run_set["cells"]) and len(set(cells)) == len(cells), run_set["name"]
        assert len(cells) <= (2 if run_set["timing"] else 3), run_set["name"]
        if dry_run.YARD in run_set["cells"]:
            assert cells[0] == dry_run.YARD, run_set["name"]


def test_an_ablation_runs_a_cell_of_the_set_its_switch_acts_in():
    sets = {entry["cell"]: entry["set"] for entry in run_sets.corpus()["cells"]}
    chosen = {run_set["name"]: {sets[cell] for cell in cells} for run_set, cells in dry_run.plan()}
    assert "tilted" in chosen["a14_notilt"] and "tilted" in chosen["t_a14_notilt"] and "tilted" in chosen["a11_nomodel"]
    assert "workers" in chosen["a12_nopolicy"] and "workers" in chosen["a10_nostop"] and "workers" in chosen["a09_h10"]
    # over the run sets every set of the corpus is run somewhere
    assert set().union(*chosen.values()) == {"core", "low_passes", "tightness", "workers", "unknown", "tilted"}


def test_the_table_commands_are_for_the_directories_that_are_there(tmp_path, monkeypatch):
    monkeypatch.setattr(dry_run, "ROOT", tmp_path)
    for name in ("s1/f2_25_1_given", "s1/f2_25_1_perc", "final/b5_given", "final/b5_perc", "abl/a14_notilt",
                 "timing/t_f2_25_1_perc", "final/b1"):
        (tmp_path / "runs" / name).mkdir(parents=True)
        (tmp_path / "runs" / name / "manifest.json").write_text("{}")
    commands = dry_run.table_commands("runs", "25_1")
    steps = [(c[0].rsplit("/", 1)[1], c[1]) for c in commands]
    assert steps == [("tables.py", "main"), ("tables.py", "pair"), ("tables.py", "pair"), ("tables.py", "candidates"),
                     ("tables.py", "tilt"), ("timing.py", "table")]  # no four-joint pair, no unpaired (no b2), no probe
    assert all("--allow-incomplete" in c for c in commands)
    assert commands[2][commands[2].index("--variant") + 1] == "runs/abl/a14_notilt"
    assert commands[-1][2:3] == ["runs/timing/t_f2_25_1_perc"] and "--allow-unpinned" in commands[-1]


def test_the_rehearsal_runs_every_cell_and_the_timing_run_sets_two():
    # the whole-branch review's I3: the reference host's rehearsal is every run set on every cell (design 5.2)
    for run_set, cells in dry_run.plan(all_cells=True):
        if run_set["timing"]:
            assert len(cells) <= 2, run_set["name"]
        else:
            assert cells == run_set["cells"], run_set["name"]


def test_the_run_commands_carry_the_seeds_the_pin_and_the_root():
    args = dry_run.parser().parse_args(["run", "--seeds", "2", "--all-cells", "--pin", "2-7", "--jobs", "6", "--out-root",
                                        "experiment_runs/phase6/rehearsal", "--baselines", "b1,b2,b3,b4"])
    commands = dry_run.run_commands(args)
    assert len(commands) == len(dry_run.plan())
    for run_set, command in commands:
        assert command[1:4] == ["tools/phase6/run_sets.py", "run", run_set["name"]]
        assert command[command.index("--seeds") + 1] == "2"
        assert command[command.index("--out-root") + 1] == "experiment_runs/phase6/rehearsal"
        if run_set["timing"]:
            assert command[command.index("--jobs") + 1] == "1" and command[command.index("--pin") + 1] == "2-7"
        else:
            assert command[command.index("--jobs") + 1] == "6" and "--pin" not in command
            assert command[command.index("--cells") + 1].split(",") == run_set["cells"]
    # every baseline on every cell of its run set: one call (the runner shares the stacks over the run sets in turn)
    assert [c[1:] for c in dry_run.baseline_commands(args)] == [
        ["tools/phase6/baseline_runner.py", "run", "b1", "b2", "b3", "b4", "--seeds", "2", "--out-root",
         "experiment_runs/phase6/rehearsal"]]


def test_the_dry_runs_baselines_run_one_cell_each():
    args = dry_run.parser().parse_args(["run"])
    assert [c[2:] for c in dry_run.baseline_commands(args)] == [
        ["run", "b1", "b2", "--seeds", "1", "--out-root", dry_run.OUT_ROOT, "--cells", dry_run.YARD]]
    args = dry_run.parser().parse_args(["run", "--baselines", "b1,b3,b4"])
    assert [c[2:] for c in dry_run.baseline_commands(args)] == [
        ["run", "b1", "--seeds", "1", "--out-root", dry_run.OUT_ROOT, "--cells", dry_run.YARD],
        ["run", "b3", "b4", "--seeds", "1", "--out-root", dry_run.OUT_ROOT, "--cells", "v2_door_105_mission"]]
    assert dry_run.baseline_commands(dry_run.parser().parse_args(["run", "--baselines", "none"])) == []


def test_the_run_stops_when_the_container_is_gone(monkeypatch, capsys):
    calls = []

    class Done:
        returncode = 3

    monkeypatch.setattr(dry_run.subprocess, "run", lambda command, cwd: calls.append(command) or Done())
    assert dry_run.main(["run"]) == 1
    assert len(calls) == 1 and "the container does not run" in capsys.readouterr().out
