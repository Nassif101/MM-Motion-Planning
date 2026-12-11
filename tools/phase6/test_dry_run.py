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
    assert all(("--allow-incomplete" in c) == c[0].endswith("tables.py") for c in commands)
    assert commands[2][commands[2].index("--variant") + 1] == "runs/abl/a14_notilt"
    assert commands[-1][2:3] == ["runs/timing/t_f2_25_1_perc"] and "--allow-unpinned" in commands[-1]
