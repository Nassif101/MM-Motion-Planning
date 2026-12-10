"""Tests of CP1's tables (E3 plan Task 5): fabricated records."""
import json
import random

import pytest

import margin_cp1 as cp


def record(run, e, kind="panel", la=0.5, regime="arm", history=True, e_true=None, **f):
    return {"run": run, "pair": "12|13|brace_left", "type": kind, "lookahead_s": la, "regime": regime,
            "features": {"v2": f.get("v2", 0.1), "w2": f.get("w2", 0.2), "qd2": f.get("qd2", 0.3)},
            "history": {"v2": 0.4, "w2": 0.5, "qd2": 0.6} if history else None,
            "e_track": e, "e_track_true": e if e_true is None else e_true, "e_state": 0.001, "e_lin": 0.0002,
            "e_total": 0.0003}


def test_compact_and_expand_keep_what_the_analysis_reads():
    r = record("a", 0.004, e_true=0.001)
    back = cp.expand("a", cp.compact(r))
    for key in ("run", "type", "lookahead_s", "regime", "features", "history", "e_track", "e_track_true", "e_state",
                "e_lin", "e_total"):
        assert back[key] == r[key], key
    assert cp.expand("a", cp.compact(record("a", 0.004, history=False)))["history"] is None


def test_per_run_summary_is_per_run_first_and_needs_rows_and_runs():
    # six runs of 30 rows with a per-run p95 of 1..6 mm; a seventh with 5 rows of 1 m must not count
    recs = [record(f"r{k}", 0.001 * k) for k in range(1, 7) for _ in range(30)] + [record("thin", 1.0)] * 5
    s = cp.per_run_summary(recs, "e_track")
    assert (s["n"], s["median"], s["min"], s["max"]) == (6, pytest.approx(0.0035), pytest.approx(0.001), pytest.approx(0.006))
    assert cp.per_run_summary(recs[:4 * 30], "e_track") is None          # four runs: unavailable
    by = cp.per_run_summary(recs, "e_track", by_regime=True)
    assert set(by) == {"arm"} and by["arm"]["n"] == 6


def data_of(n_runs=40, rows=300):
    rng = random.Random(3)
    data = {"tag": "m050", "runs": {}, "rows": {}, "dropped": {"not executed|5": 7, "first frame|1": 2}}
    for k in range(n_runs):
        run = f"e3_gap_{'straight' if k % 2 else 'turn'}_1-f2-realistic-m050-s{k}"
        data["runs"][run] = {"reached": k % 4 != 0, "geometry": "gap", "motion": "straight" if k % 2 else "turn"}
        recs = []
        for _ in range(rows):
            w2 = rng.uniform(0, 1)
            for la in cp.LOOKAHEADS:
                recs.append(record(run, la * (0.004 + 0.04 * w2 + rng.gauss(0, 0.001)), la=la, w2=w2, e_true=0.0005))
        data["rows"][run] = [cp.compact(r) for r in recs]
    return data


def test_run_sets_split_the_runs_by_outcome_and_motion():
    sets = cp.run_sets(data_of(n_runs=8, rows=1))
    assert len(sets["reached, all cells"]) == 6 and len(sets["did not reach"]) == 2
    assert len(sets["reached, straight cells"]) == 4 and len(sets["reached, turn cells"]) == 2
    assert sets["reached, gap"] == sets["reached, all cells"] and not sets["reached, beam"]


def test_the_report_states_size_predictability_and_the_denominators():
    text = cp.markdown(data_of())
    assert "40 runs, 30 reached" in text
    # e_track = la x (4 mm + 40 mm x w2): the per-run p95 is about 21 mm at 0.5 s and 4 mm at 0.1 s
    assert "Size holds (median over the runs that reached at least 5 mm) at: panel 0.2 s, panel 0.5 s, panel 1 s." in text
    row = next(l for l in text.splitlines() if l.startswith("| panel | 0.5 | e_track |"))
    assert "| yes |" in row                                              # a saving above 30 % on a w2-driven error
    flat = next(l for l in text.splitlines() if l.startswith("| panel | 0.5 | e_track_true |"))
    assert "| no |" in flat                                              # a constant error: nothing to save
    assert "| arm | 0.5 | e_track | - | - | - | - | - | unavailable | - | - | - |" in text
    assert "| not executed | 5 | 7 |" in text
    assert "| did not reach | panel | 0.5 |" in text


def test_the_decision_sections_use_only_the_runs_that_reached():
    # failed runs carry 1 m errors and their own feature range, and runs have unequal lengths: any of them leaking into
    # Regimes, Predictability, History or Linearization shows as a number of hundreds of mm
    data = data_of(n_runs=40, rows=300)
    for k, (run, meta) in enumerate(data["runs"].items()):
        if not meta["reached"]:
            data["rows"][run] = [cp.compact(record(run, 1.0, la=la, e_true=1.0, w2=5.0) | {"e_state": 1.0, "e_lin": 1.0,
                                                                                         "e_total": 1.0})
                                 for la in cp.LOOKAHEADS for _ in range(50 + 10 * k)]
    text = cp.markdown(data)
    decision = text[text.index("## Regimes (descriptive)"):text.index("## Rows left out")]
    assert "1000.0" not in decision
    size = text[:text.index("## Regimes (descriptive)")]
    assert "| did not reach | panel | 0.5 | 1000.0 |" in size        # reported apart, in Size only


def test_gather_refuses_mixed_route_conditions(tmp_path):
    # spec 2 Task 13 review I1: "-m050-s1" matches recorded and "-lattice-m050-s1" runs alike; pooling them would mix
    # two conditions in one statistic, so gather refuses before reading any log
    for name, routes in (("e3_beam_straight_1-f2-realistic-m050-s1", None),
                         ("e3_beam_straight_1-f2-realistic-lattice-m050-s1", "lattice")):
        d = tmp_path / name
        d.mkdir()
        (d / "summary.json").write_text(json.dumps({"reached": True} | ({"routes": routes} if routes else {})))
    with pytest.raises(ValueError, match="route conditions"):
        cp.gather(tmp_path, "m050", tmp_path / "out.pkl")



def test_a_tilted_cell_has_its_geometry_and_no_motion():
    # campaign revision Task 10: the tilted cells' runs go into the per-geometry groups (the sloping beam with the
    # beams, the leaning gap with the gaps); they are neither a straight nor a turn cell
    assert cp.cell_of("e3_gap_turn_2-f2-realistic-m050-s3") == ("gap", "turn")
    assert cp.cell_of("e3_beam_straight_1-f2-realistic-lattice-m030-s12") == ("beam", "straight")
    assert cp.cell_of("tilt_beam_nav-f2-realistic-m050-s1") == ("beam", None)
    assert cp.cell_of("tilt_gap_nav-f2-ideal-i050-s20") == ("gap", None)
    assert cp.cell_of("tilt_fixture_nav-f2-realistic-m050-s1") == (None, None)
    assert cp.cell_of("v2_open_yard_nav-f2-realistic-m050-s1") == (None, None)


def test_compact_keeps_the_rows_obstacle():
    # campaign revision Task 10 (review I1): a tilted cell's rows are against several obstacles (the lane walls, the
    # sloping beam, the leaning board); the report must be able to hold them apart
    r = record("a", 0.004)
    assert cp.expand("a", cp.compact(r))["obstacle"] == "brace_left"
    assert cp.expand("a", cp.compact(dict(r, pair="panel|tilt_beam_sloped_beam")))["obstacle"] == "tilt_beam_sloped_beam"
    old = cp.compact(r)[:14]  # a cache gathered before the obstacle was kept
    assert cp.expand("a", old)["obstacle"] is None and cp.expand("a", old)["e_track"] == 0.004


def test_the_report_takes_the_obstacles_to_report():
    data = data_of()
    for run, rows in data["rows"].items():  # as many rows against a wall, with ten times the error
        wall = [cp.compact(dict(cp.expand(run, row), pair="panel|lane_wall_south", e_track=10.0 * row[9])) for row in rows]
        data["rows"][run] = rows + wall
    pooled = cp.markdown(data)
    assert "Rows against every obstacle of the world" in pooled
    assert "Obstacle rows kept: " in pooled and "by obstacle: brace_left 48000, lane_wall_south 48000." in pooled
    assert "in the cache" not in pooled  # every row of the cache is kept: one count
    only = cp.markdown(data, obstacles=["brace_left"])
    assert "Rows against brace_left only" in only
    # the whole-branch review's M5: beside the rows kept, the counts of the whole cache are named as such
    assert only.split("## Size")[1] == cp.markdown(data_of()).split("## Size")[1].replace(
        "by obstacle: brace_left 48000.", "by obstacle: brace_left 48000; "
        "in the cache, kept or not: brace_left 48000, lane_wall_south 48000.")
    assert pooled.split("## Size")[1] != only.split("## Size")[1]
    with pytest.raises(ValueError):
        cp.markdown(data, obstacles=["sloped_beam"])  # no row against it: a misspelt name is refused
    with pytest.raises(ValueError):
        cp.markdown({**data, "rows": {run: [row[:14] for row in rows] for run, rows in data["rows"].items()}},
                    obstacles=["brace_left"])  # an old cache has no obstacle names


def test_gather_refuses_two_kinds_and_reads_the_tag_literally(tmp_path):
    # the second whole-branch review's I2 and M6: F2's and B5 alone's traced runs are not pooled; a tag is a name,
    # not a pattern
    for kind in ("f2", "b5"):
        d = tmp_path / f"e3_beam_straight_1-{kind}-realistic-m050-s1"
        d.mkdir()
        (d / "summary.json").write_text(json.dumps({"kind": kind, "reached": True}))
    with pytest.raises(ValueError, match="b5 and f2"):
        cp.gather(tmp_path, "m050", tmp_path / "out.pkl")
    assert cp.run_dirs(tmp_path, "m.50") == []
    assert len(cp.run_dirs(tmp_path, "m050")) == 2


def test_the_obstacle_names_may_be_given_with_spaces():
    assert cp.obstacle_names(" sloped_beam, leaning_board ") == ["sloped_beam", "leaning_board"]
    assert cp.obstacle_names(None) is None and cp.obstacle_names("") is None
