# Phase 6: the final run, the ablations, the timing (results)

Design: [the Phase 6 design](../../superpowers/specs/2026-12-10-phase6-final-evaluation-design.md).
Plan: [the Phase 6 plan](../../superpowers/plans/2026-12-11-phase6-final-evaluation.md).
Pipeline: the tag `pipeline-frozen-2026-12-11` (main d25901a7). Corpus:
[corpus_final.json](../campaign-revision/corpus_final.json) (46 cells, six sets).
Run matrix: [run_matrix.json](run_matrix.json) (`tools/phase6/run_matrix.py`); variant configurations:
[configs/](configs/) (`tools/phase6/variants.py`).

## Hosts

| Host | Role | Tables of record |
|---|---|---|
| MacBook Air M4 (fanless), macOS, Docker Desktop | the tools, the door missions' trial, the dry run, the Mac half of the host transfer check | none |
| Ryzen 7 7800X3D, native Linux boot, Docker Engine | the reference host: every run of record (the baselines, the final run, the ablations, the timing) | all |
| the same PC, Windows boot | development, the viewer, the demo | none |

The Intel i5-14600KF is not used (user, 2026-12-11).

## Status

Stage 0 on the Mac (plan Tasks 1 to 7) is in progress. The runs of record start when the reference host is ready.

## Problems and decisions

| Date | Problem | Cause | Resolution |
|---|---|---|---|
| 2026-12-11 | A5 names "the f1-f3 record's cells"; that record names groups (door and R4 goal, gap, beam), not cells of the final corpus | the record was made on Phase 5B's corpora | A5 runs on the core's thirteen navigate cells (they hold the door and R4 cells) and the tightness set (the gap and beam cells) |
| 2026-12-11 | F1 and F3 are configurations on branch `f1-f3`, which is not merged | closed without a merge on 2026-12-01 | the two files are derived again from the shipped `medium.yaml`: F1 `bezier.segments: 50`, F3 `bezier.degree: 5` with `bezier.continuity: 4` (no code is needed: the basis is general) |
| 2026-12-11 | The four-joint profile and A4 would run the tilted cells twice (the final run's rows and the ablation's) | both name the same cells in the perceived condition | `a04_4joint` leaves the tilted cells out; its tilted rows are `final/f2_4joint_perc`'s |
