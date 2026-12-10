# Fixed-margin sweep (E3 Task 4)

Safe: zero contacts and a true clearance never below 0.02 m in every run, reached or not. Clearance: the smallest over the runs, any robot part against any obstacle. Incomplete: a run without a summary, or a summary without a finite clearance and a contact count; such a cell is neither safe nor unsafe.

| Cell | Mode | Margin (m) | Reached | Runs with contact | Min clearance (mm) | Safe |
|---|---|---|---|---|---|---|
| tilt_beam_nav | ideal | 0.05 | 20/20 | 0 | 46.1 | yes |
| tilt_beam_nav | ideal | 0.04 | 20/20 | 0 | 36.8 | yes |
| tilt_beam_nav | ideal | 0.03 | 20/20 | 0 | 25.6 | yes |
| tilt_beam_nav | ideal | 0.02 | 20/20 | 0 | 16.1 | no |
| tilt_beam_nav | realistic | 0.05 | 20/20 | 0 | 42.2 | yes |
| tilt_beam_nav | realistic | 0.04 | 20/20 | 0 | 31.6 | yes |
| tilt_beam_nav | realistic | 0.03 | 20/20 | 0 | 20.5 | yes |
| tilt_beam_nav | realistic | 0.02 | 20/20 | 0 | 11.1 | no |
| tilt_gap_nav | ideal | 0.05 | 20/20 | 0 | 46.9 | yes |
| tilt_gap_nav | ideal | 0.04 | 20/20 | 0 | 37.0 | yes |
| tilt_gap_nav | ideal | 0.03 | 19/20 | 0 | 27.0 | yes |
| tilt_gap_nav | ideal | 0.02 | 20/20 | 0 | 15.3 | no |
| tilt_gap_nav | realistic | 0.05 | 19/20 | 0 | 42.4 | yes |
| tilt_gap_nav | realistic | 0.04 | 20/20 | 0 | 32.8 | yes |
| tilt_gap_nav | realistic | 0.03 | 20/20 | 0 | 21.0 | yes |
| tilt_gap_nav | realistic | 0.02 | 20/20 | 0 | 11.5 | no |

Complete against the expected 2 cells x 20 seeds.

Best fixed margin (realistic, safe on every cell of a complete grid, most passages): m040.

## Per obstacle

The cells of an obstacle pooled. Unsafe runs: a contact or a clearance below 0.02 m, every run counted. The clearance columns are of the runs that reached (median, 5th percentile, minimum): a diagnostic conditioned on success, not the safety verdict.

| Obstacle | Mode | Margin (m) | Reached | Runs with contact | Unsafe runs | Unsafe and reached | Safe and reached | Clearance median (mm) | 5th percentile | Min |
|---|---|---|---|---|---|---|---|---|---|---|
| tilt_beam_nav | ideal | 0.05 | 20/20 | 0 | 0 | 0 | 20 | 48.4 | 46.7 | 46.1 |
| tilt_beam_nav | ideal | 0.04 | 20/20 | 0 | 0 | 0 | 20 | 38.4 | 36.9 | 36.8 |
| tilt_beam_nav | ideal | 0.03 | 20/20 | 0 | 0 | 0 | 20 | 28.6 | 26.4 | 25.6 |
| tilt_beam_nav | ideal | 0.02 | 20/20 | 0 | 15 | 15 | 5 | 17.8 | 16.2 | 16.1 |
| tilt_beam_nav | realistic | 0.05 | 20/20 | 0 | 0 | 0 | 20 | 44.1 | 42.2 | 42.2 |
| tilt_beam_nav | realistic | 0.04 | 20/20 | 0 | 0 | 0 | 20 | 37.0 | 31.6 | 31.6 |
| tilt_beam_nav | realistic | 0.03 | 20/20 | 0 | 0 | 0 | 20 | 23.5 | 21.8 | 20.5 |
| tilt_beam_nav | realistic | 0.02 | 20/20 | 0 | 13 | 13 | 7 | 14.3 | 12.2 | 11.1 |
| tilt_gap_nav | ideal | 0.05 | 20/20 | 0 | 0 | 0 | 20 | 48.6 | 47.4 | 46.9 |
| tilt_gap_nav | ideal | 0.04 | 20/20 | 0 | 0 | 0 | 20 | 38.7 | 37.3 | 37.0 |
| tilt_gap_nav | ideal | 0.03 | 19/20 | 0 | 0 | 0 | 19 | 28.0 | 27.0 | 27.0 |
| tilt_gap_nav | ideal | 0.02 | 20/20 | 0 | 15 | 15 | 5 | 17.9 | 16.0 | 15.3 |
| tilt_gap_nav | realistic | 0.05 | 19/20 | 0 | 0 | 0 | 19 | 44.3 | 42.5 | 42.4 |
| tilt_gap_nav | realistic | 0.04 | 20/20 | 0 | 0 | 0 | 20 | 36.0 | 33.5 | 32.8 |
| tilt_gap_nav | realistic | 0.03 | 20/20 | 0 | 0 | 0 | 20 | 27.4 | 21.7 | 21.0 |
| tilt_gap_nav | realistic | 0.02 | 20/20 | 0 | 12 | 12 | 8 | 15.7 | 12.1 | 11.5 |

## Adjacent margins on the same seeds

Exploratory. Seeds that reached at the smaller margin alone and at the larger alone; p: one-sided exact sign test, the smaller margin passing more; three steps a cell, no correction.

| Cell | Mode | Larger (m) | Smaller (m) | Seeds | Only at the smaller | Only at the larger | p |
|---|---|---|---|---|---|---|---|
| tilt_beam_nav | ideal | 0.05 | 0.04 | 20 | 0 | 0 | 1 |
| tilt_beam_nav | ideal | 0.04 | 0.03 | 20 | 0 | 0 | 1 |
| tilt_beam_nav | ideal | 0.03 | 0.02 | 20 | 0 | 0 | 1 |
| tilt_beam_nav | realistic | 0.05 | 0.04 | 20 | 0 | 0 | 1 |
| tilt_beam_nav | realistic | 0.04 | 0.03 | 20 | 0 | 0 | 1 |
| tilt_beam_nav | realistic | 0.03 | 0.02 | 20 | 0 | 0 | 1 |
| tilt_gap_nav | ideal | 0.05 | 0.04 | 20 | 0 | 0 | 1 |
| tilt_gap_nav | ideal | 0.04 | 0.03 | 20 | 0 | 1 | 1 |
| tilt_gap_nav | ideal | 0.03 | 0.02 | 20 | 1 | 0 | 0.5 |
| tilt_gap_nav | realistic | 0.05 | 0.04 | 20 | 1 | 0 | 0.5 |
| tilt_gap_nav | realistic | 0.04 | 0.03 | 20 | 0 | 0 | 1 |
| tilt_gap_nav | realistic | 0.03 | 0.02 | 20 | 0 | 0 | 1 |

## Realistic against ideal

The ideal plant executes the commands as sent, and B5 plans there with the unicycle: the two modes differ in the plant and in B5's prediction model, so a difference is of the two packages, not of tracking alone. p: one-sided Fisher per cell and margin, the realistic plant passing fewer, uncorrected; a p above 0.05 is no detected deficit, not equivalence.

| Cell | Margin (m) | Realistic | Ideal | p |
|---|---|---|---|---|
| tilt_beam_nav | 0.05 | 20/20 | 20/20 | 1 |
| tilt_beam_nav | 0.04 | 20/20 | 20/20 | 1 |
| tilt_beam_nav | 0.03 | 20/20 | 20/20 | 1 |
| tilt_beam_nav | 0.02 | 20/20 | 20/20 | 1 |
| tilt_gap_nav | 0.05 | 19/20 | 20/20 | 0.5 |
| tilt_gap_nav | 0.04 | 20/20 | 20/20 | 1 |
| tilt_gap_nav | 0.03 | 20/20 | 19/20 | 1 |
| tilt_gap_nav | 0.02 | 20/20 | 20/20 | 1 |

| Cell | Smallest safe margin, realistic (m) | Ideal (m) |
|---|---|---|
| tilt_beam_nav | 0.03 | 0.03 |
| tilt_gap_nav | 0.03 | 0.03 |

## Straight against turn

A description, not a criterion: the pair differs in geometry as well as in motion.

| Geometry | Step | Mode | Smallest safe margin, straight (m) | Turn (m) | Turn minus straight (m) |
|---|---|---|---|---|---|

## Informative cells

A cell where every margin passes every run, every margin passes none, or reached is not ordered in the margin is uninformative and takes no part in a threshold. The rule is an eligibility screen fixed before the sweep: a flat pass rate counts as informative, so the flag is not evidence of a threshold.

| Cell | Mode | Informative |
|---|---|---|
| tilt_beam_nav | ideal | uninformative |
| tilt_beam_nav | realistic | uninformative |
| tilt_gap_nav | ideal | yes |
| tilt_gap_nav | realistic | yes |
