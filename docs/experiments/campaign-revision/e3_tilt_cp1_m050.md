# CP1 tables, leg m050 (E3 Task 5)

40 runs, 39 reached. Rows against sloped_beam, leaning_board only. Errors in mm, positive when the pair is closer than B5 predicted. Size, Regimes and Linearization: a run's 95th percentile over its rows (runs with fewer than 20 rows in the group left out), then the median and range over runs; fewer than 5 runs: unavailable. Predictability and History are not per run: the split keeps runs whole, but the offset, coverage, mean margin and constant bound are over the pooled held-out rows (a marginal comparison; Task 5 review I2).

## Size: e_track per run

From B5's state (what a margin in B5's rows must cover) and, matched on the same rows, from the true state at the planning cycle (without the arm's standing reference-to-measured offset); e_state is that offset at the planning cycle.

| Runs | Type | Lookahead (s) | e_track median | range | runs | from the true state, median | range | runs | e_state median | range | runs |
|---|---|---|---|---|---|---|---|---|---|---|---|
| reached, all cells | arm | 0.1 | 1.1 | 0.4 to 3.8 | 39 | 0.4 | 0.1 to 1.0 | 39 | 1.2 | 0.5 to 3.6 | 39 |
| reached, all cells | arm | 0.2 | 1.0 | 0.3 to 4.0 | 39 | 0.7 | 0.1 to 1.7 | 39 | 1.3 | 0.5 to 3.6 | 39 |
| reached, all cells | arm | 0.5 | 1.3 | 0.3 to 5.6 | 39 | 1.3 | -0.0 to 3.1 | 39 | 1.5 | 0.8 to 3.6 | 39 |
| reached, all cells | arm | 1 | 1.8 | -0.3 to 5.6 | 39 | 2.0 | -0.4 to 5.9 | 39 | 2.0 | 1.1 to 3.3 | 39 |
| reached, all cells | panel | 0.1 | 3.7 | 2.7 to 7.6 | 39 | 1.0 | 0.5 to 2.2 | 39 | 4.5 | 2.9 to 6.6 | 39 |
| reached, all cells | panel | 0.2 | 3.5 | 2.4 to 7.9 | 39 | 1.8 | 0.9 to 3.5 | 39 | 4.9 | 3.4 to 6.2 | 39 |
| reached, all cells | panel | 0.5 | 2.5 | 0.9 to 10.0 | 39 | 4.4 | 1.1 to 8.2 | 39 | 6.3 | 4.3 to 9.9 | 39 |
| reached, all cells | panel | 1 | 2.1 | 0.7 to 13.1 | 39 | 7.7 | 1.8 to 20.9 | 39 | 10.3 | 6.7 to 14.7 | 39 |
| reached, straight cells | arm | 0.1 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| reached, straight cells | arm | 0.2 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| reached, straight cells | arm | 0.5 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| reached, straight cells | arm | 1 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| reached, straight cells | panel | 0.1 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| reached, straight cells | panel | 0.2 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| reached, straight cells | panel | 0.5 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| reached, straight cells | panel | 1 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| reached, turn cells | arm | 0.1 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| reached, turn cells | arm | 0.2 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| reached, turn cells | arm | 0.5 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| reached, turn cells | arm | 1 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| reached, turn cells | panel | 0.1 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| reached, turn cells | panel | 0.2 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| reached, turn cells | panel | 0.5 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| reached, turn cells | panel | 1 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| reached, beam | arm | 0.1 | 1.2 | 0.4 to 3.8 | 20 | 0.2 | 0.1 to 0.9 | 20 | 1.3 | 0.7 to 3.6 | 20 |
| reached, beam | arm | 0.2 | 1.2 | 0.3 to 4.0 | 20 | 0.4 | 0.1 to 1.7 | 20 | 1.4 | 0.9 to 3.6 | 20 |
| reached, beam | arm | 0.5 | 1.1 | 0.3 to 3.9 | 20 | 0.6 | -0.0 to 3.1 | 20 | 1.7 | 1.1 to 3.6 | 20 |
| reached, beam | arm | 1 | 1.2 | -0.3 to 4.6 | 20 | 0.9 | -0.4 to 3.9 | 20 | 2.0 | 1.5 to 2.5 | 20 |
| reached, beam | panel | 0.1 | 4.1 | 3.2 to 4.5 | 20 | 0.7 | 0.5 to 1.1 | 20 | 4.8 | 4.2 to 5.5 | 20 |
| reached, beam | panel | 0.2 | 3.6 | 2.9 to 4.5 | 20 | 1.2 | 0.9 to 1.9 | 20 | 5.3 | 4.7 to 6.1 | 20 |
| reached, beam | panel | 0.5 | 2.1 | 0.9 to 3.5 | 20 | 2.5 | 1.1 to 4.4 | 20 | 7.7 | 6.0 to 9.9 | 20 |
| reached, beam | panel | 1 | 1.4 | 0.7 to 2.1 | 20 | 4.5 | 1.8 to 7.7 | 20 | 11.1 | 8.6 to 14.7 | 20 |
| reached, gap | arm | 0.1 | 0.9 | 0.4 to 3.3 | 19 | 0.5 | 0.3 to 1.0 | 19 | 1.0 | 0.5 to 2.6 | 19 |
| reached, gap | arm | 0.2 | 0.9 | 0.7 to 4.0 | 19 | 0.8 | 0.4 to 1.7 | 19 | 1.1 | 0.5 to 2.3 | 19 |
| reached, gap | arm | 0.5 | 1.4 | 0.9 to 5.6 | 19 | 1.6 | 1.2 to 3.1 | 19 | 1.4 | 0.8 to 2.2 | 19 |
| reached, gap | arm | 1 | 2.2 | 1.2 to 5.6 | 19 | 2.9 | 1.3 to 5.9 | 19 | 1.8 | 1.1 to 3.3 | 19 |
| reached, gap | panel | 0.1 | 3.3 | 2.7 to 7.6 | 19 | 1.3 | 0.9 to 2.2 | 19 | 3.8 | 2.9 to 6.6 | 19 |
| reached, gap | panel | 0.2 | 3.2 | 2.4 to 7.9 | 19 | 2.4 | 1.8 to 3.5 | 19 | 4.0 | 3.4 to 6.2 | 19 |
| reached, gap | panel | 0.5 | 2.8 | 2.0 to 10.0 | 19 | 6.5 | 4.7 to 8.2 | 19 | 5.4 | 4.3 to 8.3 | 19 |
| reached, gap | panel | 1 | 4.6 | 2.8 to 13.1 | 19 | 13.0 | 9.5 to 20.9 | 19 | 8.3 | 6.7 to 14.0 | 19 |
| did not reach | arm | 0.1 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| did not reach | arm | 0.2 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| did not reach | arm | 0.5 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| did not reach | arm | 1 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| did not reach | panel | 0.1 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| did not reach | panel | 0.2 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| did not reach | panel | 0.5 | unavailable | - | - | unavailable | - | - | unavailable | - | - |
| did not reach | panel | 1 | unavailable | - | - | unavailable | - | - | unavailable | - | - |

Size holds (median over the runs that reached at least 5 mm) at: none.

## Regimes (descriptive)

The runs that reached; e_track at 0.5 s per run and regime.

| Type | Regime | e_track median | range | runs |
|---|---|---|---|---|
| arm | arm | 1.1 | -0.0 to 6.1 | 38 |
| arm | other | 1.1 | -1.0 to 4.0 | 39 |
| arm | straight | unavailable | - | - |
| panel | arm | 2.2 | -2.1 to 10.4 | 39 |
| panel | other | 2.4 | 0.9 to 3.9 | 37 |
| panel | straight | unavailable | - | - |

## Predictability: the first fit

margin = constant + weights x (v2, w2, qd2) of the plan's window, fitted on 70 % of the runs that reached and judged on the other 30 % (split by run): the held-out mean margin against the constant bound with the same held-out coverage. Go: a saving of at least 30 % at a coverage within 3 points of 95 %. The offset is set on the same held-out rows its coverage is measured on: the coverage is an in-sample calibration check, not a test of future coverage, and it is marginal over the pooled rows, not per run or per regime. The fit minimises a least-squares surrogate over the bins, not the mean margin, so its saving is not the best its form can do.

Saving, binned: the same with each feature bin's own quantile in place of the linear form (a diagnostic comparison, not an upper bound on what the features predict, and not the criterion).

| Type | Lookahead (s) | Error | Rows (train / held out) | Held-out runs | Coverage | Mean margin (mm) | Constant bound (mm) | Saving | Weights v2, w2, qd2 (mm per unit) | Go | Saving, binned |
|---|---|---|---|---|---|---|---|---|---|---|---|
| arm | 0.1 | e_track | 4462 / 1957 | 12 | 95 % | 1.3 | 1.3 | -0 % | 0.0, 0.0, 0.0 | no | 8 % |
| arm | 0.1 | e_track_true | 4462 / 1957 | 12 | 95 % | 0.5 | 0.6 | 9 % | 1.5, 36.2, 0.0 | no | 2 % |
| arm | 0.2 | e_track | 4444 / 1948 | 12 | 95 % | 1.3 | 1.3 | -0 % | 0.0, 0.0, 0.1 | no | 7 % |
| arm | 0.2 | e_track_true | 4444 / 1948 | 12 | 95 % | 0.9 | 1.0 | 13 % | 1.8, 64.6, 0.4 | no | 1 % |
| arm | 0.5 | e_track | 4396 / 1933 | 12 | 95 % | 1.7 | 1.7 | 2 % | 0.0, 55.5, 3.5 | no | 4 % |
| arm | 0.5 | e_track_true | 4396 / 1933 | 12 | 95 % | 1.8 | 2.0 | 13 % | 6.7, 173.8, 2.6 | no | 5 % |
| arm | 1 | e_track | 4282 / 1898 | 12 | 95 % | 2.4 | 2.7 | 10 % | 9.8, 152.8, 4.6 | no | 1 % |
| arm | 1 | e_track_true | 4282 / 1898 | 12 | 95 % | 3.0 | 3.4 | 10 % | 20.8, 229.6, 7.0 | no | 7 % |
| panel | 0.1 | e_track | 3638 / 1589 | 12 | 95 % | 4.3 | 4.3 | -0 % | 0.0, 0.0, 0.0 | no | 23 % |
| panel | 0.1 | e_track_true | 3638 / 1589 | 12 | 95 % | 1.3 | 1.3 | 1 % | 0.0, 0.0, 0.9 | no | 0 % |
| panel | 0.2 | e_track | 3640 / 1593 | 12 | 95 % | 4.0 | 4.0 | -0 % | 0.0, 0.0, 0.0 | no | 19 % |
| panel | 0.2 | e_track_true | 3640 / 1593 | 12 | 95 % | 2.4 | 2.4 | 0 % | 0.0, 0.0, 1.8 | no | 3 % |
| panel | 0.5 | e_track | 3656 / 1597 | 12 | 95 % | 3.5 | 3.5 | -1 % | 0.0, 0.0, 3.4 | no | 6 % |
| panel | 0.5 | e_track_true | 3656 / 1597 | 12 | 95 % | 5.3 | 5.3 | 1 % | 0.0, 0.0, 0.4 | no | -1 % |
| panel | 1 | e_track | 3664 / 1600 | 12 | 95 % | 5.7 | 5.5 | -4 % | 0.0, 0.0, 8.1 | no | -7 % |
| panel | 1 | e_track_true | 3664 / 1600 | 12 | 95 % | 10.4 | 10.3 | -1 % | 0.0, 0.0, 3.8 | no | -1 % |

## History, held out

The first fit with the current features against the same plus the features of the commands sent in the 0.5 s before the planning epoch, on the records with a history. Approach C is proposed only at a gain of at least 10 %.

| Type | Lookahead (s) | Rows | Saving, current | Saving, with history | Gain |
|---|---|---|---|---|---|
| arm | 0.1 | 6419 | -0 % | -4 % | -4 % |
| arm | 0.2 | 6392 | -0 % | 0 % | 0 % |
| arm | 0.5 | 6329 | 2 % | -0 % | -2 % |
| arm | 1 | 6180 | 10 % | 10 % | 0 % |
| panel | 0.1 | 5227 | -0 % | -0 % | 0 % |
| panel | 0.2 | 5233 | -0 % | -0 % | 0 % |
| panel | 0.5 | 5253 | -1 % | -4 % | -4 % |
| panel | 1 | 5264 | -4 % | -4 % | -0 % |

## Linearization (for E4)

The runs that reached. e_total is first-order in the plan's departure and is reported up to 0.2 s only.

| Type | Lookahead (s) | e_lin median | range | runs | e_total median | range | runs |
|---|---|---|---|---|---|---|---|
| arm | 0.1 | 0.0 | 0.0 to 0.0 | 39 | 1.2 | 0.5 to 3.7 | 39 |
| arm | 0.2 | 0.0 | 0.0 to 0.0 | 39 | 1.4 | 0.8 to 3.9 | 39 |
| panel | 0.1 | 0.0 | 0.0 to 0.0 | 39 | 4.1 | 2.8 to 7.4 | 39 |
| panel | 0.2 | 0.0 | 0.0 to 0.3 | 39 | 4.9 | 2.5 to 8.9 | 39 |

## Rows left out

All traced rows of the leg (every type), by reason and stage; the tables above hold the obstacle's rows of the rest.

| Reason | Stage | Rows |
|---|---|---|
| first frame | 1 | 120 |
| first frame | 2 | 120 |
| first frame | 5 | 120 |
| first frame | 10 | 120 |
| not executed | 1 | 3170 |
| not executed | 2 | 3170 |
| not executed | 5 | 3170 |
| not executed | 10 | 3170 |
| past the end | 1 | 262 |
| past the end | 2 | 628 |
| past the end | 5 | 1686 |
| past the end | 10 | 3131 |

Obstacle rows kept: arm 0.1 s 8320, arm 0.2 s 8291, arm 0.5 s 8216, arm 1 s 8067, panel 0.1 s 6191, panel 0.2 s 6202, panel 0.5 s 6216, panel 1 s 6213; by obstacle: leaning_board 17478, sloped_beam 40238; in the cache, kept or not: bay_fence_south 303, bay_fence_west_north 15367, bay_fence_west_south 16716, lane_wall_north 133177, lane_wall_south 131425, leaning_board 17478, sloped_beam 40238.
