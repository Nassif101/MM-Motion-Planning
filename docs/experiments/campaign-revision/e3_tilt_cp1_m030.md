# CP1 tables, leg m030 (E3 Task 5)

40 runs, 40 reached. Rows against sloped_beam, leaning_board only. Errors in mm, positive when the pair is closer than B5 predicted. Size, Regimes and Linearization: a run's 95th percentile over its rows (runs with fewer than 20 rows in the group left out), then the median and range over runs; fewer than 5 runs: unavailable. Predictability and History are not per run: the split keeps runs whole, but the offset, coverage, mean margin and constant bound are over the pooled held-out rows (a marginal comparison; Task 5 review I2).

## Size: e_track per run

From B5's state (what a margin in B5's rows must cover) and, matched on the same rows, from the true state at the planning cycle (without the arm's standing reference-to-measured offset); e_state is that offset at the planning cycle.

| Runs | Type | Lookahead (s) | e_track median | range | runs | from the true state, median | range | runs | e_state median | range | runs |
|---|---|---|---|---|---|---|---|---|---|---|---|
| reached, all cells | arm | 0.1 | 1.1 | 0.6 to 2.1 | 40 | 0.4 | 0.1 to 1.0 | 40 | 1.3 | 0.5 to 2.1 | 40 |
| reached, all cells | arm | 0.2 | 1.1 | 0.6 to 2.2 | 40 | 0.8 | 0.2 to 1.8 | 40 | 1.3 | 0.6 to 2.1 | 40 |
| reached, all cells | arm | 0.5 | 1.5 | 0.6 to 2.8 | 40 | 1.5 | 0.0 to 3.8 | 40 | 1.6 | 0.9 to 2.5 | 40 |
| reached, all cells | arm | 1 | 1.8 | -0.0 to 6.0 | 40 | 1.7 | -0.4 to 7.0 | 40 | 2.1 | 1.2 to 3.0 | 40 |
| reached, all cells | panel | 0.1 | 3.8 | 2.3 to 5.3 | 40 | 1.0 | 0.5 to 1.8 | 40 | 4.4 | 2.7 to 6.4 | 40 |
| reached, all cells | panel | 0.2 | 3.5 | 2.3 to 5.1 | 40 | 1.8 | 1.0 to 3.3 | 40 | 4.8 | 3.2 to 7.0 | 40 |
| reached, all cells | panel | 0.5 | 2.8 | 1.8 to 4.5 | 40 | 4.2 | 2.1 to 8.2 | 40 | 6.3 | 3.6 to 9.2 | 40 |
| reached, all cells | panel | 1 | 2.6 | 0.7 to 6.1 | 40 | 6.8 | 1.5 to 19.1 | 40 | 10.0 | 6.4 to 16.4 | 40 |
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
| reached, beam | arm | 0.1 | 1.3 | 0.9 to 2.1 | 20 | 0.3 | 0.1 to 0.6 | 20 | 1.5 | 0.9 to 2.1 | 20 |
| reached, beam | arm | 0.2 | 1.2 | 0.9 to 2.2 | 20 | 0.4 | 0.2 to 1.1 | 20 | 1.6 | 1.1 to 2.1 | 20 |
| reached, beam | arm | 0.5 | 1.3 | 0.6 to 2.5 | 20 | 0.5 | 0.0 to 1.7 | 20 | 1.9 | 1.4 to 2.5 | 20 |
| reached, beam | arm | 1 | 1.1 | -0.0 to 2.3 | 20 | 0.6 | -0.4 to 2.3 | 20 | 2.4 | 1.7 to 3.0 | 20 |
| reached, beam | panel | 0.1 | 4.6 | 3.3 to 5.3 | 20 | 0.7 | 0.5 to 1.1 | 20 | 5.4 | 4.0 to 6.4 | 20 |
| reached, beam | panel | 0.2 | 4.2 | 2.7 to 5.1 | 20 | 1.4 | 1.0 to 1.8 | 20 | 6.0 | 4.3 to 7.0 | 20 |
| reached, beam | panel | 0.5 | 2.4 | 1.8 to 3.8 | 20 | 2.8 | 2.1 to 4.3 | 20 | 8.1 | 6.1 to 9.2 | 20 |
| reached, beam | panel | 1 | 1.7 | 0.7 to 2.6 | 20 | 5.1 | 1.5 to 6.9 | 20 | 11.9 | 7.8 to 16.4 | 20 |
| reached, gap | arm | 0.1 | 1.0 | 0.6 to 1.5 | 20 | 0.6 | 0.4 to 1.0 | 20 | 1.1 | 0.5 to 1.6 | 20 |
| reached, gap | arm | 0.2 | 1.1 | 0.6 to 1.5 | 20 | 1.1 | 0.6 to 1.8 | 20 | 1.2 | 0.6 to 1.7 | 20 |
| reached, gap | arm | 0.5 | 1.6 | 0.9 to 2.8 | 20 | 2.1 | 1.2 to 3.8 | 20 | 1.4 | 0.9 to 2.0 | 20 |
| reached, gap | arm | 1 | 2.3 | 1.0 to 6.0 | 20 | 3.2 | 1.5 to 7.0 | 20 | 1.9 | 1.2 to 2.5 | 20 |
| reached, gap | panel | 0.1 | 3.3 | 2.3 to 4.3 | 20 | 1.4 | 1.0 to 1.8 | 20 | 3.8 | 2.7 to 4.9 | 20 |
| reached, gap | panel | 0.2 | 3.2 | 2.3 to 4.1 | 20 | 2.6 | 1.7 to 3.3 | 20 | 4.1 | 3.2 to 4.9 | 20 |
| reached, gap | panel | 0.5 | 3.0 | 2.5 to 4.5 | 20 | 5.8 | 4.0 to 8.2 | 20 | 5.4 | 3.6 to 6.5 | 20 |
| reached, gap | panel | 1 | 4.8 | 2.0 to 6.1 | 20 | 11.3 | 6.7 to 19.1 | 20 | 8.9 | 6.4 to 14.3 | 20 |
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
| arm | arm | 1.4 | -0.1 to 5.4 | 39 |
| arm | other | 1.2 | 0.2 to 2.3 | 39 |
| panel | arm | 2.7 | -1.2 to 4.7 | 40 |
| panel | other | 2.6 | 1.2 to 4.9 | 37 |

## Predictability: the first fit

margin = constant + weights x (v2, w2, qd2) of the plan's window, fitted on 70 % of the runs that reached and judged on the other 30 % (split by run): the held-out mean margin against the constant bound with the same held-out coverage. Go: a saving of at least 30 % at a coverage within 3 points of 95 %. The offset is set on the same held-out rows its coverage is measured on: the coverage is an in-sample calibration check, not a test of future coverage, and it is marginal over the pooled rows, not per run or per regime. The fit minimises a least-squares surrogate over the bins, not the mean margin, so its saving is not the best its form can do.

Saving, binned: the same with each feature bin's own quantile in place of the linear form (a diagnostic comparison, not an upper bound on what the features predict, and not the criterion).

| Type | Lookahead (s) | Error | Rows (train / held out) | Held-out runs | Coverage | Mean margin (mm) | Constant bound (mm) | Saving | Weights v2, w2, qd2 (mm per unit) | Go | Saving, binned |
|---|---|---|---|---|---|---|---|---|---|---|---|
| arm | 0.1 | e_track | 4729 / 2145 | 12 | 95 % | 1.2 | 1.2 | -0 % | 0.0, 0.0, 0.0 | no | 12 % |
| arm | 0.1 | e_track_true | 4729 / 2145 | 12 | 95 % | 0.5 | 0.5 | 5 % | 3.5, 24.0, 0.0 | no | -10 % |
| arm | 0.2 | e_track | 4721 / 2140 | 12 | 95 % | 1.2 | 1.2 | -0 % | 0.0, 0.0, 0.0 | no | 3 % |
| arm | 0.2 | e_track_true | 4721 / 2140 | 12 | 95 % | 0.8 | 0.9 | 11 % | 5.0, 49.0, 0.7 | no | -19 % |
| arm | 0.5 | e_track | 4641 / 2123 | 12 | 95 % | 1.3 | 1.3 | 0 % | 0.0, 59.7, 4.1 | no | -19 % |
| arm | 0.5 | e_track_true | 4641 / 2123 | 12 | 95 % | 1.5 | 1.6 | 9 % | 11.0, 145.9, 4.3 | no | -24 % |
| arm | 1 | e_track | 4515 / 2096 | 12 | 95 % | 2.0 | 1.9 | -5 % | 12.7, 193.9, 15.3 | no | -16 % |
| arm | 1 | e_track_true | 4515 / 2096 | 12 | 95 % | 2.4 | 2.4 | -2 % | 26.8, 279.0, 14.6 | no | -17 % |
| panel | 0.1 | e_track | 3722 / 1689 | 12 | 95 % | 3.8 | 3.8 | -1 % | 0.0, 0.0, 0.0 | no | 9 % |
| panel | 0.1 | e_track_true | 3722 / 1689 | 12 | 95 % | 1.2 | 1.2 | 1 % | 0.0, 0.0, 0.3 | no | -0 % |
| panel | 0.2 | e_track | 3727 / 1689 | 12 | 95 % | 3.4 | 3.4 | -0 % | 0.0, 0.0, 0.0 | no | 5 % |
| panel | 0.2 | e_track_true | 3727 / 1689 | 12 | 95 % | 2.2 | 2.2 | -0 % | 0.0, 0.0, 0.3 | no | -8 % |
| panel | 0.5 | e_track | 3744 / 1696 | 12 | 95 % | 2.8 | 2.9 | 2 % | 0.0, 0.0, 2.9 | no | -2 % |
| panel | 0.5 | e_track_true | 3744 / 1696 | 12 | 95 % | 5.1 | 5.1 | 1 % | 0.0, 0.0, 0.9 | no | -5 % |
| panel | 1 | e_track | 3759 / 1703 | 12 | 95 % | 3.5 | 3.6 | 5 % | 0.0, 0.0, 6.7 | no | -8 % |
| panel | 1 | e_track_true | 3759 / 1703 | 12 | 95 % | 8.7 | 8.7 | 0 % | 0.0, 0.0, 2.7 | no | -9 % |

## History, held out

The first fit with the current features against the same plus the features of the commands sent in the 0.5 s before the planning epoch, on the records with a history. Approach C is proposed only at a gain of at least 10 %.

| Type | Lookahead (s) | Rows | Saving, current | Saving, with history | Gain |
|---|---|---|---|---|---|
| arm | 0.1 | 6874 | -0 % | -0 % | 0 % |
| arm | 0.2 | 6861 | -0 % | -0 % | 0 % |
| arm | 0.5 | 6764 | 0 % | 1 % | 1 % |
| arm | 1 | 6611 | -5 % | -0 % | 5 % |
| panel | 0.1 | 5411 | -1 % | -1 % | 0 % |
| panel | 0.2 | 5416 | -0 % | -0 % | 0 % |
| panel | 0.5 | 5440 | 2 % | 1 % | -1 % |
| panel | 1 | 5462 | 5 % | -1 % | -5 % |

## Linearization (for E4)

The runs that reached. e_total is first-order in the plan's departure and is reported up to 0.2 s only.

| Type | Lookahead (s) | e_lin median | range | runs | e_total median | range | runs |
|---|---|---|---|---|---|---|---|
| arm | 0.1 | 0.0 | 0.0 to 0.0 | 40 | 1.2 | 0.7 to 2.2 | 40 |
| arm | 0.2 | 0.0 | 0.0 to 0.0 | 40 | 1.6 | 0.9 to 2.7 | 40 |
| panel | 0.1 | 0.0 | 0.0 to 0.0 | 40 | 4.2 | 2.4 to 5.9 | 40 |
| panel | 0.2 | 0.0 | 0.0 to 0.1 | 40 | 4.5 | 2.8 to 7.2 | 40 |

## Rows left out

All traced rows of the leg (every type), by reason and stage; the tables above hold the obstacle's rows of the rest.

| Reason | Stage | Rows |
|---|---|---|
| first frame | 1 | 120 |
| first frame | 2 | 120 |
| first frame | 5 | 120 |
| first frame | 10 | 120 |
| past the end | 1 | 302 |
| past the end | 2 | 665 |
| past the end | 5 | 1720 |
| past the end | 10 | 3148 |

Obstacle rows kept: arm 0.1 s 6874, arm 0.2 s 6861, arm 0.5 s 6764, arm 1 s 6611, panel 0.1 s 5411, panel 0.2 s 5416, panel 0.5 s 5440, panel 1 s 5462; by obstacle: leaning_board 16572, sloped_beam 32267; in the cache, kept or not: bay_fence_west_north 16240, bay_fence_west_south 16560, lane_wall_north 130133, lane_wall_south 126384, leaning_board 16572, sloped_beam 32267.
