# The control of the tilted sweep (campaign revision Task 10)

E3's own runs of two of its cells (2026-11-18, from E3's cache `experiment_runs/e3/cp1_m050.pkl`), the same cells on
today's stack (`e3_tilt.sh control`), and the tilted cells' 0.05 m realistic leg. Per run the 95th percentile of the
error over its rows, then the median (range; runs) over the runs that reached, in mm, positive when the pair ends up
closer than B5 predicted. E3's cells hold one obstacle each; a tilted cell's rows are given against the tilted boxes
(the sloping beam, the leaning board) and against every obstacle of its world.

| Runs | Reached | Type | Lookahead (s) | e_track | from the true state | e_state |
|---|---|---|---|---|---|---|
| e3_beam_straight_1, E3, 2026-11-18 | 20 of 20 | arm | 0.1 | 2.6 (0.9 to 8.2; 20) | 0.5 (-0.0 to 3.4; 20) | 2.6 (1.1 to 10.7; 20) |
| e3_beam_straight_1, E3, 2026-11-18 | 20 of 20 | arm | 0.5 | 2.8 (0.7 to 15.8; 20) | 1.9 (-0.3 to 12.2; 20) | 2.6 (1.8 to 13.1; 20) |
| e3_beam_straight_1, E3, 2026-11-18 | 20 of 20 | arm | 1 | 3.6 (0.2 to 14.9; 20) | 3.6 (-0.7 to 10.7; 20) | 3.0 (2.0 to 15.7; 20) |
| e3_beam_straight_1, E3, 2026-11-18 | 20 of 20 | panel | 0.1 | 5.4 (1.1 to 8.6; 20) | 0.6 (0.1 to 3.7; 20) | 6.2 (1.7 to 14.9; 20) |
| e3_beam_straight_1, E3, 2026-11-18 | 20 of 20 | panel | 0.5 | 3.9 (1.2 to 7.9; 20) | 3.3 (-0.4 to 21.0; 20) | 7.4 (4.2 to 30.7; 20) |
| e3_beam_straight_1, E3, 2026-11-18 | 20 of 20 | panel | 1 | 5.6 (1.4 to 12.9; 20) | 4.2 (-0.3 to 36.3; 20) | 7.6 (5.3 to 36.3; 20) |
| e3_beam_straight_1, today | 20 of 20 | arm | 0.1 | 2.4 (2.0 to 2.7; 20) | 0.3 (0.3 to 0.4; 20) | 2.3 (2.0 to 2.8; 20) |
| e3_beam_straight_1, today | 20 of 20 | arm | 0.5 | 2.6 (2.1 to 3.5; 20) | 1.2 (0.9 to 1.8; 20) | 2.3 (2.0 to 2.7; 20) |
| e3_beam_straight_1, today | 20 of 20 | arm | 1 | 3.0 (2.6 to 4.6; 20) | 2.5 (1.9 to 3.3; 20) | 2.2 (1.9 to 2.7; 20) |
| e3_beam_straight_1, today | 20 of 20 | panel | 0.1 | 2.3 (2.0 to 3.0; 20) | 0.2 (0.1 to 0.4; 20) | 2.4 (2.1 to 3.2; 20) |
| e3_beam_straight_1, today | 20 of 20 | panel | 0.5 | 2.2 (1.9 to 3.0; 20) | 0.6 (0.1 to 1.7; 20) | 2.8 (2.5 to 3.3; 20) |
| e3_beam_straight_1, today | 20 of 20 | panel | 1 | 2.4 (1.6 to 3.1; 20) | 0.8 (-0.3 to 2.3; 20) | 3.2 (3.1 to 3.7; 20) |
| e3_gap_straight_1, E3, 2026-11-18 | 17 of 20 | arm | 0.1 | 4.4 (2.7 to 6.5; 17) | 1.9 (1.4 to 2.5; 17) | 4.5 (2.8 to 5.7; 17) |
| e3_gap_straight_1, E3, 2026-11-18 | 17 of 20 | arm | 0.5 | 8.9 (7.4 to 12.7; 17) | 8.5 (6.5 to 12.7; 17) | 4.7 (3.1 to 6.4; 17) |
| e3_gap_straight_1, E3, 2026-11-18 | 17 of 20 | arm | 1 | 17.2 (12.0 to 24.6; 17) | 16.8 (9.7 to 24.4; 17) | 5.4 (3.3 to 8.0; 17) |
| e3_gap_straight_1, E3, 2026-11-18 | 17 of 20 | panel | 0.1 | 9.6 (7.4 to 10.9; 17) | 1.4 (1.1 to 3.2; 17) | 10.5 (7.5 to 12.4; 17) |
| e3_gap_straight_1, E3, 2026-11-18 | 17 of 20 | panel | 0.5 | 9.1 (6.7 to 13.9; 17) | 6.2 (3.9 to 12.6; 17) | 12.2 (8.1 to 14.4; 17) |
| e3_gap_straight_1, E3, 2026-11-18 | 17 of 20 | panel | 1 | 13.3 (7.9 to 20.0; 17) | 11.4 (8.1 to 21.7; 17) | 12.6 (8.8 to 14.4; 17) |
| e3_gap_straight_1, today | 20 of 20 | arm | 0.1 | 2.0 (1.3 to 3.0; 20) | 2.2 (1.6 to 3.3; 20) | 0.9 (0.4 to 1.6; 20) |
| e3_gap_straight_1, today | 20 of 20 | arm | 0.5 | 10.8 (7.0 to 15.1; 20) | 11.2 (7.4 to 15.5; 20) | 1.1 (0.4 to 1.7; 20) |
| e3_gap_straight_1, today | 20 of 20 | arm | 1 | 20.8 (13.6 to 29.4; 20) | 21.0 (13.7 to 28.7; 20) | 1.1 (0.5 to 1.8; 20) |
| e3_gap_straight_1, today | 20 of 20 | panel | 0.1 | 4.5 (2.6 to 6.7; 20) | 1.1 (0.8 to 1.4; 20) | 4.7 (3.1 to 7.0; 20) |
| e3_gap_straight_1, today | 20 of 20 | panel | 0.5 | 5.2 (2.8 to 7.3; 20) | 4.2 (2.9 to 5.4; 20) | 5.0 (3.5 to 8.5; 20) |
| e3_gap_straight_1, today | 20 of 20 | panel | 1 | 8.4 (5.4 to 12.7; 20) | 9.2 (5.6 to 12.9; 20) | 6.1 (3.4 to 9.4; 20) |
| tilt_beam_nav, today, tilted boxes | 20 of 20 | arm | 0.1 | 1.2 (0.4 to 3.8; 20) | 0.2 (0.1 to 0.9; 20) | 1.3 (0.7 to 3.6; 20) |
| tilt_beam_nav, today, tilted boxes | 20 of 20 | arm | 0.5 | 1.1 (0.3 to 3.9; 20) | 0.6 (-0.0 to 3.1; 20) | 1.7 (1.1 to 3.6; 20) |
| tilt_beam_nav, today, tilted boxes | 20 of 20 | arm | 1 | 1.2 (-0.3 to 4.6; 20) | 0.9 (-0.4 to 3.9; 20) | 2.0 (1.5 to 2.5; 20) |
| tilt_beam_nav, today, tilted boxes | 20 of 20 | panel | 0.1 | 4.1 (3.2 to 4.5; 20) | 0.7 (0.5 to 1.1; 20) | 4.8 (4.2 to 5.5; 20) |
| tilt_beam_nav, today, tilted boxes | 20 of 20 | panel | 0.5 | 2.1 (0.9 to 3.5; 20) | 2.5 (1.1 to 4.4; 20) | 7.7 (6.0 to 9.9; 20) |
| tilt_beam_nav, today, tilted boxes | 20 of 20 | panel | 1 | 1.4 (0.7 to 2.1; 20) | 4.5 (1.8 to 7.7; 20) | 11.1 (8.6 to 14.7; 20) |
| tilt_beam_nav, today, every obstacle | 20 of 20 | arm | 0.1 | 1.2 (0.4 to 3.7; 20) | 0.3 (0.1 to 0.5; 20) | 1.3 (0.7 to 3.5; 20) |
| tilt_beam_nav, today, every obstacle | 20 of 20 | arm | 0.5 | 1.0 (0.3 to 3.8; 20) | 0.6 (0.2 to 2.9; 20) | 1.6 (1.1 to 2.9; 20) |
| tilt_beam_nav, today, every obstacle | 20 of 20 | arm | 1 | 1.2 (-0.1 to 4.1; 20) | 1.1 (-0.1 to 3.6; 20) | 2.0 (1.5 to 2.5; 20) |
| tilt_beam_nav, today, every obstacle | 20 of 20 | panel | 0.1 | 3.3 (2.4 to 5.3; 20) | 0.7 (0.5 to 0.9; 20) | 3.6 (2.4 to 5.8; 20) |
| tilt_beam_nav, today, every obstacle | 20 of 20 | panel | 0.5 | 3.4 (2.4 to 4.7; 20) | 2.3 (1.6 to 3.2; 20) | 4.1 (3.0 to 6.4; 20) |
| tilt_beam_nav, today, every obstacle | 20 of 20 | panel | 1 | 3.6 (2.3 to 5.4; 20) | 3.6 (2.7 to 5.5; 20) | 5.1 (3.9 to 7.4; 20) |
| tilt_gap_nav, today, tilted boxes | 19 of 20 | arm | 0.1 | 0.9 (0.4 to 3.3; 19) | 0.5 (0.3 to 1.0; 19) | 1.0 (0.5 to 2.6; 19) |
| tilt_gap_nav, today, tilted boxes | 19 of 20 | arm | 0.5 | 1.4 (0.9 to 5.6; 19) | 1.6 (1.2 to 3.1; 19) | 1.4 (0.8 to 2.2; 19) |
| tilt_gap_nav, today, tilted boxes | 19 of 20 | arm | 1 | 2.2 (1.2 to 5.6; 19) | 2.9 (1.3 to 5.9; 19) | 1.8 (1.1 to 3.3; 19) |
| tilt_gap_nav, today, tilted boxes | 19 of 20 | panel | 0.1 | 3.3 (2.7 to 7.6; 19) | 1.3 (0.9 to 2.2; 19) | 3.8 (2.9 to 6.6; 19) |
| tilt_gap_nav, today, tilted boxes | 19 of 20 | panel | 0.5 | 2.8 (2.0 to 10.0; 19) | 6.5 (4.7 to 8.2; 19) | 5.4 (4.3 to 8.3; 19) |
| tilt_gap_nav, today, tilted boxes | 19 of 20 | panel | 1 | 4.6 (2.8 to 13.1; 19) | 13.0 (9.5 to 20.9; 19) | 8.3 (6.7 to 14.0; 19) |
| tilt_gap_nav, today, every obstacle | 19 of 20 | arm | 0.1 | 0.9 (0.4 to 2.9; 19) | 0.5 (0.3 to 0.9; 19) | 1.0 (0.4 to 2.3; 19) |
| tilt_gap_nav, today, every obstacle | 19 of 20 | arm | 0.5 | 1.4 (0.9 to 4.5; 19) | 1.7 (1.1 to 3.1; 19) | 1.4 (0.8 to 2.2; 19) |
| tilt_gap_nav, today, every obstacle | 19 of 20 | arm | 1 | 2.2 (1.2 to 4.9; 19) | 2.7 (1.3 to 5.8; 19) | 1.8 (1.1 to 3.1; 19) |
| tilt_gap_nav, today, every obstacle | 19 of 20 | panel | 0.1 | 3.5 (2.2 to 6.3; 19) | 0.9 (0.7 to 1.3; 19) | 3.5 (2.1 to 6.3; 19) |
| tilt_gap_nav, today, every obstacle | 19 of 20 | panel | 0.5 | 3.9 (2.8 to 7.7; 19) | 3.3 (2.6 to 4.6; 19) | 4.0 (2.6 to 7.0; 19) |
| tilt_gap_nav, today, every obstacle | 19 of 20 | panel | 1 | 4.6 (2.9 to 10.4; 19) | 5.8 (5.2 to 8.5; 19) | 4.9 (3.5 to 7.7; 19) |
