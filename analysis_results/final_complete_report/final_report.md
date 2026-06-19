# Final localization benchmark report

Generated: 2026-06-14 20:35:33

## Input runs

- `analysis_results/all_best_20260614_150925`
- `analysis_results/visual_all_best_20260614_192141`
- `analysis_results/visual_all_best_20260614_173040`

## Selection rule

The best run per method is selected using the lowest 2D RMSE in the reliable/open segment where `fixposition_sigma_xy_m < 0.30 m`. The under-panel/degraded segment is defined as `fixposition_sigma_xy_m >= 0.30 m`. Samples with `fixposition_sigma_xy_m >= 1.00 m` are additionally marked as bad-reference samples.

## Best selected run per method

| Method | Selected run | Samples | RMSE [m] | Median error [m] | p95 error [m] | Median ref sigma [m] |
|---|---|---|---|---|---|---|
| KISS-ICP | visual_all_best_20260614_192141 | 1682 | 0.1272 | 0.1127 | 0.1998 | 0.0470 |
| FAST-LIO2 | all_best_20260614_150925 | 2631 | 0.1384 | 0.1104 | 0.2791 | 0.0471 |
| FAST-LIO1 bag | visual_all_best_20260614_173040 | 41627 | 0.1393 | 0.1120 | 0.2736 | 0.0470 |
| LIO-SAM | visual_all_best_20260614_192141 | 850 | 0.1644 | 0.1033 | 0.3668 | 0.0471 |
| Wheel odom | visual_all_best_20260614_192141 | 10647 | 22.6169 | 11.7296 | 47.6403 | 0.0470 |

## Main SLAM comparison, no wheel, reliable/open segment

| Method | Samples | RMSE [m] | MAE [m] | Median [m] | p95 [m] | Mean |dt| [s] |
|---|---|---|---|---|---|---|
| KISS-ICP | 1682 | 0.1272 | 0.1187 | 0.1127 | 0.1998 | 0.00052 |
| FAST-LIO2 | 2631 | 0.1384 | 0.1249 | 0.1104 | 0.2791 | 0.01172 |
| FAST-LIO1 bag | 41627 | 0.1393 | 0.1155 | 0.1120 | 0.2736 | 0.00768 |
| LIO-SAM | 850 | 0.1644 | 0.1307 | 0.1033 | 0.3668 | 0.00051 |

## Mean RMSE across all runs, no wheel, reliable/open segment

| Method | Runs | Mean RMSE [m] | Std [m] | Min [m] | Max [m] |
|---|---|---|---|---|---|
| KISS-ICP | 3 | 0.1304 | 0.0044 | 0.1272 | 0.1354 |
| FAST-LIO2 | 3 | 0.1399 | 0.0016 | 0.1384 | 0.1416 |
| FAST-LIO1 bag | 3 | 0.1407 | 0.0022 | 0.1393 | 0.1432 |
| LIO-SAM | 3 | 0.1717 | 0.0065 | 0.1644 | 0.1769 |

## Ranking stability

| Method | Best RMSE [m] | Mean RMSE [m] | Std [m] | Runs | Rank best | Rank mean |
|---|---|---|---|---|---|---|
| KISS-ICP | 0.1272 | 0.1304 | 0.0044 | 3 | 1 | 1 |
| FAST-LIO2 | 0.1384 | 0.1399 | 0.0016 | 3 | 2 | 2 |
| FAST-LIO1 bag | 0.1393 | 0.1407 | 0.0022 | 3 | 3 | 3 |
| LIO-SAM | 0.1644 | 0.1717 | 0.0065 | 3 | 4 | 4 |

## Open/reliable versus under-panel/degraded, no wheel

| Method | Open RMSE [m] | Under-panel/degraded RMSE [m] | Apparent degradation factor | Open samples | Under-panel samples |
|---|---|---|---|---|---|
| FAST-LIO1 bag | 0.1393 | 0.3451 | 2.48 | 41627 | 23618 |
| FAST-LIO2 | 0.1384 | 0.2399 | 1.73 | 2631 | 1593 |
| KISS-ICP | 0.1272 | 0.2829 | 2.22 | 1682 | 840 |
| LIO-SAM | 0.1644 | 0.3721 | 2.26 | 850 | 428 |

## Output structure

- `1_final_selection/`: selected best matched CSV files.
- `2_main_plots_no_wheel/`: thesis-ready SLAM comparison figures without wheel odometry.
- `3_diagnostics_and_appendix/`: extra diagnostics, wheel baseline, z/confidence/time-sync plots.
- `tables/`: full CSV tables.

## Notes / skipped outputs

- Z-over-time plot was skipped because the matched CSV files do not contain z columns.
- Z-error-over-time plot was skipped because the matched CSV files do not contain z-error or ref/estimated z columns.

## Suggested thesis wording

The final benchmark selected the best run for each method based on the 2D RMSE in the reliable Fixposition-reference segment. This segment was defined by a reported Fixposition horizontal uncertainty below 0.30 m. The remaining samples were reported separately as an under-panel/degraded-reference segment. Wheel odometry was retained as a baseline, but the main SLAM comparison figures were generated without wheel odometry to avoid scale distortion.
