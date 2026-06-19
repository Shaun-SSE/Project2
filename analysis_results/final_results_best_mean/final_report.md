# Final localization benchmark results

Generated: 2026-06-14 20:07:53

## Input run directories

- `analysis_results/all_best_20260614_150925`
- `analysis_results/visual_all_best_20260614_192141`
- `analysis_results/visual_all_best_20260614_173040`

## Selection rule

Best run per method is selected by lowest RMSE where `fixposition_sigma_xy_m < 0.30 m`.
The under-panel/degraded segment is `fixposition_sigma_xy_m >= 0.30 m`; bad reference is `>= 1.00 m`.

## Best run selected per method

| Method | Selected run | Samples | RMSE [m] | Median error [m] | p95 error [m] |
|---|---|---:|---:|---:|---:|
| KISS-ICP | `visual_all_best_20260614_192141` | 1682 | 0.1272 | 0.1127 | 0.1998 |
| FAST-LIO2 | `all_best_20260614_150925` | 2631 | 0.1384 | 0.1104 | 0.2791 |
| FAST-LIO1 bag | `visual_all_best_20260614_173040` | 41627 | 0.1393 | 0.1120 | 0.2736 |
| LIO-SAM | `visual_all_best_20260614_192141` | 850 | 0.1644 | 0.1033 | 0.3668 |
| Wheel odom | `visual_all_best_20260614_192141` | 10647 | 22.6169 | 11.7296 | 47.6403 |

## Final best-per-method result, reliable/open segment

| Rank | Method | RMSE [m] | Samples | Share [%] | Median error [m] | p95 error [m] |
|---:|---|---:|---:|---:|---:|---:|
| 1 | KISS-ICP | 0.1272 | 1682 | 66.69 | 0.1127 | 0.1998 |
| 2 | FAST-LIO2 | 0.1384 | 2631 | 62.29 | 0.1104 | 0.2791 |
| 3 | FAST-LIO1 bag | 0.1393 | 41627 | 63.80 | 0.1120 | 0.2736 |
| 4 | LIO-SAM | 0.1644 | 850 | 66.51 | 0.1033 | 0.3668 |
| 5 | Wheel odom | 22.6169 | 10647 | 63.41 | 11.7296 | 47.6403 |

## Mean performance across all runs, reliable/open segment

| Method | Runs | Mean RMSE [m] | Std RMSE [m] | Min RMSE [m] | Max RMSE [m] |
|---|---:|---:|---:|---:|---:|
| KISS-ICP | 3 | 0.1304 | 0.0044 | 0.1272 | 0.1354 |
| FAST-LIO2 | 3 | 0.1399 | 0.0016 | 0.1384 | 0.1416 |
| FAST-LIO1 bag | 3 | 0.1407 | 0.0022 | 0.1393 | 0.1432 |
| LIO-SAM | 3 | 0.1717 | 0.0065 | 0.1644 | 0.1769 |
| Wheel odom | 3 | 22.6968 | 0.1384 | 22.6169 | 22.8566 |

## Final split: reliable/open vs under-panel/degraded

| Method | Segment | Samples | RMSE [m] | Median error [m] | p95 error [m] | Median ref sigma [m] |
|---|---|---:|---:|---:|---:|---:|
| FAST-LIO1 bag | MAIN_RELIABLE_OPEN_sigma_lt_0.30m | 41627 | 0.1393 | 0.1120 | 0.2736 | 0.0470 |
| FAST-LIO1 bag | UNDER_PANEL_OR_DEGRADED_sigma_ge_0.30m | 23618 | 0.3451 | 0.2854 | 0.5482 | 1.6530 |
| FAST-LIO1 bag | bad_reference_sigma_ge_1.00m | 18869 | 0.3813 | 0.3449 | 0.5520 | 1.6723 |
| FAST-LIO2 | MAIN_RELIABLE_OPEN_sigma_lt_0.30m | 2631 | 0.1384 | 0.1104 | 0.2791 | 0.0471 |
| FAST-LIO2 | UNDER_PANEL_OR_DEGRADED_sigma_ge_0.30m | 1593 | 0.2399 | 0.2132 | 0.3714 | 1.6490 |
| FAST-LIO2 | bad_reference_sigma_ge_1.00m | 1265 | 0.2567 | 0.2354 | 0.3750 | 1.6721 |
| KISS-ICP | MAIN_RELIABLE_OPEN_sigma_lt_0.30m | 1682 | 0.1272 | 0.1127 | 0.1998 | 0.0470 |
| KISS-ICP | UNDER_PANEL_OR_DEGRADED_sigma_ge_0.30m | 840 | 0.2829 | 0.2397 | 0.4494 | 1.6525 |
| KISS-ICP | bad_reference_sigma_ge_1.00m | 660 | 0.3132 | 0.2880 | 0.4520 | 1.6732 |
| LIO-SAM | MAIN_RELIABLE_OPEN_sigma_lt_0.30m | 850 | 0.1644 | 0.1033 | 0.3668 | 0.0471 |
| LIO-SAM | UNDER_PANEL_OR_DEGRADED_sigma_ge_0.30m | 428 | 0.3721 | 0.3004 | 0.5883 | 1.6527 |
| LIO-SAM | bad_reference_sigma_ge_1.00m | 338 | 0.4090 | 0.3709 | 0.5900 | 1.6724 |
| Wheel odom | MAIN_RELIABLE_OPEN_sigma_lt_0.30m | 10647 | 22.6169 | 11.7296 | 47.6403 | 0.0470 |
| Wheel odom | UNDER_PANEL_OR_DEGRADED_sigma_ge_0.30m | 6144 | 23.1638 | 11.8315 | 46.4261 | 1.6512 |
| Wheel odom | bad_reference_sigma_ge_1.00m | 4894 | 25.6791 | 17.9961 | 47.1416 | 1.6727 |

## Thesis wording

For the final benchmark, the best run for each method was selected based on RMSE in the reliable Fixposition-reference segment (`fixposition_sigma_xy_m < 0.30 m`). The remaining trajectory was reported separately as a degraded/under-panel segment and was not interpreted as hard ground truth. Wheel odometry was retained as a baseline, while a separate no-wheel figure set was generated to avoid scale distortion in the SLAM comparison plots.
