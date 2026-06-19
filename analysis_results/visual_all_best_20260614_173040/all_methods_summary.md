# All-method localization benchmark

Generated: 2026-06-14 18:02:42

Reference: `/fixposition/odometry_enu`

Timestamp matching tolerance: `0.020 s`

| Rank | Method | 2D RMSE [m] | 3D RMSE [m] | MAE [m] | P95 [m] | Max [m] | Yaw RMSE [deg] | Matched samples |
|---:|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | KISS-ICP | 0.1930 | 0.2491 | 0.1639 | 0.4114 | 0.4665 | 2.15 | 2557 |
| 2 | FAST-LIO2_live | 0.2027 | 0.4536 | 0.1707 | 0.4187 | 0.4858 | 2.08 | 3285 |
| 3 | FAST-LIO1_bag | 0.2356 | 0.9391 | 0.1831 | 0.5285 | 0.5768 | 2.09 | 65245 |
| 4 | LIO-SAM | 0.2623 | 0.4529 | 0.2086 | 0.5573 | 0.6291 | 2.15 | 1265 |
| 5 | Wheel_odom | 22.8185 | 22.8203 | 17.9810 | 47.6386 | 49.5021 | 37.96 | 16791 |

## Sample counts

| Topic/method | Samples |
|---|---:|
| Fixposition | 11092 |
| FAST-LIO1_bag | 86906 |
| FAST-LIO2_live | 4382 |
| KISS-ICP | 4335 |
| LIO-SAM | 2180 |
| Wheel_odom | 22506 |

## Generated files

- `summary.csv`
- `ranked_summary.csv`
- `statistics.txt`
- `trajectory_comparison.png`
- `error_over_time.png`
- `confidence_over_time.png`
- `fixposition_uncertainty.png`
- `rmse_comparison.png`
- `z_over_time_diagnostic.png`
- `speed_over_time_diagnostic.png`
- `signal_diagnostics.csv`
- per-method `*_matched.csv` files
