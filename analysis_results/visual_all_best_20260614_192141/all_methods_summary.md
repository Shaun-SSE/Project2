# All-method localization benchmark

Generated: 2026-06-14 19:53:44

Reference: `/fixposition/odometry_enu`

Timestamp matching tolerance: `0.020 s`

| Rank | Method | 2D RMSE [m] | 3D RMSE [m] | MAE [m] | P95 [m] | Max [m] | Yaw RMSE [deg] | Matched samples |
|---:|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | KISS-ICP | 0.1935 | 0.2556 | 0.1631 | 0.4196 | 0.4790 | 2.14 | 2522 |
| 2 | FAST-LIO2_live | 0.1945 | 0.4215 | 0.1657 | 0.3806 | 0.5363 | 2.19 | 3255 |
| 3 | FAST-LIO1_bag | 0.2360 | 0.9414 | 0.1837 | 0.5280 | 0.5763 | 2.09 | 64899 |
| 4 | LIO-SAM | 0.2537 | 0.3029 | 0.1983 | 0.5440 | 0.6498 | 2.13 | 1278 |
| 5 | Wheel_odom | 22.8185 | 22.8203 | 17.9810 | 47.6386 | 49.5021 | 37.96 | 16791 |

## Sample counts

| Topic/method | Samples |
|---|---:|
| Fixposition | 11092 |
| FAST-LIO1_bag | 86479 |
| FAST-LIO2_live | 4353 |
| KISS-ICP | 4283 |
| LIO-SAM | 2168 |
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
