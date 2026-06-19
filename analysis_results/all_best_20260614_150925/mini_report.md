# All-method localization benchmark

Generated: 2026-06-14 15:40:36

Reference: `/fixposition/odometry_enu`

Timestamp matching tolerance: `0.050 s`

| Rank | Method | 2D RMSE [m] | 3D RMSE [m] | MAE [m] | P95 [m] | Max [m] | Yaw RMSE [deg] | Matched samples |
|---:|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | FAST-LIO2_live | 0.1834 | 0.4049 | 0.1618 | 0.3423 | 0.4085 | 2.15 | 4224 |
| 2 | KISS-ICP | 0.2008 | 0.2565 | 0.1719 | 0.4177 | 0.4759 | 2.18 | 4067 |
| 3 | FAST-LIO1_bag | 0.2379 | 0.9482 | 0.1867 | 0.5260 | 0.5742 | 2.09 | 83461 |
| 4 | LIO-SAM | 0.2663 | 0.3608 | 0.2131 | 0.5497 | 0.6098 | 2.13 | 2065 |
| 5 | Wheel_odom | 22.5899 | 22.5917 | 17.7494 | 46.2107 | 48.0409 | 37.71 | 21592 |

## Sample counts

| Topic/method | Samples |
|---|---:|
| Fixposition | 11092 |
| FAST-LIO1_bag | 86906 |
| FAST-LIO2_live | 4409 |
| KISS-ICP | 4262 |
| LIO-SAM | 2169 |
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
