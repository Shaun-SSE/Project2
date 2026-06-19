# Mini Localization Evaluation Report

Generated automatically: 2026-06-14 12:54:52

## Goal

This report compares KISS-ICP and LIO-SAM against the Fixposition reference trajectory using synchronized ROS odometry topics.

## Input topics

- KISS-ICP: `/odometry/filtered`
- LIO-SAM: `/lio_sam/mapping/odometry`
- Reference: `/fixposition/odometry_enu`

## Available samples

- KISS-ICP samples: 6708
- LIO-SAM samples: 2204
- Fixposition samples: 10976

## Method

Each estimated trajectory was timestamp-matched to the nearest Fixposition sample within 0.05 s. The estimated XY trajectory was then rigidly aligned to the reference trajectory using a 2D Umeyama alignment without scale correction. Position error was computed after alignment.

## Results summary

| Method | RAW RMSE [m] | ALIGNED RMSE [m] | 3D RMSE [m] | MAE aligned [m] | P95 aligned [m] | Max aligned [m] |
|---|---:|---:|---:|---:|---:|---:|
| KISS-ICP | 252.9573 | 0.2796 | 0.3971 | 0.2410 | 0.5381 | 0.6169 |
| LIO-SAM | 253.2602 | 0.2617 | 0.3867 | 0.2100 | 0.5528 | 0.6139 |

## Main finding

The best-performing method in this run was **LIO-SAM** with a 2D RMSE of **0.262 m**.

## Confidence interpretation

Fixposition provides pose covariance, which is used to estimate its horizontal uncertainty. KISS-ICP and LIO-SAM do not provide full covariance on the used odometry topics, so their confidence is estimated externally from their agreement with the Fixposition reference. This should be interpreted as an evaluation confidence score, not as a true internal SLAM uncertainty.

## Generated plots

- `trajectory_comparison.png`: aligned trajectories.
- `error_over_time.png`: 2D localization error over time.
- `confidence_over_time.png`: external confidence score over time.
- `fixposition_uncertainty.png`: Fixposition reported horizontal uncertainty.
- `rmse_comparison.png`: RMSE comparison between methods.

- `z_over_time_diagnostic.png`: Z drift and height jumps.
- `speed_over_time_diagnostic.png`: velocity spike detection.
- `signal_diagnostics.csv`: raw signal health metrics.
## Files generated

- `summary.csv`
- `statistics.txt`
- `fast_lio_matched.csv`
- `lio_sam_matched.csv`
