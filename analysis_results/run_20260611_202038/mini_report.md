# Mini Localization Evaluation Report

Generated automatically: 2026-06-11 20:29:30

## Goal

This report compares FAST-LIO and LIO-SAM against the Fixposition reference trajectory using synchronized ROS odometry topics.

## Input topics

- FAST-LIO: `/fast_limo/odometry`
- LIO-SAM: `/lio_sam/mapping/odometry`
- Reference: `/fixposition/odometry_enu`

## Available samples

- FAST-LIO samples: 86242
- LIO-SAM samples: 2198
- Fixposition samples: 10989

## Method

Each estimated trajectory was timestamp-matched to the nearest Fixposition sample within 0.05 s. The estimated XY trajectory was then rigidly aligned to the reference trajectory using a 2D Umeyama alignment without scale correction. Position error was computed after alignment.

## Results summary

| Method | RAW RMSE [m] | ALIGNED RMSE [m] | 3D RMSE [m] | MAE aligned [m] | P95 aligned [m] | Max aligned [m] |
|---|---:|---:|---:|---:|---:|---:|
| FAST-LIO | 254.7678 | 0.2362 | 0.9427 | 0.1840 | 0.5278 | 0.5759 |
| LIO-SAM | 252.6602 | 0.2584 | 0.3473 | 0.2055 | 0.5507 | 0.6155 |

## Main finding

The best-performing method in this run was **FAST-LIO** with a 2D RMSE of **0.236 m**.

## Confidence interpretation

Fixposition provides pose covariance, which is used to estimate its horizontal uncertainty. FAST-LIO and LIO-SAM do not provide full covariance on the used odometry topics, so their confidence is estimated externally from their agreement with the Fixposition reference. This should be interpreted as an evaluation confidence score, not as a true internal SLAM uncertainty.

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
