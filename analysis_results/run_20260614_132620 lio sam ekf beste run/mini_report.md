# Mini Localization Evaluation Report

Generated automatically: 2026-06-14 13:39:02

## Goal

This report compares KISS-ICP and LIO-SAM against the Fixposition reference trajectory using synchronized ROS odometry topics.

## Input topics

- KISS-ICP: `/odometry/filtered`
- LIO-SAM: `/lio_sam/mapping/odometry`
- Reference: `/fixposition/odometry_enu`

## Available samples

- KISS-ICP samples: 6703
- LIO-SAM samples: 2203
- Fixposition samples: 11016

## Method

Each estimated trajectory was timestamp-matched to the nearest Fixposition sample within 0.05 s. The estimated XY trajectory was then rigidly aligned to the reference trajectory using a 2D Umeyama alignment without scale correction. Position error was computed after alignment.

## Results summary

| Method | RAW RMSE [m] | ALIGNED RMSE [m] | 3D RMSE [m] | MAE aligned [m] | P95 aligned [m] | Max aligned [m] |
|---|---:|---:|---:|---:|---:|---:|
| KISS-ICP | 253.2422 | 0.2694 | 0.3906 | 0.2311 | 0.5370 | 0.6661 |
| LIO-SAM | 252.2417 | 0.2501 | 0.3139 | 0.1969 | 0.5356 | 0.6392 |

## Main finding

The best-performing method in this run was **LIO-SAM** with a 2D RMSE of **0.250 m**.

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
