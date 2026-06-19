# Mini Localization Evaluation Report

Generated automatically: 2026-06-11 13:00:59

## Goal

This report compares FAST-LIO and LIO-SAM against the Fixposition reference trajectory using synchronized ROS odometry topics.

## Input topics

- FAST-LIO: `/fast_limo/odometry`
- LIO-SAM: `/lio_sam/mapping/odometry`
- Reference: `/fixposition/odometry_enu`

## Available samples

- FAST-LIO samples: 85881
- LIO-SAM samples: 0
- Fixposition samples: 10944

## Method

Each estimated trajectory was timestamp-matched to the nearest Fixposition sample within 0.05 s. The estimated XY trajectory was then rigidly aligned to the reference trajectory using a 2D Umeyama alignment without scale correction. Position error was computed after alignment.

## Results summary

| Method | 2D RMSE [m] | 3D RMSE [m] | MAE [m] | P95 [m] | Max [m] | Mean confidence |
|---|---:|---:|---:|---:|---:|---:|
| FAST-LIO | 0.2388 | 0.9537 | 0.1880 | 0.5248 | 0.5728 | 0.7320 |

## Main finding

The best-performing method in this run was **FAST-LIO** with a 2D RMSE of **0.239 m**.

## Confidence interpretation

Fixposition provides pose covariance, which is used to estimate its horizontal uncertainty. FAST-LIO and LIO-SAM do not provide full covariance on the used odometry topics, so their confidence is estimated externally from their agreement with the Fixposition reference. This should be interpreted as an evaluation confidence score, not as a true internal SLAM uncertainty.

## Generated plots

- `trajectory_comparison.png`: aligned trajectories.
- `error_over_time.png`: 2D localization error over time.
- `confidence_over_time.png`: external confidence score over time.
- `fixposition_uncertainty.png`: Fixposition reported horizontal uncertainty.
- `rmse_comparison.png`: RMSE comparison between methods.

## Files generated

- `summary.csv`
- `statistics.txt`
- `fast_lio_matched.csv`
- `lio_sam_matched.csv`
