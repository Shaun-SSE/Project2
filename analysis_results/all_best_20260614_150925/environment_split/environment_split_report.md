# Environment split localization report

Split rule:

- Open air: `fixposition_sigma_xy_m < 0.30 m`
- Under panels: `fixposition_sigma_xy_m >= 0.30 m`

The metrics are computed from the already matched and globally aligned CSV files. This preserves the same alignment for the whole route and avoids artificially improving each segment by re-aligning it independently.

## Results

| Method | Segment | Samples | Duration [s] | Distance [m] | 2D RMSE [m] | MAE [m] | P95 [m] | Max [m] | Mean confidence | Mean sigma [m] |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| KISS-ICP | open_air | 2552 | 450.1 | 197.9 | 0.1354 | 0.1270 | 0.2106 | 0.2854 | 0.868 | 0.052 |
| FAST-LIO2_live | open_air | 2631 | 449.5 | 197.9 | 0.1384 | 0.1249 | 0.2791 | 0.3549 | 0.868 | 0.052 |
| FAST-LIO1_bag | open_air | 52490 | 449.9 | 198.3 | 0.1432 | 0.1196 | 0.2796 | 0.3314 | 0.863 | 0.052 |
| LIO-SAM | open_air | 1289 | 449.5 | 197.7 | 0.1769 | 0.1432 | 0.3766 | 0.4476 | 0.813 | 0.052 |
| Wheel_odom | open_air | 13363 | 450.1 | 198.4 | 22.8566 | 17.9967 | 46.2119 | 48.0409 | 0.000 | 0.052 |
| FAST-LIO2_live | under_panels | 1593 | 174.2 | 87.6 | 0.2399 | 0.2227 | 0.3714 | 0.4085 | 0.665 | 1.393 |
| KISS-ICP | under_panels | 1515 | 174.2 | 87.7 | 0.2781 | 0.2475 | 0.4354 | 0.4759 | 0.609 | 1.394 |
| FAST-LIO1_bag | under_panels | 30971 | 174.2 | 88.0 | 0.3431 | 0.3003 | 0.5451 | 0.5742 | 0.517 | 1.392 |
| LIO-SAM | under_panels | 776 | 174.0 | 87.3 | 0.3697 | 0.3293 | 0.5824 | 0.6098 | 0.471 | 1.391 |
| Wheel_odom | under_panels | 8229 | 174.3 | 88.2 | 22.1501 | 17.3478 | 44.8883 | 47.9774 | 0.000 | 1.393 |

## Generated plots

- `rmse_environment_split.png`
- `error_distribution_environment_split.png`
- `fixposition_sigma_environment_split.png`

## Generated CSV files

- `environment_split_summary.csv`
- Per-method `*_open_air_samples.csv`
- Per-method `*_under_panels_samples.csv`
