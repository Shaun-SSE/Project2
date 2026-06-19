# Localization comparison with Fixposition reference reliability

Generated: 2026-06-14 18:57:26

## Purpose

This analysis compares the localization methods against the Fixposition fused reference trajectory, while explicitly accounting for the reliability of the Fixposition reference itself. The reference is therefore not treated as absolute ground truth.

## Thresholds used

- Excellent reference: `sigma_xy < 0.1 m`
- Main usable reference: `sigma_xy < 0.3 m`
- Degraded reference: `0.3 m <= sigma_xy < 1 m`
- Bad reference: `sigma_xy >= 1 m`
- Max time difference for matching reliability samples: `0.05 s`

## Method files processed

- `fast_lio1_bag_matched.csv`
- `fast_lio2_live_matched.csv`
- `kiss_icp_matched.csv`
- `lio_sam_matched.csv`
- `wheel_odom_matched.csv`

## Main result: usable Fixposition reference only

| Rank | Method | Samples | RMSE 2D [m] | MAE 2D [m] | Median error [m] | p95 error [m] | Median sigma [m] | RTK fixed both [%] |
|---:|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | fast_lio1_bag | 0 | nan | nan | nan | nan | nan | nan |
| 2 | fast_lio2_live | 0 | nan | nan | nan | nan | nan | nan |
| 3 | kiss_icp | 0 | nan | nan | nan | nan | nan | nan |
| 4 | lio_sam | 0 | nan | nan | nan | nan | nan | nan |
| 5 | wheel_odom | 0 | nan | nan | nan | nan | nan | nan |

## Full segment summary

| Method | Segment | Samples | RMSE 2D [m] | Median sigma [m] | p95 sigma [m] | RTK fixed both [%] |
|---|---|---:|---:|---:|---:|---:|
| fast_lio1_bag | all_samples | 0 |  |  |  |  |
| fast_lio1_bag | main_usable_sigma_lt_0.3m | 0 |  |  |  |  |
| fast_lio1_bag | not_main_reference_sigma_ge_0.3m | 0 |  |  |  |  |
| fast_lio1_bag | both_gnss_rtk_fixed | 0 |  |  |  |  |
| fast_lio1_bag | not_both_gnss_rtk_fixed | 0 |  |  |  |  |
| fast_lio2_live | all_samples | 0 |  |  |  |  |
| fast_lio2_live | main_usable_sigma_lt_0.3m | 0 |  |  |  |  |
| fast_lio2_live | not_main_reference_sigma_ge_0.3m | 0 |  |  |  |  |
| fast_lio2_live | both_gnss_rtk_fixed | 0 |  |  |  |  |
| fast_lio2_live | not_both_gnss_rtk_fixed | 0 |  |  |  |  |
| kiss_icp | all_samples | 0 |  |  |  |  |
| kiss_icp | main_usable_sigma_lt_0.3m | 0 |  |  |  |  |
| kiss_icp | not_main_reference_sigma_ge_0.3m | 0 |  |  |  |  |
| kiss_icp | both_gnss_rtk_fixed | 0 |  |  |  |  |
| kiss_icp | not_both_gnss_rtk_fixed | 0 |  |  |  |  |
| lio_sam | all_samples | 0 |  |  |  |  |
| lio_sam | main_usable_sigma_lt_0.3m | 0 |  |  |  |  |
| lio_sam | not_main_reference_sigma_ge_0.3m | 0 |  |  |  |  |
| lio_sam | both_gnss_rtk_fixed | 0 |  |  |  |  |
| lio_sam | not_both_gnss_rtk_fixed | 0 |  |  |  |  |
| wheel_odom | all_samples | 0 |  |  |  |  |
| wheel_odom | main_usable_sigma_lt_0.3m | 0 |  |  |  |  |
| wheel_odom | not_main_reference_sigma_ge_0.3m | 0 |  |  |  |  |
| wheel_odom | both_gnss_rtk_fixed | 0 |  |  |  |  |
| wheel_odom | not_both_gnss_rtk_fixed | 0 |  |  |  |  |

## Thesis wording

The localization methods were evaluated against the Fixposition fused reference trajectory. Because the Fixposition output is itself a fused estimate and its reported uncertainty varies strongly over the recording, the main RMSE comparison was computed only for samples where the Fixposition horizontal uncertainty was below 0.3 m. Segments with higher Fixposition uncertainty were reported separately and not treated as hard ground truth.
