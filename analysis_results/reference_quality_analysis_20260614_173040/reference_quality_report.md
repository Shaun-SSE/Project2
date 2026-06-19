# Localization results filtered by Fixposition reference quality

Generated: 2026-06-14 19:03:39

## Why this analysis is needed

The Fixposition trajectory is a fused reference trajectory, not absolute ground truth. Because the reported horizontal uncertainty increases strongly during part of the recording, the localization methods are evaluated separately for reliable and degraded reference segments.

## Reference-quality thresholds

- Excellent: `sigma_xy < 0.10 m`
- Main usable: `sigma_xy < 0.30 m`
- Degraded: `0.30 m <= sigma_xy < 1.00 m`
- Bad / not suitable as hard reference: `sigma_xy >= 1.00 m`

## Main result: reliable Fixposition reference only

| Rank | Method | Samples | RMSE [m] | MAE [m] | Median error [m] | p95 error [m] | Median ref sigma [m] | Sample share [%] |
|---:|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | KISS-ICP | 1699 | 0.1286 | 0.1203 | 0.1158 | 0.2040 | 0.0470 | 66.45 |
| 2 | FAST-LIO1 bag | 41627 | 0.1393 | 0.1155 | 0.1120 | 0.2736 | 0.0470 | 63.80 |
| 3 | FAST-LIO2 | 2043 | 0.1416 | 0.1231 | 0.1019 | 0.3146 | 0.0471 | 62.19 |
| 4 | LIO-SAM | 839 | 0.1738 | 0.1403 | 0.1118 | 0.3789 | 0.0472 | 66.32 |
| 5 | Wheel odom | 10647 | 22.6169 | 17.8581 | 11.7296 | 47.6403 | 0.0470 | 63.41 |

## Full summary

| Method | Segment | Samples | Share [%] | RMSE [m] | Median error [m] | p95 error [m] | Median ref sigma [m] | p95 ref sigma [m] |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| FAST-LIO1 bag | all_samples | 65245 | 100.00 | 0.2356 | 0.1382 | 0.5285 | 0.0513 | 1.7165 |
| FAST-LIO1 bag | excellent_sigma_lt_0.10m | 40211 | 61.63 | 0.1344 | 0.1042 | 0.2684 | 0.0468 | 0.0567 |
| FAST-LIO1 bag | good_sigma_0.10_0.30m | 1416 | 2.17 | 0.2392 | 0.2460 | 0.2868 | 0.2082 | 0.2877 |
| FAST-LIO1 bag | degraded_sigma_0.30_1.00m | 4749 | 7.28 | 0.1208 | 0.1078 | 0.2029 | 0.6319 | 0.9657 |
| FAST-LIO1 bag | bad_sigma_ge_1.00m | 18869 | 28.92 | 0.3813 | 0.3449 | 0.5520 | 1.6723 | 1.7721 |
| FAST-LIO1 bag | MAIN_USABLE_sigma_lt_0.30m | 41627 | 63.80 | 0.1393 | 0.1120 | 0.2736 | 0.0470 | 0.0706 |
| FAST-LIO1 bag | NOT_MAIN_sigma_ge_0.30m | 23618 | 36.20 | 0.3451 | 0.2854 | 0.5482 | 1.6530 | 1.7686 |
| FAST-LIO2 | all_samples | 3285 | 100.00 | 0.2027 | 0.1323 | 0.4187 | 0.0519 | 1.7267 |
| FAST-LIO2 | excellent_sigma_lt_0.10m | 1965 | 59.82 | 0.1302 | 0.1001 | 0.2360 | 0.0469 | 0.0573 |
| FAST-LIO2 | good_sigma_0.10_0.30m | 78 | 2.37 | 0.3131 | 0.3090 | 0.3614 | 0.2138 | 0.2873 |
| FAST-LIO2 | degraded_sigma_0.30_1.00m | 256 | 7.79 | 0.1624 | 0.1421 | 0.2729 | 0.6394 | 0.9611 |
| FAST-LIO2 | bad_sigma_ge_1.00m | 986 | 30.02 | 0.2973 | 0.2736 | 0.4509 | 1.6749 | 1.7763 |
| FAST-LIO2 | MAIN_USABLE_sigma_lt_0.30m | 2043 | 62.19 | 0.1416 | 0.1019 | 0.3146 | 0.0471 | 0.0888 |
| FAST-LIO2 | NOT_MAIN_sigma_ge_0.30m | 1242 | 37.81 | 0.2750 | 0.2376 | 0.4467 | 1.6569 | 1.7717 |
| KISS-ICP | all_samples | 2557 | 100.00 | 0.1930 | 0.1313 | 0.4114 | 0.0507 | 1.7112 |
| KISS-ICP | excellent_sigma_lt_0.10m | 1637 | 64.02 | 0.1257 | 0.1147 | 0.1989 | 0.0469 | 0.0566 |
| KISS-ICP | good_sigma_0.10_0.30m | 62 | 2.42 | 0.1894 | 0.1832 | 0.2312 | 0.1993 | 0.2901 |
| KISS-ICP | degraded_sigma_0.30_1.00m | 181 | 7.08 | 0.1185 | 0.1155 | 0.1779 | 0.6512 | 0.9616 |
| KISS-ICP | bad_sigma_ge_1.00m | 677 | 26.48 | 0.3090 | 0.2840 | 0.4410 | 1.6723 | 1.7704 |
| KISS-ICP | MAIN_USABLE_sigma_lt_0.30m | 1699 | 66.45 | 0.1286 | 0.1158 | 0.2040 | 0.0470 | 0.0737 |
| KISS-ICP | NOT_MAIN_sigma_ge_0.30m | 858 | 33.55 | 0.2798 | 0.2353 | 0.4383 | 1.6513 | 1.7659 |
| LIO-SAM | all_samples | 1265 | 100.00 | 0.2623 | 0.1791 | 0.5573 | 0.0508 | 1.7056 |
| LIO-SAM | excellent_sigma_lt_0.10m | 809 | 63.95 | 0.1671 | 0.1008 | 0.3780 | 0.0469 | 0.0564 |
| LIO-SAM | good_sigma_0.10_0.30m | 30 | 2.37 | 0.3042 | 0.2898 | 0.3878 | 0.2122 | 0.2923 |
| LIO-SAM | degraded_sigma_0.30_1.00m | 88 | 6.96 | 0.1812 | 0.1725 | 0.2408 | 0.6377 | 0.9665 |
| LIO-SAM | bad_sigma_ge_1.00m | 338 | 26.72 | 0.4171 | 0.3887 | 0.5940 | 1.6700 | 1.7652 |
| LIO-SAM | MAIN_USABLE_sigma_lt_0.30m | 839 | 66.32 | 0.1738 | 0.1118 | 0.3789 | 0.0472 | 0.0671 |
| LIO-SAM | NOT_MAIN_sigma_ge_0.30m | 426 | 33.68 | 0.3806 | 0.3086 | 0.5922 | 1.6480 | 1.7595 |
| Wheel odom | all_samples | 16791 | 100.00 | 22.8185 | 11.7736 | 47.6386 | 0.0515 | 1.7192 |
| Wheel odom | excellent_sigma_lt_0.10m | 10259 | 61.10 | 23.0171 | 12.6825 | 47.6403 | 0.0468 | 0.0568 |
| Wheel odom | good_sigma_0.10_0.30m | 388 | 2.31 | 5.3470 | 5.3468 | 5.3592 | 0.2082 | 0.2902 |
| Wheel odom | degraded_sigma_0.30_1.00m | 1250 | 7.44 | 7.4534 | 5.3478 | 5.3659 | 0.6391 | 0.9653 |
| Wheel odom | bad_sigma_ge_1.00m | 4894 | 29.15 | 25.6791 | 17.9961 | 47.1416 | 1.6727 | 1.7756 |
| Wheel odom | MAIN_USABLE_sigma_lt_0.30m | 10647 | 63.41 | 22.6169 | 11.7296 | 47.6403 | 0.0470 | 0.0794 |
| Wheel odom | NOT_MAIN_sigma_ge_0.30m | 6144 | 36.59 | 23.1638 | 11.8315 | 46.4261 | 1.6512 | 1.7702 |

## Thesis wording

The localization methods are evaluated with respect to the Fixposition fused reference trajectory. Since the Fixposition reference itself reports degraded horizontal uncertainty during part of the recording, the main RMSE comparison is based only on samples with `sigma_xy < 0.30 m`. Segments with higher reference uncertainty are reported separately and are not interpreted as hard ground truth.
