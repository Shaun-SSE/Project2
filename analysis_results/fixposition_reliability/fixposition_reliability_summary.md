# Fixposition reference reliability report

Generated: 2026-06-14 18:49:03

## Key interpretation

- Status samples analyzed: **9081**
- Fusion status `4 = VIO_GNSS`: **100.00%**
- GNSS1 status `8 = RTK_FIXED`: **63.63%**
- GNSS2 status `8 = RTK_FIXED`: **63.64%**
- IMU bias status `1 = CONVERGED`: **100.00%**
- Wheelspeed status `1 = ONE_OR_MORE_CONVERGED`: **100.00%**

## Fixposition horizontal covariance

- Minimum sigma_xy: **0.0255 m**
- Mean sigma_xy: **0.5298 m**
- Median sigma_xy: **0.0511 m**
- 95th percentile sigma_xy: **1.7155 m**
- Maximum sigma_xy: **1.7826 m**

## Status distributions


### fusion_status

| Value | Name | Count | Percentage |
|---:|---|---:|---:|
| 4 | VIO_GNSS | 9081 | 100.00% |

### imu_bias_status

| Value | Name | Count | Percentage |
|---:|---|---:|---:|
| 1 | CONVERGED | 9081 | 100.00% |

### gnss1_status

| Value | Name | Count | Percentage |
|---:|---|---:|---:|
| 5 | S3D | 899 | 9.90% |
| 7 | RTK_FLOAT | 2404 | 26.47% |
| 8 | RTK_FIXED | 5778 | 63.63% |

### gnss2_status

| Value | Name | Count | Percentage |
|---:|---|---:|---:|
| 5 | S3D | 1818 | 20.02% |
| 7 | RTK_FLOAT | 1484 | 16.34% |
| 8 | RTK_FIXED | 5779 | 63.64% |

### wheelspeed_status

| Value | Name | Count | Percentage |
|---:|---|---:|---:|
| 1 | ONE_OR_MORE_CONVERGED | 9081 | 100.00% |

## Thesis wording

The Fixposition trajectory was used as the reference trajectory for quantitative evaluation. However, it is not treated as absolute ground truth. The recorded Fixposition status fields indicate which measurements contributed to the fused estimate, including VIO/GNSS fusion status, GNSS RTK status, IMU bias convergence and wheel-speed status. The reported pose covariance was used as an additional reference-quality indicator.
