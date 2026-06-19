#!/usr/bin/env python3
"""
Analyze Fixposition reference reliability over a full bag replay.

Subscribes to:
- /fixposition/fpa/odomenu
- /fixposition/odometry_enu

Outputs:
- fixposition_reliability_summary.md
- fixposition_reliability_summary.csv
- fixposition_status_samples.csv
- fixposition_sigma_samples.csv
- fixposition_sigma_over_time.png
- fixposition_status_over_time.png

Terminal 1:
  python3 analyze_fixposition_reliability.py --out-dir analysis_results/fixposition_reliability

Terminal 2:
  python3 bag_republisher.py \
    --cloud-mode raw \
    --include /fixposition/fpa/odomenu /fixposition/odometry_enu
"""

import argparse
import csv
import math
import os
from collections import Counter
from dataclasses import dataclass
from datetime import datetime

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from nav_msgs.msg import Odometry
from fixposition_driver_msgs.msg import FpaOdomenu

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


TOPIC_FPA_ODOMENU = "/fixposition/fpa/odomenu"
TOPIC_ODOMETRY_ENU = "/fixposition/odometry_enu"


FUSION_STATUS_LEGACY = {
    -1: "UNSPECIFIED",
    0: "NONE",
    1: "VISION",
    2: "VIO",
    3: "IMU_GNSS",
    4: "VIO_GNSS",
}

IMU_BIAS_STATUS_LEGACY = {
    -1: "UNSPECIFIED",
    0: "NOT_CONVERGED",
    1: "CONVERGED",
}

GNSS_FIX_STATUS = {
    -1: "UNSPECIFIED",
    0: "UNKNOWN",
    1: "NOFIX",
    2: "DRONLY",
    3: "TIME",
    4: "S2D",
    5: "S3D",
    6: "S3D_DR",
    7: "RTK_FLOAT",
    8: "RTK_FIXED",
}

WHEELSPEED_STATUS_LEGACY = {
    -2: "UNSPECIFIED",
    -1: "NOT_ENABLED",
    0: "NONE_CONVERGED",
    1: "ONE_OR_MORE_CONVERGED",
}


@dataclass
class StatusSample:
    t: float
    fusion_status: int
    imu_bias_status: int
    gnss1_status: int
    gnss2_status: int
    wheelspeed_status: int
    sigma_xy_m: float
    cov_x: float
    cov_y: float


@dataclass
class SigmaSample:
    t: float
    sigma_xy_m: float
    cov_x: float
    cov_y: float
    cov_z: float


def stamp_to_sec(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def sigma_from_pose_cov(cov):
    cov_x = float(cov[0])
    cov_y = float(cov[7])
    cov_z = float(cov[14])
    sigma_xy = math.sqrt(max(cov_x + cov_y, 0.0))
    return sigma_xy, cov_x, cov_y, cov_z


def status_name(mapping, value):
    return mapping.get(int(value), f"UNKNOWN_{value}")


def percent(count, total):
    if total <= 0:
        return 0.0
    return 100.0 * float(count) / float(total)


def deduplicate_by_time(samples):
    by_t = {}
    for s in samples:
        by_t[round(s.t, 9)] = s
    return [by_t[k] for k in sorted(by_t.keys())]


class FixpositionReliabilityAnalyzer(Node):
    def __init__(self, out_dir):
        super().__init__("fixposition_reliability_analyzer")

        self.out_dir = out_dir
        os.makedirs(self.out_dir, exist_ok=True)

        self.status_samples = []
        self.sigma_samples = []

        qos_best_effort = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=200,
        )
        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=200,
        )

        self.create_subscription(FpaOdomenu, TOPIC_FPA_ODOMENU, self.odomenu_cb, qos_best_effort)
        self.create_subscription(FpaOdomenu, TOPIC_FPA_ODOMENU, self.odomenu_cb, qos_reliable)

        self.create_subscription(Odometry, TOPIC_ODOMETRY_ENU, self.odom_cb, qos_best_effort)
        self.create_subscription(Odometry, TOPIC_ODOMETRY_ENU, self.odom_cb, qos_reliable)

        self.timer = self.create_timer(5.0, self.print_status)

        self.get_logger().info("Fixposition reliability analyzer started.")
        self.get_logger().info(f"Listening to {TOPIC_FPA_ODOMENU}")
        self.get_logger().info(f"Listening to {TOPIC_ODOMETRY_ENU}")
        self.get_logger().info(f"Output directory: {self.out_dir}")
        self.get_logger().info("Stop with CTRL+C after bag replay finishes.")

    def odomenu_cb(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        sigma_xy, cov_x, cov_y, _ = sigma_from_pose_cov(msg.pose.covariance)

        self.status_samples.append(
            StatusSample(
                t=t,
                fusion_status=int(msg.fusion_status),
                imu_bias_status=int(msg.imu_bias_status),
                gnss1_status=int(msg.gnss1_status),
                gnss2_status=int(msg.gnss2_status),
                wheelspeed_status=int(msg.wheelspeed_status),
                sigma_xy_m=sigma_xy,
                cov_x=cov_x,
                cov_y=cov_y,
            )
        )

    def odom_cb(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        sigma_xy, cov_x, cov_y, cov_z = sigma_from_pose_cov(msg.pose.covariance)

        self.sigma_samples.append(
            SigmaSample(
                t=t,
                sigma_xy_m=sigma_xy,
                cov_x=cov_x,
                cov_y=cov_y,
                cov_z=cov_z,
            )
        )

    def print_status(self):
        self.get_logger().info(
            f"Samples: odomenu_status={len(self.status_samples)} | "
            f"odometry_enu_sigma={len(self.sigma_samples)}"
        )

    def finalize(self):
        print("\nProcessing Fixposition reliability analysis...")

        self.status_samples = deduplicate_by_time(self.status_samples)
        self.sigma_samples = deduplicate_by_time(self.sigma_samples)

        print(f"Status samples: {len(self.status_samples)}")
        print(f"Sigma samples:  {len(self.sigma_samples)}")

        save_status_samples(self.status_samples, self.out_dir)
        save_sigma_samples(self.sigma_samples, self.out_dir)

        summary_rows = compute_summary(self.status_samples, self.sigma_samples)
        save_summary_csv(summary_rows, self.out_dir)
        save_markdown_report(summary_rows, self.status_samples, self.sigma_samples, self.out_dir)

        make_sigma_plot(self.sigma_samples, self.out_dir)
        make_status_plot(self.status_samples, self.out_dir)

        print(f"\nDone. Results saved in:\n{self.out_dir}")
        print(f"\nOpen report with:\nless {self.out_dir}/fixposition_reliability_summary.md")


def save_status_samples(samples, out_dir):
    path = os.path.join(out_dir, "fixposition_status_samples.csv")
    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "time",
            "fusion_status",
            "fusion_status_name",
            "imu_bias_status",
            "imu_bias_status_name",
            "gnss1_status",
            "gnss1_status_name",
            "gnss2_status",
            "gnss2_status_name",
            "wheelspeed_status",
            "wheelspeed_status_name_legacy",
            "sigma_xy_m",
            "cov_x",
            "cov_y",
        ])

        for s in samples:
            writer.writerow([
                s.t,
                s.fusion_status,
                status_name(FUSION_STATUS_LEGACY, s.fusion_status),
                s.imu_bias_status,
                status_name(IMU_BIAS_STATUS_LEGACY, s.imu_bias_status),
                s.gnss1_status,
                status_name(GNSS_FIX_STATUS, s.gnss1_status),
                s.gnss2_status,
                status_name(GNSS_FIX_STATUS, s.gnss2_status),
                s.wheelspeed_status,
                status_name(WHEELSPEED_STATUS_LEGACY, s.wheelspeed_status),
                s.sigma_xy_m,
                s.cov_x,
                s.cov_y,
            ])


def save_sigma_samples(samples, out_dir):
    path = os.path.join(out_dir, "fixposition_sigma_samples.csv")
    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time", "sigma_xy_m", "cov_x", "cov_y", "cov_z"])
        for s in samples:
            writer.writerow([s.t, s.sigma_xy_m, s.cov_x, s.cov_y, s.cov_z])


def summarize_counter(label, counter, mapping, total):
    rows = []
    for value, count in sorted(counter.items()):
        rows.append({
            "metric": label,
            "value": int(value),
            "name": status_name(mapping, value),
            "count": int(count),
            "percentage": percent(count, total),
        })
    return rows


def compute_summary(status_samples, sigma_samples):
    rows = []

    total = len(status_samples)
    rows.extend(summarize_counter("fusion_status", Counter(s.fusion_status for s in status_samples), FUSION_STATUS_LEGACY, total))
    rows.extend(summarize_counter("imu_bias_status", Counter(s.imu_bias_status for s in status_samples), IMU_BIAS_STATUS_LEGACY, total))
    rows.extend(summarize_counter("gnss1_status", Counter(s.gnss1_status for s in status_samples), GNSS_FIX_STATUS, total))
    rows.extend(summarize_counter("gnss2_status", Counter(s.gnss2_status for s in status_samples), GNSS_FIX_STATUS, total))
    rows.extend(summarize_counter("wheelspeed_status", Counter(s.wheelspeed_status for s in status_samples), WHEELSPEED_STATUS_LEGACY, total))

    sigmas = np.array([s.sigma_xy_m for s in sigma_samples if not math.isnan(s.sigma_xy_m)])
    if len(sigmas) == 0:
        sigmas = np.array([s.sigma_xy_m for s in status_samples if not math.isnan(s.sigma_xy_m)])

    if len(sigmas) > 0:
        for name, value in [
            ("sigma_xy_min_m", np.min(sigmas)),
            ("sigma_xy_mean_m", np.mean(sigmas)),
            ("sigma_xy_median_m", np.median(sigmas)),
            ("sigma_xy_p95_m", np.percentile(sigmas, 95)),
            ("sigma_xy_max_m", np.max(sigmas)),
        ]:
            rows.append({
                "metric": "covariance_sigma",
                "value": "",
                "name": name,
                "count": "",
                "percentage": float(value),
            })

    return rows


def save_summary_csv(rows, out_dir):
    path = os.path.join(out_dir, "fixposition_reliability_summary.csv")
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["metric", "value", "name", "count", "percentage"])
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def save_markdown_report(rows, status_samples, sigma_samples, out_dir):
    path = os.path.join(out_dir, "fixposition_reliability_summary.md")

    total = len(status_samples)

    def pct_for(metric, value):
        for r in rows:
            if r["metric"] == metric and r["value"] == value:
                return float(r["percentage"])
        return 0.0

    fusion_vio_gnss = pct_for("fusion_status", 4)
    gnss1_fixed = pct_for("gnss1_status", 8)
    gnss2_fixed = pct_for("gnss2_status", 8)
    imu_conv = pct_for("imu_bias_status", 1)
    ws_active = pct_for("wheelspeed_status", 1)

    sigmas = np.array([s.sigma_xy_m for s in sigma_samples if not math.isnan(s.sigma_xy_m)])
    if len(sigmas) == 0:
        sigmas = np.array([s.sigma_xy_m for s in status_samples if not math.isnan(s.sigma_xy_m)])

    with open(path, "w") as f:
        f.write("# Fixposition reference reliability report\n\n")
        f.write(f"Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n\n")

        f.write("## Key interpretation\n\n")
        f.write(f"- Status samples analyzed: **{total}**\n")
        f.write(f"- Fusion status `4 = VIO_GNSS`: **{fusion_vio_gnss:.2f}%**\n")
        f.write(f"- GNSS1 status `8 = RTK_FIXED`: **{gnss1_fixed:.2f}%**\n")
        f.write(f"- GNSS2 status `8 = RTK_FIXED`: **{gnss2_fixed:.2f}%**\n")
        f.write(f"- IMU bias status `1 = CONVERGED`: **{imu_conv:.2f}%**\n")
        f.write(f"- Wheelspeed status `1 = ONE_OR_MORE_CONVERGED`: **{ws_active:.2f}%**\n\n")

        if len(sigmas) > 0:
            f.write("## Fixposition horizontal covariance\n\n")
            f.write(f"- Minimum sigma_xy: **{np.min(sigmas):.4f} m**\n")
            f.write(f"- Mean sigma_xy: **{np.mean(sigmas):.4f} m**\n")
            f.write(f"- Median sigma_xy: **{np.median(sigmas):.4f} m**\n")
            f.write(f"- 95th percentile sigma_xy: **{np.percentile(sigmas, 95):.4f} m**\n")
            f.write(f"- Maximum sigma_xy: **{np.max(sigmas):.4f} m**\n\n")

        f.write("## Status distributions\n\n")
        current = None
        for r in rows:
            if r["metric"] == "covariance_sigma":
                continue
            if r["metric"] != current:
                current = r["metric"]
                f.write(f"\n### {current}\n\n")
                f.write("| Value | Name | Count | Percentage |\n")
                f.write("|---:|---|---:|---:|\n")
            f.write(f"| {r['value']} | {r['name']} | {r['count']} | {float(r['percentage']):.2f}% |\n")

        f.write("\n## Thesis wording\n\n")
        f.write(
            "The Fixposition trajectory was used as the reference trajectory for quantitative evaluation. "
            "However, it is not treated as absolute ground truth. The recorded Fixposition status fields indicate "
            "which measurements contributed to the fused estimate, including VIO/GNSS fusion status, GNSS RTK status, "
            "IMU bias convergence and wheel-speed status. The reported pose covariance was used as an additional "
            "reference-quality indicator.\n"
        )


def make_sigma_plot(samples, out_dir):
    if not samples:
        return

    t0 = samples[0].t
    times = np.array([s.t - t0 for s in samples])
    sigmas = np.array([s.sigma_xy_m for s in samples])

    plt.figure(figsize=(12, 5))
    plt.plot(times, sigmas, label="Fixposition sigma_xy")
    plt.xlabel("Time [s]")
    plt.ylabel("Horizontal sigma_xy [m]")
    plt.title("Fixposition reported horizontal uncertainty over time")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(out_dir, "fixposition_sigma_over_time.png"), dpi=200)
    plt.close()


def make_status_plot(samples, out_dir):
    if not samples:
        return

    t0 = samples[0].t
    times = np.array([s.t - t0 for s in samples])

    plt.figure(figsize=(12, 6))
    plt.plot(times, [s.fusion_status for s in samples], label="fusion_status")
    plt.plot(times, [s.gnss1_status for s in samples], label="gnss1_status")
    plt.plot(times, [s.gnss2_status for s in samples], label="gnss2_status")
    plt.plot(times, [s.wheelspeed_status for s in samples], label="wheelspeed_status")
    plt.xlabel("Time [s]")
    plt.ylabel("Status code")
    plt.title("Fixposition status codes over time")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(out_dir, "fixposition_status_over_time.png"), dpi=200)
    plt.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out-dir", default=None)
    parser.add_argument("--base-out-dir", default="analysis_results")
    args = parser.parse_args()

    if args.out_dir:
        out_dir = args.out_dir
    else:
        out_dir = os.path.join(
            args.base_out_dir,
            "fixposition_reliability_" + datetime.now().strftime("%Y%m%d_%H%M%S"),
        )

    rclpy.init()
    node = FixpositionReliabilityAnalyzer(out_dir)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finalize()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
