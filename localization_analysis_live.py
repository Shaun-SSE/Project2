#!/usr/bin/env python3

import os
import math
import csv
import time
from dataclasses import dataclass
from datetime import datetime

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

import numpy as np
import matplotlib.pyplot as plt


BASE_OUT_DIR = "analysis_results"

TOPIC_FAST_LIO = "/fast_lio2/odometry"
TOPIC_LIO_SAM = "/lio_sam/mapping/odometry"
TOPIC_FIXPOSITION = "/fixposition/odometry_enu"


@dataclass
class PoseSample:
    t: float
    x: float
    y: float
    z: float
    yaw: float
    cov_x: float = math.nan
    cov_y: float = math.nan
    cov_z: float = math.nan


def make_run_dir():
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = os.path.join(BASE_OUT_DIR, f"run_{timestamp}")
    os.makedirs(out_dir, exist_ok=True)
    return out_dir


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class LocalizationAnalyzer(Node):
    def __init__(self):
        super().__init__("localization_analysis_live")

        self.fast = []
        self.lio = []
        self.fix = []
        self.start_wall_time = time.time()

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=100
        )

        self.create_subscription(Odometry, TOPIC_FAST_LIO, self.fast_cb, qos)
        self.create_subscription(Odometry, TOPIC_LIO_SAM, self.lio_cb, qos)
        self.create_subscription(Odometry, TOPIC_FIXPOSITION, self.fix_cb, qos)

        self.get_logger().info("Localization analyzer started.")
        self.get_logger().info(f"Listening to {TOPIC_FAST_LIO}")
        self.get_logger().info(f"Listening to {TOPIC_LIO_SAM}")
        self.get_logger().info(f"Listening to {TOPIC_FIXPOSITION}")
        self.get_logger().info("Press CTRL+C when the run is finished.")

    def odom_to_sample(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        cov = msg.pose.covariance

        return PoseSample(
            t=stamp_to_sec(msg.header.stamp),
            x=p.x,
            y=p.y,
            z=p.z,
            yaw=yaw_from_quat(q),
            cov_x=cov[0],
            cov_y=cov[7],
            cov_z=cov[14],
        )

    def fast_cb(self, msg):
        self.fast.append(self.odom_to_sample(msg))

    def lio_cb(self, msg):
        self.lio.append(self.odom_to_sample(msg))

    def fix_cb(self, msg):
        self.fix.append(self.odom_to_sample(msg))


def nearest_match(est, ref, max_dt=0.05):
    if len(est) == 0 or len(ref) == 0:
        return []

    ref_times = np.array([s.t for s in ref])
    matched = []

    for s in est:
        idx = np.argmin(np.abs(ref_times - s.t))
        dt = abs(ref_times[idx] - s.t)

        if dt <= max_dt:
            matched.append((s, ref[idx], dt))

    return matched


def samples_to_xy(samples):
    return np.array([[s.x, s.y] for s in samples])


def umeyama_2d_align(est_xy, ref_xy):
    """
    Rigid 2D alignment without scale correction.
    Aligns estimated trajectory to reference trajectory.
    """
    mu_est = est_xy.mean(axis=0)
    mu_ref = ref_xy.mean(axis=0)

    X = est_xy - mu_est
    Y = ref_xy - mu_ref

    H = X.T @ Y
    U, _, Vt = np.linalg.svd(H)

    R = Vt.T @ U.T

    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T @ U.T

    t = mu_ref - R @ mu_est
    aligned = (R @ est_xy.T).T + t

    return aligned, R, t


def compute_distance_traveled(ref_xy):
    if len(ref_xy) < 2:
        return 0.0
    diffs = np.diff(ref_xy, axis=0)
    return float(np.sum(np.linalg.norm(diffs, axis=1)))


def compute_metrics(name, est_samples, fix_samples):
    matched = nearest_match(est_samples, fix_samples, max_dt=0.02)

    if len(matched) < 10:
        return None

    est = [m[0] for m in matched]
    ref = [m[1] for m in matched]
    dts = np.array([m[2] for m in matched])

    est_xy = samples_to_xy(est)
    ref_xy = samples_to_xy(ref)

    # ============================================
    # RAW ERROR (NOT ALIGNED)
    # ============================================

    dx_raw = est_xy[:, 0] - ref_xy[:, 0]
    dy_raw = est_xy[:, 1] - ref_xy[:, 1]

    err_2d_raw = np.sqrt(dx_raw ** 2 + dy_raw ** 2)

    rmse_2d_raw = math.sqrt(np.mean(err_2d_raw ** 2))
    mae_2d_raw = np.mean(err_2d_raw)
    p95_2d_raw = np.percentile(err_2d_raw, 95)
    max_2d_raw = np.max(err_2d_raw)

    # ============================================
    # ALIGNED ERROR
    # ============================================

    est_aligned_xy, _, _ = umeyama_2d_align(est_xy, ref_xy)

    dx = est_aligned_xy[:, 0] - ref_xy[:, 0]
    dy = est_aligned_xy[:, 1] - ref_xy[:, 1]
    dz = np.array([e.z - r.z for e, r in zip(est, ref)])

    err_2d = np.sqrt(dx**2 + dy**2)
    err_3d = np.sqrt(dx**2 + dy**2 + dz**2)

    yaw_err = np.array([angle_diff(e.yaw, r.yaw) for e, r in zip(est, ref)])

    rmse_2d = math.sqrt(np.mean(err_2d**2))
    rmse_3d = math.sqrt(np.mean(err_3d**2))
    mae_2d = np.mean(err_2d)
    median_2d = np.median(err_2d)
    p95_2d = np.percentile(err_2d, 95)
    max_2d = np.max(err_2d)
    yaw_rmse_deg = math.degrees(math.sqrt(np.mean(yaw_err**2)))

    t0 = ref[0].t
    times = np.array([r.t - t0 for r in ref])

    duration = float(times[-1] - times[0]) if len(times) > 1 else 0.0
    distance = compute_distance_traveled(ref_xy)
    drift_percentage = (rmse_2d / distance * 100.0) if distance > 0 else math.nan

    fix_cov_xy = np.array([
        math.sqrt(max(r.cov_x, 0.0) + max(r.cov_y, 0.0))
        if not math.isnan(r.cov_x) and not math.isnan(r.cov_y)
        else math.nan
        for r in ref
    ])

    sigma = np.nanmedian(fix_cov_xy)
    if math.isnan(sigma) or sigma <= 0:
        sigma = 0.25

    confidence = np.exp(-0.5 * (err_2d / max(3.0 * sigma, 0.25)) ** 2)
    confidence = np.clip(confidence, 0.0, 1.0)

    return {
        "name": name,
        "matched_count": len(matched),
        "times": times,
        "est_xy": est_xy,
        "est_aligned_xy": est_aligned_xy,
        "ref_xy": ref_xy,
        "err_2d": err_2d,
        "err_3d": err_3d,
        "yaw_err": yaw_err,
        "confidence": confidence,
        "fix_cov_xy": fix_cov_xy,
        "dt": dts,
        "rmse_2d_raw": float(rmse_2d_raw),
        "mae_2d_raw": float(mae_2d_raw),
        "p95_2d_raw": float(p95_2d_raw),
        "max_2d_raw": float(max_2d_raw),
        "rmse_2d": float(rmse_2d),
        "rmse_3d": float(rmse_3d),
        "mae_2d": float(mae_2d),
        "median_2d": float(median_2d),
        "p95_2d": float(p95_2d),
        "max_2d": float(max_2d),
        "yaw_rmse_deg": float(yaw_rmse_deg),
        "mean_confidence": float(np.mean(confidence)),
        "min_confidence": float(np.min(confidence)),
        "duration": duration,
        "distance": distance,
        "drift_percentage": float(drift_percentage),
        "mean_time_diff": float(np.mean(dts)),
    }


def save_csv(result, out_dir, filename):
    path = os.path.join(out_dir, filename)

    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "time_s",
            "ref_x",
            "ref_y",
            "est_x_aligned",
            "est_y_aligned",
            "error_2d_m",
            "confidence",
            "fixposition_sigma_xy_m",
            "time_diff_s",
        ])

        for i in range(len(result["times"])):
            writer.writerow([
                result["times"][i],
                result["ref_xy"][i, 0],
                result["ref_xy"][i, 1],
                result["est_aligned_xy"][i, 0],
                result["est_aligned_xy"][i, 1],
                result["err_2d"][i],
                result["confidence"][i],
                result["fix_cov_xy"][i],
                result["dt"][i],
            ])


def make_plots(results, out_dir):
    # Trajectory plot
    plt.figure(figsize=(10, 8))
    first = True

    for r in results:
        if first:
            plt.plot(r["ref_xy"][:, 0], r["ref_xy"][:, 1], label="Fixposition reference")
            first = False
        plt.plot(r["est_aligned_xy"][:, 0], r["est_aligned_xy"][:, 1], linestyle="--", label=r["name"])

    plt.axis("equal")
    plt.xlabel("X [m]")
    plt.ylabel("Y [m]")
    plt.title("Trajectory comparison after 2D alignment")
    plt.legend()
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(os.path.join(out_dir, "trajectory_comparison.png"), dpi=200)
    plt.close()

    # Error over time
    plt.figure(figsize=(12, 5))
    for r in results:
        plt.plot(r["times"], r["err_2d"], label=f"{r['name']} error")

    plt.xlabel("Time [s]")
    plt.ylabel("2D error [m]")
    plt.title("2D position error over time")
    plt.legend()
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(os.path.join(out_dir, "error_over_time.png"), dpi=200)
    plt.close()

    # Confidence over time
    plt.figure(figsize=(12, 5))
    for r in results:
        plt.plot(r["times"], r["confidence"], label=f"{r['name']} confidence")

    plt.xlabel("Time [s]")
    plt.ylabel("Confidence [0-1]")
    plt.title("External confidence estimate based on agreement with Fixposition")
    plt.ylim(-0.05, 1.05)
    plt.legend()
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(os.path.join(out_dir, "confidence_over_time.png"), dpi=200)
    plt.close()

    # Fixposition covariance
    plt.figure(figsize=(12, 5))
    for r in results[:1]:
        plt.plot(r["times"], r["fix_cov_xy"], label="Fixposition horizontal sigma")

    plt.xlabel("Time [s]")
    plt.ylabel("Approx. horizontal sigma [m]")
    plt.title("Fixposition reported uncertainty")
    plt.legend()
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(os.path.join(out_dir, "fixposition_uncertainty.png"), dpi=200)
    plt.close()

    # RMSE bar plot
    names = [r["name"] for r in results]
    rmse = [r["rmse_2d"] for r in results]

    plt.figure(figsize=(7, 5))
    plt.bar(names, rmse)
    plt.ylabel("2D RMSE [m]")
    plt.title("Localization RMSE comparison")
    plt.grid(axis="y")
    plt.tight_layout()
    plt.savefig(os.path.join(out_dir, "rmse_comparison.png"), dpi=200)
    plt.close()


def save_summary_csv(results, out_dir):
    path = os.path.join(out_dir, "summary.csv")

    with open(path, "w", newline="") as f:
        writer = csv.writer(f)

        for r in results:
            writer.writerow([r["name"], ""])
            writer.writerow(["Metric", "Value"])
            writer.writerow(["Matched samples", r["matched_count"]])
            writer.writerow(["Duration [s]", r["duration"]])
            writer.writerow(["Distance [m]", r["distance"]])
            writer.writerow(["2D RMSE [m]", r["rmse_2d"]])
            writer.writerow(["3D RMSE [m]", r["rmse_3d"]])
            writer.writerow(["RAW RMSE 2D [m]", r["rmse_2d_raw"]])
            writer.writerow(["RAW MAE 2D [m]", r["mae_2d_raw"]])
            writer.writerow(["RAW P95 2D [m]", r["p95_2d_raw"]])
            writer.writerow(["RAW Max Error 2D [m]", r["max_2d_raw"]])
            writer.writerow(["2D MAE [m]", r["mae_2d"]])
            writer.writerow(["2D median error [m]", r["median_2d"]])
            writer.writerow(["2D 95th percentile error [m]", r["p95_2d"]])
            writer.writerow(["2D max error [m]", r["max_2d"]])
            writer.writerow(["Yaw RMSE [deg]", r["yaw_rmse_deg"]])
            writer.writerow(["Mean confidence", r["mean_confidence"]])
            writer.writerow(["Minimum confidence", r["min_confidence"]])
            writer.writerow(["RMSE / distance [%]", r["drift_percentage"]])
            writer.writerow(["Mean time sync diff [s]", r["mean_time_diff"]])
            writer.writerow([])

def save_stats(results, out_dir):
    path = os.path.join(out_dir, "statistics.txt")

    with open(path, "w") as f:
        f.write("Localization Analysis Report\n")
        f.write("============================\n\n")
        f.write("Reference trajectory: /fixposition/odometry_enu\n")
        f.write("Compared estimators: /fast_limo/odometry and /lio_sam/mapping/odometry\n\n")
        f.write("Important note:\n")
        f.write(
            "The reference trajectory is a Fixposition fused GNSS/INS odometry output, "
            "not raw GPS. The confidence score for FAST-LIO and LIO-SAM is externally "
            "estimated from agreement with this reference, because these estimator topics "
            "do not publish full pose covariance.\n\n"
        )

        for r in results:
            f.write(f"{r['name']}\n")
            f.write("-" * len(r["name"]) + "\n")
            f.write(f"Matched samples: {r['matched_count']}\n")
            f.write(f"Duration: {r['duration']:.2f} s\n")
            f.write(f"Distance traveled: {r['distance']:.2f} m\n")
            f.write("\nRAW trajectory error (before alignment)\n")
            f.write(f"RAW 2D RMSE: {r['rmse_2d_raw']:.4f} m\n")
            f.write(f"RAW 2D MAE: {r['mae_2d_raw']:.4f} m\n")
            f.write(f"RAW 2D P95: {r['p95_2d_raw']:.4f} m\n")
            f.write(f"RAW 2D Max Error: {r['max_2d_raw']:.4f} m\n")
            f.write("\nAligned trajectory error (after Umeyama alignment)\n")
            f.write(f"2D RMSE: {r['rmse_2d']:.4f} m\n")
            f.write(f"3D RMSE: {r['rmse_3d']:.4f} m\n")
            f.write(f"2D MAE: {r['mae_2d']:.4f} m\n")
            f.write(f"2D median error: {r['median_2d']:.4f} m\n")
            f.write(f"2D 95th percentile error: {r['p95_2d']:.4f} m\n")
            f.write(f"2D max error: {r['max_2d']:.4f} m\n")
            f.write(f"Yaw RMSE: {r['yaw_rmse_deg']:.4f} deg\n")
            f.write(f"Mean confidence: {r['mean_confidence']:.4f}\n")
            f.write(f"Minimum confidence: {r['min_confidence']:.4f}\n")
            f.write(f"RMSE as percentage of travelled distance: {r['drift_percentage']:.4f}%\n")
            f.write(f"Mean time sync difference: {r['mean_time_diff']:.4f} s\n\n")


def write_mini_report(results, out_dir, sample_counts):
    path = os.path.join(out_dir, "mini_report.md")

    best = min(results, key=lambda r: r["rmse_2d"]) if results else None

    with open(path, "w") as f:
        f.write("# Mini Localization Evaluation Report\n\n")
        f.write(f"Generated automatically: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n\n")

        f.write("## Goal\n\n")
        f.write(
            "This report compares FAST-LIO and LIO-SAM against the Fixposition reference trajectory "
            "using synchronized ROS odometry topics.\n\n"
        )

        f.write("## Input topics\n\n")
        f.write(f"- FAST-LIO: `{TOPIC_FAST_LIO}`\n")
        f.write(f"- LIO-SAM: `{TOPIC_LIO_SAM}`\n")
        f.write(f"- Reference: `{TOPIC_FIXPOSITION}`\n\n")

        f.write("## Available samples\n\n")
        f.write(f"- FAST-LIO samples: {sample_counts['fast']}\n")
        f.write(f"- LIO-SAM samples: {sample_counts['lio']}\n")
        f.write(f"- Fixposition samples: {sample_counts['fix']}\n\n")

        f.write("## Method\n\n")
        f.write(
            "Each estimated trajectory was timestamp-matched to the nearest Fixposition sample "
            "within 0.05 s. The estimated XY trajectory was then rigidly aligned to the reference "
            "trajectory using a 2D Umeyama alignment without scale correction. Position error was "
            "computed after alignment.\n\n"
        )

        f.write("## Results summary\n\n")
        f.write(
            "| Method | RAW RMSE [m] | ALIGNED RMSE [m] | 3D RMSE [m] | MAE aligned [m] | P95 aligned [m] | Max aligned [m] |\n")
        f.write("|---|---:|---:|---:|---:|---:|---:|\n")

        for r in results:
            f.write(
                f"| {r['name']} | "
                f"{r['rmse_2d_raw']:.4f} | "
                f"{r['rmse_2d']:.4f} | "
                f"{r['rmse_3d']:.4f} | "
                f"{r['mae_2d']:.4f} | "
                f"{r['p95_2d']:.4f} | "
                f"{r['max_2d']:.4f} |\n"
            )

        f.write("\n")

        if best:
            f.write("## Main finding\n\n")
            f.write(
                f"The best-performing method in this run was **{best['name']}** with a "
                f"2D RMSE of **{best['rmse_2d']:.3f} m**.\n\n"
            )

        f.write("## Confidence interpretation\n\n")
        f.write(
            "Fixposition provides pose covariance, which is used to estimate its horizontal uncertainty. "
            "FAST-LIO and LIO-SAM do not provide full covariance on the used odometry topics, so their "
            "confidence is estimated externally from their agreement with the Fixposition reference. "
            "This should be interpreted as an evaluation confidence score, not as a true internal SLAM uncertainty.\n\n"
        )

        f.write("## Generated plots\n\n")
        f.write("- `trajectory_comparison.png`: aligned trajectories.\n")
        f.write("- `error_over_time.png`: 2D localization error over time.\n")
        f.write("- `confidence_over_time.png`: external confidence score over time.\n")
        f.write("- `fixposition_uncertainty.png`: Fixposition reported horizontal uncertainty.\n")
        f.write("- `rmse_comparison.png`: RMSE comparison between methods.\n\n")
        f.write("- `z_over_time_diagnostic.png`: Z drift and height jumps.\n")
        f.write("- `speed_over_time_diagnostic.png`: velocity spike detection.\n")
        f.write("- `signal_diagnostics.csv`: raw signal health metrics.\n")

        f.write("## Files generated\n\n")
        f.write("- `summary.csv`\n")
        f.write("- `statistics.txt`\n")
        f.write("- `fast_lio_matched.csv`\n")
        f.write("- `lio_sam_matched.csv`\n")

def compute_signal_diagnostics(name, samples):
    if len(samples) < 3:
        return None

    t = np.array([s.t for s in samples])
    x = np.array([s.x for s in samples])
    y = np.array([s.y for s in samples])
    z = np.array([s.z for s in samples])

    dt = np.diff(t)
    dx = np.diff(x)
    dy = np.diff(y)
    dz = np.diff(z)

    valid = dt > 1e-6
    speed_3d = np.zeros_like(dt)
    speed_xy = np.zeros_like(dt)

    speed_3d[valid] = np.sqrt(dx[valid]**2 + dy[valid]**2 + dz[valid]**2) / dt[valid]
    speed_xy[valid] = np.sqrt(dx[valid]**2 + dy[valid]**2) / dt[valid]

    z_jumps = np.abs(dz)
    xy_jumps = np.sqrt(dx**2 + dy**2)

    return {
        "name": name,
        "samples": len(samples),
        "duration_s": float(t[-1] - t[0]),
        "mean_rate_hz": float(1.0 / np.mean(dt[valid])) if np.any(valid) else math.nan,
        "median_dt_s": float(np.median(dt[valid])) if np.any(valid) else math.nan,
        "max_dt_gap_s": float(np.max(dt)) if len(dt) else math.nan,
        "max_speed_3d_mps": float(np.max(speed_3d)) if len(speed_3d) else math.nan,
        "p95_speed_3d_mps": float(np.percentile(speed_3d, 95)) if len(speed_3d) else math.nan,
        "max_speed_xy_mps": float(np.max(speed_xy)) if len(speed_xy) else math.nan,
        "max_z_jump_m": float(np.max(z_jumps)) if len(z_jumps) else math.nan,
        "p95_z_abs_m": float(np.percentile(np.abs(z), 95)),
        "min_z_m": float(np.min(z)),
        "max_z_m": float(np.max(z)),
        "max_xy_jump_m": float(np.max(xy_jumps)) if len(xy_jumps) else math.nan,
        "large_z_jumps_count": int(np.sum(z_jumps > 1.0)),
        "large_speed_count": int(np.sum(speed_3d > 3.0)),
    }


def save_diagnostics(diagnostics, out_dir):
    path = os.path.join(out_dir, "signal_diagnostics.csv")

    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["Method", "Metric", "Value"])

        for d in diagnostics:
            if d is None:
                continue
            name = d["name"]
            for key, value in d.items():
                if key == "name":
                    continue
                writer.writerow([name, key, value])


def make_diagnostic_plots(raw_series, out_dir):
    # Z over time
    plt.figure(figsize=(12, 5))
    for name, samples in raw_series.items():
        if len(samples) < 2:
            continue
        t0 = samples[0].t
        t = np.array([s.t - t0 for s in samples])
        z = np.array([s.z for s in samples])
        plt.plot(t, z, label=name)

    plt.xlabel("Time [s]")
    plt.ylabel("Z [m]")
    plt.title("Z trajectory / height drift diagnostic")
    plt.legend()
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(os.path.join(out_dir, "z_over_time_diagnostic.png"), dpi=200)
    plt.close()

    # Speed over time
    plt.figure(figsize=(12, 5))
    for name, samples in raw_series.items():
        if len(samples) < 3:
            continue

        t = np.array([s.t for s in samples])
        x = np.array([s.x for s in samples])
        y = np.array([s.y for s in samples])
        z = np.array([s.z for s in samples])

        dt = np.diff(t)
        dx = np.diff(x)
        dy = np.diff(y)
        dz = np.diff(z)

        valid = dt > 1e-6
        speed = np.zeros_like(dt)
        speed[valid] = np.sqrt(dx[valid]**2 + dy[valid]**2 + dz[valid]**2) / dt[valid]

        plt.plot(t[1:] - t[0], speed, label=name)

    plt.xlabel("Time [s]")
    plt.ylabel("Estimated speed [m/s]")
    plt.title("Velocity spike diagnostic")
    plt.legend()
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(os.path.join(out_dir, "speed_over_time_diagnostic.png"), dpi=200)
    plt.close()


def main():
    out_dir = make_run_dir()

    rclpy.init()
    node = LocalizationAnalyzer()

    try:
        print("\nRecording analysis data. Press CTRL+C when the run is finished.\n")
        print(f"Output folder will be: {out_dir}\n")
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    print("\nStopping. Processing data...")

    sample_counts = {
        "fast": len(node.fast),
        "lio": len(node.lio),
        "fix": len(node.fix),
    }

    print(f"FAST-LIO samples: {sample_counts['fast']}")
    print(f"LIO-SAM samples: {sample_counts['lio']}")
    print(f"Fixposition samples: {sample_counts['fix']}")

    results = []

    fast_result = compute_metrics("FAST-LIO", node.fast, node.fix)
    if fast_result is not None:
        results.append(fast_result)
        save_csv(fast_result, out_dir, "fast_lio_matched.csv")
    else:
        print("Not enough matched FAST-LIO samples.")

    lio_result = compute_metrics("LIO-SAM", node.lio, node.fix)
    if lio_result is not None:
        results.append(lio_result)
        save_csv(lio_result, out_dir, "lio_sam_matched.csv")
    else:
        print("Not enough matched LIO-SAM samples.")

    if results:
        make_plots(results, out_dir)
        save_summary_csv(results, out_dir)
        save_stats(results, out_dir)

        diagnostics = [
            compute_signal_diagnostics("FAST-LIO", node.fast),
            compute_signal_diagnostics("LIO-SAM", node.lio),
            compute_signal_diagnostics("Fixposition", node.fix),
        ]

        save_diagnostics(diagnostics, out_dir)

        make_diagnostic_plots(
            {
                "FAST-LIO": node.fast,
                "LIO-SAM": node.lio,
                "Fixposition": node.fix,
            },
            out_dir,
        )

        write_mini_report(results, out_dir, sample_counts)

        print(f"\nDone. Results saved in:")
        print(f"{out_dir}")
        print("\nOpen the mini report with:")
        print(f"less {out_dir}/mini_report.md")
    else:
        print("No usable results.")

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
