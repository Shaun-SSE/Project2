#!/usr/bin/env python3
"""
Enhanced final localization benchmark report generator.

Purpose
-------
This script builds a complete final result package from multiple analysis run
directories. It is designed for the matched CSV files produced by the current
localization analysis pipeline.

It generates:
- Best run per method
- Mean/std over all runs
- Final selected matched CSVs with and without wheel odometry
- Statistics tables
- Trajectory comparison plots
- Error over time plots
- Z over time plots when z columns are available
- Confidence over time plots
- Time-sync diagnostics
- Fixposition uncertainty plots
- Error distributions and CDF plots
- Open/reliable vs under-panel/degraded segment comparison
- Degradation factor tables
- Main report and appendix-style report

Expected minimum CSV columns:
time_s, ref_x, ref_y, est_x_aligned, est_y_aligned, error_2d_m,
confidence, fixposition_sigma_xy_m, time_diff_s

Optional z columns supported:
ref_z, est_z_aligned, est_z, z_error_m, error_z_m

Example usage:
  cd ~/proj2_ws/Project2

  python3 finalize_complete_report.py \
    --run-dirs \
      analysis_results/all_best_20260614_150925 \
      analysis_results/visual_all_best_20260614_192141 \
      analysis_results/visual_all_best_20260614_173040 \
    --out-dir analysis_results/final_complete_report

Then inspect:
  less analysis_results/final_complete_report/final_report.md
"""

from __future__ import annotations

import argparse
import glob
import os
import shutil
from dataclasses import dataclass
from datetime import datetime
from typing import Dict, Iterable, List, Optional, Tuple

import numpy as np
import pandas as pd

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


METHOD_MAP = {
    "fast_lio1_bag": "FAST-LIO1 bag",
    "fast_lio2_live": "FAST-LIO2",
    "kiss_icp": "KISS-ICP",
    "lio_sam": "LIO-SAM",
    "wheel_odom": "Wheel odom",
}

METHOD_FILE_MAP = {
    "FAST-LIO1 bag": "fast_lio1_bag_matched.csv",
    "FAST-LIO2": "fast_lio2_live_matched.csv",
    "KISS-ICP": "kiss_icp_matched.csv",
    "LIO-SAM": "lio_sam_matched.csv",
    "Wheel odom": "wheel_odom_matched.csv",
}

METHOD_ORDER = ["KISS-ICP", "FAST-LIO1 bag", "FAST-LIO2", "LIO-SAM", "Wheel odom"]



# Generic helpers

def ensure_dir(path: str) -> str:
    os.makedirs(path, exist_ok=True)
    return path


def method_from_path(path: str) -> str:
    base = os.path.basename(path).replace("_matched.csv", "")
    return METHOD_MAP.get(base, base)


def file_name_for_method(method: str) -> str:
    return METHOD_FILE_MAP.get(
        method,
        method.lower().replace(" ", "_").replace("-", "_") + "_matched.csv",
    )


def sort_methods(methods: Iterable[str]) -> List[str]:
    order = {m: i for i, m in enumerate(METHOD_ORDER)}
    return sorted(list(methods), key=lambda m: order.get(m, 999))


def rmse(values) -> float:
    v = np.asarray(values, dtype=float)
    v = v[np.isfinite(v)]
    if len(v) == 0:
        return np.nan
    return float(np.sqrt(np.mean(v ** 2)))


def safe_mean(values) -> float:
    v = np.asarray(values, dtype=float)
    v = v[np.isfinite(v)]
    return float(np.mean(v)) if len(v) else np.nan


def safe_std(values) -> float:
    v = np.asarray(values, dtype=float)
    v = v[np.isfinite(v)]
    return float(np.std(v, ddof=1)) if len(v) > 1 else np.nan


def safe_min(values) -> float:
    v = np.asarray(values, dtype=float)
    v = v[np.isfinite(v)]
    return float(np.min(v)) if len(v) else np.nan


def safe_max(values) -> float:
    v = np.asarray(values, dtype=float)
    v = v[np.isfinite(v)]
    return float(np.max(v)) if len(v) else np.nan


def safe_percentile(values, q) -> float:
    v = np.asarray(values, dtype=float)
    v = v[np.isfinite(v)]
    return float(np.percentile(v, q)) if len(v) else np.nan


def maybe_col(df: pd.DataFrame, candidates: List[str]) -> Optional[str]:
    for c in candidates:
        if c in df.columns:
            return c
    return None


def compute_distance_from_ref(df: pd.DataFrame) -> np.ndarray:
    if "ref_x" not in df.columns or "ref_y" not in df.columns or len(df) == 0:
        return np.array([])
    x = df["ref_x"].to_numpy(dtype=float)
    y = df["ref_y"].to_numpy(dtype=float)
    dx = np.diff(x, prepend=x[0])
    dy = np.diff(y, prepend=y[0])
    ds = np.sqrt(dx * dx + dy * dy)
    return np.cumsum(ds)


def segment_name_main(sigma_good: float) -> str:
    return f"MAIN_RELIABLE_OPEN_sigma_lt_{sigma_good:.2f}m"


def segment_name_degraded(sigma_good: float) -> str:
    return f"UNDER_PANEL_OR_DEGRADED_sigma_ge_{sigma_good:.2f}m"


def segment_name_mid(sigma_good: float, sigma_bad: float) -> str:
    return f"degraded_sigma_{sigma_good:.2f}_{sigma_bad:.2f}m"


def segment_name_bad(sigma_bad: float) -> str:
    return f"bad_reference_sigma_ge_{sigma_bad:.2f}m"


def segment_masks(df: pd.DataFrame, sigma_good: float, sigma_bad: float) -> Dict[str, np.ndarray]:
    sig = df["fixposition_sigma_xy_m"].astype(float)
    return {
        "all_samples": np.ones(len(df), dtype=bool),
        segment_name_main(sigma_good): (sig < sigma_good).to_numpy(),
        segment_name_degraded(sigma_good): (sig >= sigma_good).to_numpy(),
        segment_name_mid(sigma_good, sigma_bad): ((sig >= sigma_good) & (sig < sigma_bad)).to_numpy(),
        segment_name_bad(sigma_bad): (sig >= sigma_bad).to_numpy(),
    }


def add_reference_quality_columns(df: pd.DataFrame, sigma_good: float, sigma_bad: float) -> pd.DataFrame:
    df = df.copy()
    sig = df["fixposition_sigma_xy_m"].astype(float)
    df["segment_open_reliable"] = sig < sigma_good
    df["segment_under_panel_degraded"] = sig >= sigma_good
    df["segment_bad_reference"] = sig >= sigma_bad

    labels = []
    for s in sig:
        if not np.isfinite(s):
            labels.append("unknown")
        elif s < sigma_good:
            labels.append("open_reliable")
        elif s < sigma_bad:
            labels.append("under_panel_degraded")
        else:
            labels.append("bad_reference")
    df["environment_segment"] = labels
    return df


# Metrics


def summarize_segment(
    df: pd.DataFrame,
    method: str,
    run_dir: str,
    segment: str,
    mask: np.ndarray,
) -> Dict:
    sub = df.loc[mask].copy()
    total = max(len(df), 1)

    row = {
        "run_dir": run_dir,
        "run_name": os.path.basename(run_dir.rstrip("/")),
        "method": method,
        "segment": segment,
        "samples": int(len(sub)),
        "sample_share_pct": 100.0 * len(sub) / total,
        "duration_s": np.nan,
        "distance_m": np.nan,
        "rmse_2d_m": np.nan,
        "mae_2d_m": np.nan,
        "mean_error_2d_m": np.nan,
        "median_error_2d_m": np.nan,
        "std_error_2d_m": np.nan,
        "p75_error_2d_m": np.nan,
        "p90_error_2d_m": np.nan,
        "p95_error_2d_m": np.nan,
        "p99_error_2d_m": np.nan,
        "max_error_2d_m": np.nan,
        "mean_confidence": np.nan,
        "median_confidence": np.nan,
        "min_confidence": np.nan,
        "p05_confidence": np.nan,
        "mean_fixposition_sigma_xy_m": np.nan,
        "median_fixposition_sigma_xy_m": np.nan,
        "p95_fixposition_sigma_xy_m": np.nan,
        "max_fixposition_sigma_xy_m": np.nan,
        "mean_time_diff_s": np.nan,
        "median_time_diff_s": np.nan,
        "p95_time_diff_s": np.nan,
        "max_time_diff_s": np.nan,
        "rmse_z_m": np.nan,
        "mean_abs_z_error_m": np.nan,
        "max_abs_z_error_m": np.nan,
    }

    if len(sub) == 0:
        return row

    if "time_s" in sub.columns:
        t = sub["time_s"].astype(float)
        row["duration_s"] = float(t.max() - t.min()) if len(t) > 1 else 0.0

    if {"ref_x", "ref_y"}.issubset(sub.columns):
        dist = compute_distance_from_ref(sub)
        row["distance_m"] = float(dist[-1]) if len(dist) else np.nan

    err = sub["error_2d_m"].astype(float)
    row["rmse_2d_m"] = rmse(err)
    row["mae_2d_m"] = float(np.mean(np.abs(err)))
    row["mean_error_2d_m"] = safe_mean(err)
    row["median_error_2d_m"] = float(np.median(err))
    row["std_error_2d_m"] = safe_std(err)
    row["p75_error_2d_m"] = safe_percentile(err, 75)
    row["p90_error_2d_m"] = safe_percentile(err, 90)
    row["p95_error_2d_m"] = safe_percentile(err, 95)
    row["p99_error_2d_m"] = safe_percentile(err, 99)
    row["max_error_2d_m"] = safe_max(err)

    if "confidence" in sub.columns:
        conf = sub["confidence"].astype(float)
        row["mean_confidence"] = safe_mean(conf)
        row["median_confidence"] = float(np.median(conf))
        row["min_confidence"] = safe_min(conf)
        row["p05_confidence"] = safe_percentile(conf, 5)

    sig = sub["fixposition_sigma_xy_m"].astype(float)
    row["mean_fixposition_sigma_xy_m"] = safe_mean(sig)
    row["median_fixposition_sigma_xy_m"] = float(np.median(sig))
    row["p95_fixposition_sigma_xy_m"] = safe_percentile(sig, 95)
    row["max_fixposition_sigma_xy_m"] = safe_max(sig)

    if "time_diff_s" in sub.columns:
        td = np.abs(sub["time_diff_s"].astype(float))
        row["mean_time_diff_s"] = safe_mean(td)
        row["median_time_diff_s"] = float(np.median(td))
        row["p95_time_diff_s"] = safe_percentile(td, 95)
        row["max_time_diff_s"] = safe_max(td)

    zerr_col = maybe_col(sub, ["z_error_m", "error_z_m"])
    if zerr_col is not None:
        zerr = sub[zerr_col].astype(float)
        row["rmse_z_m"] = rmse(zerr)
        row["mean_abs_z_error_m"] = safe_mean(np.abs(zerr))
        row["max_abs_z_error_m"] = safe_max(np.abs(zerr))
    else:
        ref_z = maybe_col(sub, ["ref_z", "reference_z", "fix_z"])
        est_z = maybe_col(sub, ["est_z_aligned", "est_z", "method_z"])
        if ref_z and est_z:
            zerr = sub[est_z].astype(float) - sub[ref_z].astype(float)
            row["rmse_z_m"] = rmse(zerr)
            row["mean_abs_z_error_m"] = safe_mean(np.abs(zerr))
            row["max_abs_z_error_m"] = safe_max(np.abs(zerr))

    return row


def read_all_metrics(run_dirs: List[str], sigma_good: float, sigma_bad: float) -> Tuple[pd.DataFrame, pd.DataFrame]:
    rows = []
    file_records = []

    for run_dir in run_dirs:
        files = sorted(glob.glob(os.path.join(run_dir, "*_matched.csv")))
        if not files:
            print(f"WARNING: no *_matched.csv found in {run_dir}")
            continue

        for path in files:
            method = method_from_path(path)
            try:
                df = pd.read_csv(path)
            except Exception as e:
                print(f"WARNING: could not read {path}: {e}")
                continue

            required = ["time_s", "error_2d_m", "fixposition_sigma_xy_m"]
            missing = [c for c in required if c not in df.columns]
            if missing:
                print(f"WARNING: skipping {path}; missing columns {missing}")
                continue

            masks = segment_masks(df, sigma_good, sigma_bad)
            for segment, mask in masks.items():
                rows.append(summarize_segment(df, method, run_dir, segment, mask))

            file_records.append({
                "run_dir": run_dir,
                "run_name": os.path.basename(run_dir.rstrip("/")),
                "method": method,
                "file_path": path,
                "columns": ",".join(df.columns),
            })

    return pd.DataFrame(rows), pd.DataFrame(file_records)


def select_best_runs(metrics: pd.DataFrame, files: pd.DataFrame, sigma_good: float) -> pd.DataFrame:
    main_seg = segment_name_main(sigma_good)
    main = metrics[(metrics["segment"] == main_seg) & (metrics["samples"] > 0)].copy()

    if main.empty:
        raise RuntimeError(f"No valid rows found for {main_seg}")

    best_rows = []
    for method, g in main.groupby("method"):
        g = g.sort_values(["rmse_2d_m", "samples"], ascending=[True, False])
        best = g.iloc[0].to_dict()
        match = files[(files["method"] == method) & (files["run_dir"] == best["run_dir"])]
        best["source_file"] = match["file_path"].iloc[0] if len(match) else ""
        best_rows.append(best)

    return pd.DataFrame(best_rows)


def mean_metrics(metrics: pd.DataFrame) -> pd.DataFrame:
    numeric_cols = [c for c in metrics.columns if c not in ["run_dir", "run_name", "method", "segment"]]
    rows = []

    for (method, segment), g in metrics.groupby(["method", "segment"]):
        row = {
            "method": method,
            "segment": segment,
            "n_runs": int(g["run_name"].nunique()),
        }
        for col in numeric_cols:
            if not pd.api.types.is_numeric_dtype(g[col]):
                continue
            row[f"{col}_mean"] = safe_mean(g[col])
            row[f"{col}_std"] = safe_std(g[col])
            row[f"{col}_min"] = safe_min(g[col])
            row[f"{col}_max"] = safe_max(g[col])
        rows.append(row)

    return pd.DataFrame(rows)


def copy_best_files(best: pd.DataFrame, out_dir: str, sigma_good: float, sigma_bad: float) -> Tuple[str, str]:
    final_dir = ensure_dir(os.path.join(out_dir, "1_final_selection", "final_best_per_method"))
    no_wheel_dir = ensure_dir(os.path.join(out_dir, "1_final_selection", "final_best_per_method_no_wheel"))

    for row in best.itertuples(index=False):
        src = row.source_file
        method = row.method

        if not src or not os.path.exists(src):
            print(f"WARNING: selected source file does not exist for {method}: {src}")
            continue

        df = pd.read_csv(src)
        df = add_reference_quality_columns(df, sigma_good, sigma_bad)

        name = file_name_for_method(method)
        dest = os.path.join(final_dir, name)
        df.to_csv(dest, index=False)

        if method != "Wheel odom":
            df.to_csv(os.path.join(no_wheel_dir, name), index=False)

    return final_dir, no_wheel_dir


def summarize_final_dir(final_dir: str, sigma_good: float, sigma_bad: float) -> pd.DataFrame:
    rows = []
    for path in sorted(glob.glob(os.path.join(final_dir, "*_matched.csv"))):
        method = method_from_path(path)
        df = pd.read_csv(path)
        masks = segment_masks(df, sigma_good, sigma_bad)
        for segment, mask in masks.items():
            rows.append(summarize_segment(df, method, final_dir, segment, mask))
    return pd.DataFrame(rows)


# Plotting

def savefig(path: str):
    plt.tight_layout()
    plt.savefig(path, dpi=220)
    plt.close()


def plot_bar_metric(summary: pd.DataFrame, segment: str, metric: str, title: str, ylabel: str, path: str, no_wheel: bool = False):
    df = summary[summary["segment"] == segment].copy()
    if no_wheel:
        df = df[df["method"] != "Wheel odom"]
    if df.empty:
        return

    methods = sort_methods(df["method"].unique())
    df = df.set_index("method").loc[methods].reset_index()

    plt.figure(figsize=(10, 6))
    x = np.arange(len(df))
    plt.bar(x, df[metric])
    plt.xticks(x, df["method"], rotation=20, ha="right")
    plt.ylabel(ylabel)
    plt.title(title)
    plt.grid(True, axis="y")
    savefig(path)


def plot_mean_rmse(mean_df: pd.DataFrame, segment: str, path: str, no_wheel: bool, title: str):
    df = mean_df[mean_df["segment"] == segment].copy()
    if no_wheel:
        df = df[df["method"] != "Wheel odom"]
    if df.empty:
        return

    methods = sort_methods(df["method"].unique())
    df = df.set_index("method").loc[methods].reset_index()

    plt.figure(figsize=(10, 6))
    x = np.arange(len(df))
    y = df["rmse_2d_m_mean"]
    yerr = df["rmse_2d_m_std"].fillna(0.0)
    plt.bar(x, y, yerr=yerr, capsize=5)
    plt.xticks(x, df["method"], rotation=20, ha="right")
    plt.ylabel("Mean RMSE over runs [m]")
    plt.title(title)
    plt.grid(True, axis="y")
    savefig(path)


def plot_ranking_stability(mean_df: pd.DataFrame, segment: str, path: str):
    df = mean_df[(mean_df["segment"] == segment) & (mean_df["method"] != "Wheel odom")].copy()
    if df.empty:
        return

    df = df.sort_values("rmse_2d_m_mean")
    x = np.arange(len(df))

    plt.figure(figsize=(10, 6))
    plt.bar(x, df["rmse_2d_m_mean"], yerr=df["rmse_2d_m_std"].fillna(0.0), capsize=5)
    plt.xticks(x, df["method"], rotation=20, ha="right")
    plt.ylabel("RMSE mean ± std [m]")
    plt.title("Ranking stability across runs, no wheel")
    plt.grid(True, axis="y")
    savefig(path)


def plot_trajectory(final_dir: str, path: str, no_wheel: bool, title: str, segment_filter: Optional[str] = None):
    files = sorted(glob.glob(os.path.join(final_dir, "*_matched.csv")))
    if not files:
        return

    if no_wheel:
        files = [f for f in files if method_from_path(f) != "Wheel odom"]

    plt.figure(figsize=(9, 8))
    ref_plotted = False

    for f in files:
        method = method_from_path(f)
        df = pd.read_csv(f)
        if segment_filter and "environment_segment" in df.columns:
            df = df[df["environment_segment"] == segment_filter]
        if len(df) == 0:
            continue

        if not ref_plotted and {"ref_x", "ref_y"}.issubset(df.columns):
            plt.plot(df["ref_x"], df["ref_y"], linewidth=2.5, label="Fixposition reference")
            ref_plotted = True

        if {"est_x_aligned", "est_y_aligned"}.issubset(df.columns):
            plt.plot(df["est_x_aligned"], df["est_y_aligned"], linewidth=1.2, label=method)

    plt.xlabel("x [m]")
    plt.ylabel("y [m]")
    plt.title(title)
    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    savefig(path)


def plot_trajectory_segments(final_dir: str, path: str):
    files = sorted(glob.glob(os.path.join(final_dir, "*_matched.csv")))
    if not files:
        return

    # Use first file for reference path and segment coloring
    df = pd.read_csv(files[0])
    if not {"ref_x", "ref_y", "environment_segment"}.issubset(df.columns):
        return

    plt.figure(figsize=(9, 8))
    for seg, label in [
        ("open_reliable", "Open/reliable"),
        ("under_panel_degraded", "Under-panel/degraded"),
        ("bad_reference", "Bad reference"),
    ]:
        sub = df[df["environment_segment"] == seg]
        if len(sub):
            plt.scatter(sub["ref_x"], sub["ref_y"], s=7, label=label)

    plt.xlabel("x [m]")
    plt.ylabel("y [m]")
    plt.title("Reference trajectory coloured by environment/reference segment")
    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    savefig(path)


def shade_degraded_from_df(df: pd.DataFrame, sigma_good: float):
    if "time_s" not in df.columns or "fixposition_sigma_xy_m" not in df.columns:
        return
    t = df["time_s"].to_numpy(dtype=float)
    degraded = df["fixposition_sigma_xy_m"].to_numpy(dtype=float) >= sigma_good

    start = None
    prev = None
    for ti, mi in zip(t, degraded):
        if mi and start is None:
            start = ti
        if (not mi) and start is not None:
            plt.axvspan(start, prev, alpha=0.08)
            start = None
        prev = ti
    if start is not None and prev is not None:
        plt.axvspan(start, prev, alpha=0.08)


def plot_error_over_time(final_dir: str, path: str, no_wheel: bool, sigma_good: float, title: str):
    files = sorted(glob.glob(os.path.join(final_dir, "*_matched.csv")))
    if no_wheel:
        files = [f for f in files if method_from_path(f) != "Wheel odom"]
    if not files:
        return

    plt.figure(figsize=(13, 6))
    first_df = None
    for f in files:
        method = method_from_path(f)
        df = pd.read_csv(f)
        if first_df is None:
            first_df = df
        plt.plot(df["time_s"], df["error_2d_m"], linewidth=1.1, label=method)

    if first_df is not None:
        shade_degraded_from_df(first_df, sigma_good)

    plt.xlabel("Time [s]")
    plt.ylabel("2D error [m]")
    plt.title(title)
    plt.grid(True)
    plt.legend()
    savefig(path)


def plot_error_over_distance(final_dir: str, path: str, no_wheel: bool, title: str):
    files = sorted(glob.glob(os.path.join(final_dir, "*_matched.csv")))
    if no_wheel:
        files = [f for f in files if method_from_path(f) != "Wheel odom"]
    if not files:
        return

    plt.figure(figsize=(13, 6))
    for f in files:
        method = method_from_path(f)
        df = pd.read_csv(f)
        dist = compute_distance_from_ref(df)
        if len(dist) == len(df):
            plt.plot(dist, df["error_2d_m"], linewidth=1.1, label=method)

    plt.xlabel("Reference path distance [m]")
    plt.ylabel("2D error [m]")
    plt.title(title)
    plt.grid(True)
    plt.legend()
    savefig(path)


def plot_z_over_time(final_dir: str, path: str, no_wheel: bool, title: str) -> bool:
    files = sorted(glob.glob(os.path.join(final_dir, "*_matched.csv")))
    if no_wheel:
        files = [f for f in files if method_from_path(f) != "Wheel odom"]
    if not files:
        return False

    plotted = False
    plt.figure(figsize=(13, 6))

    for f in files:
        method = method_from_path(f)
        df = pd.read_csv(f)
        ref_z = maybe_col(df, ["ref_z", "reference_z", "fix_z"])
        est_z = maybe_col(df, ["est_z_aligned", "est_z", "method_z"])
        if est_z is not None:
            plt.plot(df["time_s"], df[est_z], linewidth=1.0, label=f"{method} est z")
            plotted = True
        if ref_z is not None and "Fixposition z" not in plt.gca().get_legend_handles_labels()[1]:
            plt.plot(df["time_s"], df[ref_z], linewidth=2.0, label="Fixposition z")
            plotted = True

    if not plotted:
        plt.close()
        return False

    plt.xlabel("Time [s]")
    plt.ylabel("z [m]")
    plt.title(title)
    plt.grid(True)
    plt.legend()
    savefig(path)
    return True


def plot_z_error_over_time(final_dir: str, path: str, no_wheel: bool, title: str) -> bool:
    files = sorted(glob.glob(os.path.join(final_dir, "*_matched.csv")))
    if no_wheel:
        files = [f for f in files if method_from_path(f) != "Wheel odom"]
    if not files:
        return False

    plotted = False
    plt.figure(figsize=(13, 6))

    for f in files:
        method = method_from_path(f)
        df = pd.read_csv(f)
        zerr_col = maybe_col(df, ["z_error_m", "error_z_m"])
        if zerr_col is not None:
            zerr = df[zerr_col]
        else:
            ref_z = maybe_col(df, ["ref_z", "reference_z", "fix_z"])
            est_z = maybe_col(df, ["est_z_aligned", "est_z", "method_z"])
            if ref_z is None or est_z is None:
                continue
            zerr = df[est_z].astype(float) - df[ref_z].astype(float)

        plt.plot(df["time_s"], zerr, linewidth=1.0, label=method)
        plotted = True

    if not plotted:
        plt.close()
        return False

    plt.xlabel("Time [s]")
    plt.ylabel("z error [m]")
    plt.title(title)
    plt.grid(True)
    plt.legend()
    savefig(path)
    return True


def plot_confidence_over_time(final_dir: str, path: str, no_wheel: bool, sigma_good: float, title: str):
    files = sorted(glob.glob(os.path.join(final_dir, "*_matched.csv")))
    if no_wheel:
        files = [f for f in files if method_from_path(f) != "Wheel odom"]
    if not files:
        return

    plt.figure(figsize=(13, 6))
    first_df = None
    for f in files:
        method = method_from_path(f)
        df = pd.read_csv(f)
        if "confidence" not in df.columns:
            continue
        if first_df is None:
            first_df = df
        plt.plot(df["time_s"], df["confidence"], linewidth=1.0, label=method)

    if first_df is not None:
        shade_degraded_from_df(first_df, sigma_good)

    plt.xlabel("Time [s]")
    plt.ylabel("Matching/alignment confidence")
    plt.title(title)
    plt.grid(True)
    plt.legend()
    savefig(path)


def plot_confidence_distribution(final_dir: str, path: str, no_wheel: bool, title: str):
    files = sorted(glob.glob(os.path.join(final_dir, "*_matched.csv")))
    if no_wheel:
        files = [f for f in files if method_from_path(f) != "Wheel odom"]

    data = []
    labels = []
    for f in files:
        method = method_from_path(f)
        df = pd.read_csv(f)
        if "confidence" in df.columns:
            vals = df["confidence"].dropna().to_numpy()
            if len(vals):
                data.append(vals)
                labels.append(method)

    if not data:
        return

    plt.figure(figsize=(10, 6))
    plt.boxplot(data, labels=labels, showfliers=False)
    plt.xticks(rotation=20, ha="right")
    plt.ylabel("Matching/alignment confidence")
    plt.title(title)
    plt.grid(True, axis="y")
    savefig(path)


def plot_time_sync_diagnostics(final_dir: str, path: str, no_wheel: bool, title: str):
    files = sorted(glob.glob(os.path.join(final_dir, "*_matched.csv")))
    if no_wheel:
        files = [f for f in files if method_from_path(f) != "Wheel odom"]

    data = []
    labels = []
    for f in files:
        method = method_from_path(f)
        df = pd.read_csv(f)
        if "time_diff_s" in df.columns:
            vals = np.abs(df["time_diff_s"].dropna().to_numpy(dtype=float))
            if len(vals):
                data.append(vals)
                labels.append(method)

    if not data:
        return

    plt.figure(figsize=(10, 6))
    plt.boxplot(data, labels=labels, showfliers=False)
    plt.xticks(rotation=20, ha="right")
    plt.ylabel("|time difference| [s]")
    plt.title(title)
    plt.grid(True, axis="y")
    savefig(path)


def plot_sample_count(summary: pd.DataFrame, segment: str, path: str, no_wheel: bool, title: str):
    plot_bar_metric(summary, segment, "samples", title, "Matched samples", path, no_wheel=no_wheel)


def plot_fixposition_uncertainty(final_dir: str, path_time: str, path_hist: str, path_quality: str):
    files = sorted(glob.glob(os.path.join(final_dir, "*_matched.csv")))
    if not files:
        return
    df = pd.read_csv(files[0])
    if "time_s" not in df.columns or "fixposition_sigma_xy_m" not in df.columns:
        return

    plt.figure(figsize=(13, 5))
    plt.plot(df["time_s"], df["fixposition_sigma_xy_m"], linewidth=1.5)
    plt.xlabel("Time [s]")
    plt.ylabel("Fixposition sigma_xy [m]")
    plt.title("Fixposition horizontal uncertainty over time")
    plt.grid(True)
    savefig(path_time)

    plt.figure(figsize=(8, 5))
    plt.hist(df["fixposition_sigma_xy_m"].dropna(), bins=50)
    plt.xlabel("Fixposition sigma_xy [m]")
    plt.ylabel("Samples")
    plt.title("Fixposition horizontal uncertainty distribution")
    plt.grid(True, axis="y")
    savefig(path_hist)

    counts = df["environment_segment"].value_counts() if "environment_segment" in df.columns else pd.Series(dtype=int)
    if len(counts):
        labels = ["open_reliable", "under_panel_degraded", "bad_reference"]
        vals = [int(counts.get(l, 0)) for l in labels]
        plt.figure(figsize=(8, 5))
        plt.bar(labels, vals)
        plt.xticks(rotation=15, ha="right")
        plt.ylabel("Samples")
        plt.title("Reference quality sample distribution")
        plt.grid(True, axis="y")
        savefig(path_quality)


def plot_error_vs_sigma(final_dir: str, path: str, no_wheel: bool, title: str):
    files = sorted(glob.glob(os.path.join(final_dir, "*_matched.csv")))
    if no_wheel:
        files = [f for f in files if method_from_path(f) != "Wheel odom"]

    plt.figure(figsize=(9, 6))
    any_points = False
    for f in files:
        method = method_from_path(f)
        df = pd.read_csv(f)
        sub = df[["fixposition_sigma_xy_m", "error_2d_m"]].dropna()
        if len(sub) > 4000:
            sub = sub.sample(4000, random_state=42)
        if len(sub):
            plt.scatter(sub["fixposition_sigma_xy_m"], sub["error_2d_m"], s=6, alpha=0.35, label=method)
            any_points = True

    if not any_points:
        plt.close()
        return

    plt.xlabel("Fixposition sigma_xy [m]")
    plt.ylabel("2D error vs reference [m]")
    plt.title(title)
    plt.grid(True)
    plt.legend()
    savefig(path)


def plot_error_distribution_boxplot(final_dir: str, path: str, no_wheel: bool, segment: Optional[str], title: str):
    files = sorted(glob.glob(os.path.join(final_dir, "*_matched.csv")))
    if no_wheel:
        files = [f for f in files if method_from_path(f) != "Wheel odom"]

    data = []
    labels = []
    for f in files:
        method = method_from_path(f)
        df = pd.read_csv(f)
        if segment and "environment_segment" in df.columns:
            df = df[df["environment_segment"] == segment]
        vals = df["error_2d_m"].dropna().to_numpy(dtype=float)
        if len(vals):
            data.append(vals)
            labels.append(method)

    if not data:
        return

    plt.figure(figsize=(10, 6))
    plt.boxplot(data, labels=labels, showfliers=False)
    plt.xticks(rotation=20, ha="right")
    plt.ylabel("2D error [m]")
    plt.title(title)
    plt.grid(True, axis="y")
    savefig(path)


def plot_error_cdf(final_dir: str, path: str, no_wheel: bool, segment: Optional[str], title: str):
    files = sorted(glob.glob(os.path.join(final_dir, "*_matched.csv")))
    if no_wheel:
        files = [f for f in files if method_from_path(f) != "Wheel odom"]

    plt.figure(figsize=(9, 6))
    plotted = False
    for f in files:
        method = method_from_path(f)
        df = pd.read_csv(f)
        if segment and "environment_segment" in df.columns:
            df = df[df["environment_segment"] == segment]
        vals = np.sort(df["error_2d_m"].dropna().to_numpy(dtype=float))
        if len(vals):
            y = np.arange(1, len(vals) + 1) / len(vals) * 100.0
            plt.plot(vals, y, linewidth=1.8, label=method)
            plotted = True

    if not plotted:
        plt.close()
        return

    plt.xlabel("2D error [m]")
    plt.ylabel("Samples below error [%]")
    plt.title(title)
    plt.grid(True)
    plt.legend()
    savefig(path)


def plot_open_vs_under_rmse(final_summary: pd.DataFrame, path: str, no_wheel: bool, sigma_good: float, title: str):
    main_seg = segment_name_main(sigma_good)
    deg_seg = segment_name_degraded(sigma_good)
    df = final_summary[final_summary["segment"].isin([main_seg, deg_seg])].copy()
    if no_wheel:
        df = df[df["method"] != "Wheel odom"]
    if df.empty:
        return

    methods = sort_methods(df["method"].unique())
    x = np.arange(len(methods))
    width = 0.36

    plt.figure(figsize=(11, 6))
    for i, seg in enumerate([main_seg, deg_seg]):
        vals = []
        for m in methods:
            row = df[(df["method"] == m) & (df["segment"] == seg)]
            vals.append(float(row["rmse_2d_m"].iloc[0]) if len(row) else np.nan)
        plt.bar(x + (i - 0.5) * width, vals, width, label=seg)

    plt.xticks(x, methods, rotation=20, ha="right")
    plt.ylabel("2D RMSE [m]")
    plt.title(title)
    plt.grid(True, axis="y")
    plt.legend()
    savefig(path)


def create_degradation_table(final_summary: pd.DataFrame, sigma_good: float) -> pd.DataFrame:
    main_seg = segment_name_main(sigma_good)
    deg_seg = segment_name_degraded(sigma_good)

    rows = []
    for method, g in final_summary.groupby("method"):
        main = g[g["segment"] == main_seg]
        deg = g[g["segment"] == deg_seg]
        if main.empty or deg.empty:
            continue
        rmse_main = float(main["rmse_2d_m"].iloc[0])
        rmse_deg = float(deg["rmse_2d_m"].iloc[0])
        rows.append({
            "method": method,
            "rmse_open_reliable_m": rmse_main,
            "rmse_under_panel_degraded_m": rmse_deg,
            "apparent_degradation_factor": rmse_deg / rmse_main if rmse_main and np.isfinite(rmse_main) else np.nan,
            "samples_open_reliable": int(main["samples"].iloc[0]),
            "samples_under_panel_degraded": int(deg["samples"].iloc[0]),
        })
    return pd.DataFrame(rows)


def create_ranking_table(best_summary: pd.DataFrame, mean_df: pd.DataFrame, sigma_good: float) -> pd.DataFrame:
    main_seg = segment_name_main(sigma_good)
    best = best_summary[best_summary["segment"] == main_seg].copy()
    mean = mean_df[mean_df["segment"] == main_seg].copy()

    rows = []
    for method in sort_methods(set(best["method"]).union(set(mean["method"]))):
        b = best[best["method"] == method]
        m = mean[mean["method"] == method]
        rows.append({
            "method": method,
            "best_rmse_m": float(b["rmse_2d_m"].iloc[0]) if len(b) else np.nan,
            "mean_rmse_m": float(m["rmse_2d_m_mean"].iloc[0]) if len(m) else np.nan,
            "std_rmse_m": float(m["rmse_2d_m_std"].iloc[0]) if len(m) else np.nan,
            "n_runs": int(m["n_runs"].iloc[0]) if len(m) else 0,
        })

    out = pd.DataFrame(rows)
    out["rank_by_best"] = out["best_rmse_m"].rank(method="min", ascending=True)
    out["rank_by_mean"] = out["mean_rmse_m"].rank(method="min", ascending=True)
    return out.sort_values("rank_by_mean")


# Report writing

def write_markdown_table(f, df: pd.DataFrame, cols: List[str], headers: List[str], float_cols: Optional[Dict[str, int]] = None):
    float_cols = float_cols or {}
    f.write("| " + " | ".join(headers) + " |\n")
    f.write("|" + "|".join(["---" for _ in headers]) + "|\n")

    for _, row in df.iterrows():
        vals = []
        for c in cols:
            val = row.get(c, "")
            if pd.isna(val):
                vals.append("")
            elif c in float_cols:
                vals.append(f"{float(val):.{float_cols[c]}f}")
            else:
                vals.append(str(int(val)) if isinstance(val, (np.integer,)) else str(val))
        f.write("| " + " | ".join(vals) + " |\n")
    f.write("\n")


def write_reports(
    out_dir: str,
    run_dirs: List[str],
    best_selection: pd.DataFrame,
    mean_df: pd.DataFrame,
    final_summary: pd.DataFrame,
    final_summary_no_wheel: pd.DataFrame,
    ranking: pd.DataFrame,
    degradation: pd.DataFrame,
    degradation_no_wheel: pd.DataFrame,
    skipped_notes: List[str],
    sigma_good: float,
    sigma_bad: float,
):
    main_seg = segment_name_main(sigma_good)
    deg_seg = segment_name_degraded(sigma_good)

    final_report = os.path.join(out_dir, "final_report.md")
    with open(final_report, "w", encoding="utf-8") as f:
        f.write("# Final localization benchmark report\n\n")
        f.write(f"Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n\n")

        f.write("## Input runs\n\n")
        for rd in run_dirs:
            f.write(f"- `{rd}`\n")
        f.write("\n")

        f.write("## Selection rule\n\n")
        f.write(
            f"The best run per method is selected using the lowest 2D RMSE in the reliable/open segment "
            f"where `fixposition_sigma_xy_m < {sigma_good:.2f} m`. "
            f"The under-panel/degraded segment is defined as `fixposition_sigma_xy_m >= {sigma_good:.2f} m`. "
            f"Samples with `fixposition_sigma_xy_m >= {sigma_bad:.2f} m` are additionally marked as bad-reference samples.\n\n"
        )

        f.write("## Best selected run per method\n\n")
        best_table = best_selection.sort_values("rmse_2d_m").copy()
        write_markdown_table(
            f,
            best_table,
            ["method", "run_name", "samples", "rmse_2d_m", "median_error_2d_m", "p95_error_2d_m", "median_fixposition_sigma_xy_m"],
            ["Method", "Selected run", "Samples", "RMSE [m]", "Median error [m]", "p95 error [m]", "Median ref sigma [m]"],
            {
                "rmse_2d_m": 4,
                "median_error_2d_m": 4,
                "p95_error_2d_m": 4,
                "median_fixposition_sigma_xy_m": 4,
            },
        )

        f.write("## Main SLAM comparison, no wheel, reliable/open segment\n\n")
        main_no_wheel = final_summary_no_wheel[final_summary_no_wheel["segment"] == main_seg].sort_values("rmse_2d_m")
        write_markdown_table(
            f,
            main_no_wheel,
            ["method", "samples", "rmse_2d_m", "mae_2d_m", "median_error_2d_m", "p95_error_2d_m", "mean_time_diff_s"],
            ["Method", "Samples", "RMSE [m]", "MAE [m]", "Median [m]", "p95 [m]", "Mean |dt| [s]"],
            {
                "rmse_2d_m": 4,
                "mae_2d_m": 4,
                "median_error_2d_m": 4,
                "p95_error_2d_m": 4,
                "mean_time_diff_s": 5,
            },
        )

        f.write("## Mean RMSE across all runs, no wheel, reliable/open segment\n\n")
        mean_main = mean_df[(mean_df["segment"] == main_seg) & (mean_df["method"] != "Wheel odom")].sort_values("rmse_2d_m_mean")
        write_markdown_table(
            f,
            mean_main,
            ["method", "n_runs", "rmse_2d_m_mean", "rmse_2d_m_std", "rmse_2d_m_min", "rmse_2d_m_max"],
            ["Method", "Runs", "Mean RMSE [m]", "Std [m]", "Min [m]", "Max [m]"],
            {
                "rmse_2d_m_mean": 4,
                "rmse_2d_m_std": 4,
                "rmse_2d_m_min": 4,
                "rmse_2d_m_max": 4,
            },
        )

        f.write("## Ranking stability\n\n")
        write_markdown_table(
            f,
            ranking[ranking["method"] != "Wheel odom"],
            ["method", "best_rmse_m", "mean_rmse_m", "std_rmse_m", "n_runs", "rank_by_best", "rank_by_mean"],
            ["Method", "Best RMSE [m]", "Mean RMSE [m]", "Std [m]", "Runs", "Rank best", "Rank mean"],
            {
                "best_rmse_m": 4,
                "mean_rmse_m": 4,
                "std_rmse_m": 4,
                "rank_by_best": 0,
                "rank_by_mean": 0,
            },
        )

        f.write("## Open/reliable versus under-panel/degraded, no wheel\n\n")
        write_markdown_table(
            f,
            degradation_no_wheel,
            ["method", "rmse_open_reliable_m", "rmse_under_panel_degraded_m", "apparent_degradation_factor", "samples_open_reliable", "samples_under_panel_degraded"],
            ["Method", "Open RMSE [m]", "Under-panel/degraded RMSE [m]", "Apparent degradation factor", "Open samples", "Under-panel samples"],
            {
                "rmse_open_reliable_m": 4,
                "rmse_under_panel_degraded_m": 4,
                "apparent_degradation_factor": 2,
            },
        )

        f.write("## Output structure\n\n")
        f.write("- `1_final_selection/`: selected best matched CSV files.\n")
        f.write("- `2_main_plots_no_wheel/`: thesis-ready SLAM comparison figures without wheel odometry.\n")
        f.write("- `3_diagnostics_and_appendix/`: extra diagnostics, wheel baseline, z/confidence/time-sync plots.\n")
        f.write("- `tables/`: full CSV tables.\n\n")

        if skipped_notes:
            f.write("## Notes / skipped outputs\n\n")
            for note in skipped_notes:
                f.write(f"- {note}\n")
            f.write("\n")

        f.write("## Suggested thesis wording\n\n")
        f.write(
            "The final benchmark selected the best run for each method based on the 2D RMSE in the reliable Fixposition-reference segment. "
            f"This segment was defined by a reported Fixposition horizontal uncertainty below {sigma_good:.2f} m. "
            "The remaining samples were reported separately as an under-panel/degraded-reference segment. "
            "Wheel odometry was retained as a baseline, but the main SLAM comparison figures were generated without wheel odometry to avoid scale distortion.\n"
        )

    appendix = os.path.join(out_dir, "appendix_report.md")
    with open(appendix, "w", encoding="utf-8") as f:
        f.write("# Appendix diagnostics report\n\n")
        f.write("This report lists the diagnostics generated for checking the reliability of the final benchmark.\n\n")
        f.write("## Recommended appendix figures\n\n")
        f.write("- `3_diagnostics_and_appendix/trajectory_comparison_with_wheel.png`\n")
        f.write("- `3_diagnostics_and_appendix/error_over_time_with_wheel.png`\n")
        f.write("- `3_diagnostics_and_appendix/confidence_over_time_no_wheel.png`\n")
        f.write("- `3_diagnostics_and_appendix/time_sync_diagnostics_no_wheel.png`\n")
        f.write("- `3_diagnostics_and_appendix/fixposition_sigma_over_time.png`\n")
        f.write("- `3_diagnostics_and_appendix/error_vs_fixposition_sigma_no_wheel.png`\n")
        f.write("- `3_diagnostics_and_appendix/cdf_error_no_wheel_open_reliable.png`\n")
        f.write("- `3_diagnostics_and_appendix/error_distribution_boxplot_no_wheel_open_reliable.png`\n\n")
        if skipped_notes:
            f.write("## Skipped outputs\n\n")
            for note in skipped_notes:
                f.write(f"- {note}\n")


# Main

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dirs", nargs="+", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--sigma-good", type=float, default=0.30)
    parser.add_argument("--sigma-bad", type=float, default=1.00)
    args = parser.parse_args()

    out_dir = ensure_dir(args.out_dir)
    tables_dir = ensure_dir(os.path.join(out_dir, "tables"))
    main_plots_dir = ensure_dir(os.path.join(out_dir, "2_main_plots_no_wheel"))
    diag_dir = ensure_dir(os.path.join(out_dir, "3_diagnostics_and_appendix"))

    print("Reading all run metrics...")
    all_metrics, input_files = read_all_metrics(args.run_dirs, args.sigma_good, args.sigma_bad)
    if all_metrics.empty:
        raise RuntimeError("No metrics were computed. Check input directories and CSV files.")

    all_metrics.to_csv(os.path.join(tables_dir, "all_run_segment_statistics.csv"), index=False)
    input_files.to_csv(os.path.join(tables_dir, "input_files_index.csv"), index=False)

    print("Selecting best run per method...")
    best = select_best_runs(all_metrics, input_files, args.sigma_good)
    best.to_csv(os.path.join(tables_dir, "best_run_selection.csv"), index=False)

    print("Computing mean metrics across runs...")
    mean = mean_metrics(all_metrics)
    mean.to_csv(os.path.join(tables_dir, "mean_statistics_across_runs.csv"), index=False)

    print("Copying final selected files...")
    final_dir, final_no_wheel_dir = copy_best_files(best, out_dir, args.sigma_good, args.sigma_bad)

    print("Summarizing final selected files...")
    final_summary = summarize_final_dir(final_dir, args.sigma_good, args.sigma_bad)
    final_summary_no_wheel = summarize_final_dir(final_no_wheel_dir, args.sigma_good, args.sigma_bad)

    final_summary.to_csv(os.path.join(tables_dir, "final_statistics_with_wheel.csv"), index=False)
    final_summary_no_wheel.to_csv(os.path.join(tables_dir, "final_statistics_no_wheel.csv"), index=False)

    print("Creating ranking and degradation tables...")
    ranking = create_ranking_table(final_summary, mean, args.sigma_good)
    degradation = create_degradation_table(final_summary, args.sigma_good)
    degradation_no_wheel = create_degradation_table(final_summary_no_wheel, args.sigma_good)

    ranking.to_csv(os.path.join(tables_dir, "ranking_stability_table.csv"), index=False)
    degradation.to_csv(os.path.join(tables_dir, "degradation_factor_with_wheel.csv"), index=False)
    degradation_no_wheel.to_csv(os.path.join(tables_dir, "degradation_factor_no_wheel.csv"), index=False)

    main_seg = segment_name_main(args.sigma_good)
    all_seg = "all_samples"

    print("Creating main plots without wheel...")
    plot_bar_metric(
        final_summary_no_wheel,
        main_seg,
        "rmse_2d_m",
        "Best selected RMSE, reliable/open segment, no wheel",
        "2D RMSE [m]",
        os.path.join(main_plots_dir, "best_rmse_no_wheel_main_segment.png"),
        no_wheel=True,
    )
    plot_mean_rmse(
        mean,
        main_seg,
        os.path.join(main_plots_dir, "mean_rmse_no_wheel_main_segment.png"),
        no_wheel=True,
        title="Mean RMSE across runs, reliable/open segment, no wheel",
    )
    plot_mean_rmse(
        mean,
        all_seg,
        os.path.join(main_plots_dir, "mean_rmse_no_wheel_all_samples.png"),
        no_wheel=True,
        title="Mean RMSE across runs, all samples, no wheel",
    )
    plot_open_vs_under_rmse(
        final_summary_no_wheel,
        os.path.join(main_plots_dir, "rmse_open_vs_under_panel_no_wheel.png"),
        no_wheel=True,
        sigma_good=args.sigma_good,
        title="Open/reliable vs under-panel/degraded RMSE, no wheel",
    )
    plot_trajectory(
        final_no_wheel_dir,
        os.path.join(main_plots_dir, "trajectory_comparison_no_wheel.png"),
        no_wheel=True,
        title="Trajectory comparison, final selected methods, no wheel",
    )
    plot_error_over_time(
        final_no_wheel_dir,
        os.path.join(main_plots_dir, "error_over_time_no_wheel.png"),
        no_wheel=True,
        sigma_good=args.sigma_good,
        title="2D error over time, no wheel; shaded = degraded reference",
    )
    plot_error_distribution_boxplot(
        final_no_wheel_dir,
        os.path.join(main_plots_dir, "error_distribution_boxplot_no_wheel_open_reliable.png"),
        no_wheel=True,
        segment="open_reliable",
        title="2D error distribution, open/reliable segment, no wheel",
    )
    plot_error_cdf(
        final_no_wheel_dir,
        os.path.join(main_plots_dir, "cdf_error_no_wheel_open_reliable.png"),
        no_wheel=True,
        segment="open_reliable",
        title="Cumulative 2D error distribution, open/reliable segment, no wheel",
    )
    plot_ranking_stability(
        mean,
        main_seg,
        os.path.join(main_plots_dir, "ranking_stability_no_wheel.png"),
    )

    print("Creating diagnostics and appendix plots...")
    plot_trajectory(
        final_dir,
        os.path.join(diag_dir, "trajectory_comparison_with_wheel.png"),
        no_wheel=False,
        title="Trajectory comparison including wheel odometry baseline",
    )
    plot_error_over_time(
        final_dir,
        os.path.join(diag_dir, "error_over_time_with_wheel.png"),
        no_wheel=False,
        sigma_good=args.sigma_good,
        title="2D error over time including wheel baseline; shaded = degraded reference",
    )
    plot_error_over_distance(
        final_no_wheel_dir,
        os.path.join(diag_dir, "error_over_distance_no_wheel.png"),
        no_wheel=True,
        title="2D error over reference path distance, no wheel",
    )
    plot_confidence_over_time(
        final_no_wheel_dir,
        os.path.join(diag_dir, "confidence_over_time_no_wheel.png"),
        no_wheel=True,
        sigma_good=args.sigma_good,
        title="Matching/alignment confidence over time, no wheel",
    )
    plot_confidence_distribution(
        final_no_wheel_dir,
        os.path.join(diag_dir, "confidence_distribution_no_wheel.png"),
        no_wheel=True,
        title="Matching/alignment confidence distribution, no wheel",
    )
    plot_time_sync_diagnostics(
        final_no_wheel_dir,
        os.path.join(diag_dir, "time_sync_diagnostics_no_wheel.png"),
        no_wheel=True,
        title="Time synchronization diagnostics, no wheel",
    )
    plot_sample_count(
        final_summary_no_wheel,
        main_seg,
        os.path.join(diag_dir, "sample_count_no_wheel_main_segment.png"),
        no_wheel=True,
        title="Matched sample count, reliable/open segment, no wheel",
    )
    plot_fixposition_uncertainty(
        final_no_wheel_dir,
        os.path.join(diag_dir, "fixposition_sigma_over_time.png"),
        os.path.join(diag_dir, "fixposition_sigma_histogram.png"),
        os.path.join(diag_dir, "reference_quality_sample_distribution.png"),
    )
    plot_error_vs_sigma(
        final_no_wheel_dir,
        os.path.join(diag_dir, "error_vs_fixposition_sigma_no_wheel.png"),
        no_wheel=True,
        title="2D error versus Fixposition uncertainty, no wheel",
    )
    plot_trajectory_segments(
        final_no_wheel_dir,
        os.path.join(diag_dir, "trajectory_open_under_panel_colored.png"),
    )
    plot_error_distribution_boxplot(
        final_no_wheel_dir,
        os.path.join(diag_dir, "error_distribution_boxplot_no_wheel_under_panel.png"),
        no_wheel=True,
        segment="under_panel_degraded",
        title="2D error distribution, under-panel/degraded segment, no wheel",
    )
    plot_error_cdf(
        final_no_wheel_dir,
        os.path.join(diag_dir, "cdf_error_no_wheel_under_panel.png"),
        no_wheel=True,
        segment="under_panel_degraded",
        title="Cumulative 2D error distribution, under-panel/degraded segment, no wheel",
    )
    plot_open_vs_under_rmse(
        final_summary,
        os.path.join(diag_dir, "rmse_open_vs_under_panel_with_wheel.png"),
        no_wheel=False,
        sigma_good=args.sigma_good,
        title="Open/reliable vs under-panel/degraded RMSE including wheel baseline",
    )

    skipped = []
    z_ok = plot_z_over_time(
        final_no_wheel_dir,
        os.path.join(diag_dir, "z_over_time_no_wheel.png"),
        no_wheel=True,
        title="Z over time, no wheel",
    )
    zerr_ok = plot_z_error_over_time(
        final_no_wheel_dir,
        os.path.join(diag_dir, "z_error_over_time_no_wheel.png"),
        no_wheel=True,
        title="Z error over time, no wheel",
    )
    if not z_ok:
        skipped.append("Z-over-time plot was skipped because the matched CSV files do not contain z columns.")
    if not zerr_ok:
        skipped.append("Z-error-over-time plot was skipped because the matched CSV files do not contain z-error or ref/estimated z columns.")

    print("Writing reports...")
    write_reports(
        out_dir,
        args.run_dirs,
        best,
        mean,
        final_summary,
        final_summary_no_wheel,
        ranking,
        degradation,
        degradation_no_wheel,
        skipped,
        args.sigma_good,
        args.sigma_bad,
    )

    print("\nDone.")
    print(f"Final report: {os.path.join(out_dir, 'final_report.md')}")
    print(f"Main plots:    {main_plots_dir}")
    print(f"Diagnostics:   {diag_dir}")
    print(f"Tables:        {tables_dir}")


if __name__ == "__main__":
    main()
