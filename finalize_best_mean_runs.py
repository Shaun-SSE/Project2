#!/usr/bin/env python3
"""
Finalize localization benchmark results from multiple run directories.

Input directories must contain *_matched.csv files with columns:
time_s, ref_x, ref_y, est_x_aligned, est_y_aligned, error_2d_m,
confidence, fixposition_sigma_xy_m, time_diff_s

Outputs:
- final_best_per_method/                  selected best matched CSV per method
- final_best_per_method_no_wheel/         same, without wheel odom
- tables/all_run_segment_metrics.csv
- tables/best_run_selection.csv
- tables/mean_metrics_across_runs.csv
- tables/final_segment_summary_with_wheel.csv
- tables/final_segment_summary_no_wheel.csv
- plots/final_rmse_split_with_wheel.png
- plots/final_rmse_split_no_wheel.png
- plots/mean_rmse_across_runs_main_segment.png
- plots/final_error_over_time_with_wheel.png
- plots/final_error_over_time_no_wheel.png
- final_report.md
"""

import argparse
import glob
import os
import shutil
from datetime import datetime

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


def method_from_file(path):
    base = os.path.basename(path).replace("_matched.csv", "")
    return METHOD_MAP.get(base, base)


def file_for_method(method):
    return METHOD_FILE_MAP.get(method, method.lower().replace(" ", "_") + "_matched.csv")


def rmse(values):
    v = np.asarray(values, dtype=float)
    v = v[~np.isnan(v)]
    return float(np.sqrt(np.mean(v ** 2))) if len(v) else np.nan


def mean(values):
    v = np.asarray(values, dtype=float)
    v = v[~np.isnan(v)]
    return float(np.mean(v)) if len(v) else np.nan


def std(values):
    v = np.asarray(values, dtype=float)
    v = v[~np.isnan(v)]
    return float(np.std(v, ddof=1)) if len(v) > 1 else np.nan


def perc(values, q):
    v = np.asarray(values, dtype=float)
    v = v[~np.isnan(v)]
    return float(np.percentile(v, q)) if len(v) else np.nan


def ordered(methods):
    idx = {m: i for i, m in enumerate(METHOD_ORDER)}
    return sorted(methods, key=lambda m: idx.get(m, 999))


def masks(df, sigma_good, sigma_bad):
    sig = df["fixposition_sigma_xy_m"]
    return {
        "all_samples": np.ones(len(df), dtype=bool),
        f"MAIN_RELIABLE_OPEN_sigma_lt_{sigma_good:.2f}m": sig < sigma_good,
        f"UNDER_PANEL_OR_DEGRADED_sigma_ge_{sigma_good:.2f}m": sig >= sigma_good,
        f"degraded_sigma_{sigma_good:.2f}_{sigma_bad:.2f}m": (sig >= sigma_good) & (sig < sigma_bad),
        f"bad_reference_sigma_ge_{sigma_bad:.2f}m": sig >= sigma_bad,
    }


def summarize(df, method, run_dir, segment, mask):
    sub = df.loc[mask].copy()
    total = max(len(df), 1)
    base = {
        "run_dir": run_dir,
        "run_name": os.path.basename(run_dir.rstrip("/")),
        "method": method,
        "segment": segment,
        "samples": int(len(sub)),
        "sample_share_pct": 100.0 * len(sub) / total,
    }
    if len(sub) == 0:
        for k in [
            "rmse_2d_m", "mae_2d_m", "median_error_2d_m", "p95_error_2d_m",
            "mean_confidence", "median_confidence", "mean_fixposition_sigma_xy_m",
            "median_fixposition_sigma_xy_m", "p95_fixposition_sigma_xy_m",
            "max_fixposition_sigma_xy_m", "mean_time_diff_s", "max_time_diff_s",
        ]:
            base[k] = np.nan
        return base

    err = sub["error_2d_m"].astype(float)
    sig = sub["fixposition_sigma_xy_m"].astype(float)
    base.update({
        "rmse_2d_m": rmse(err),
        "mae_2d_m": float(np.mean(np.abs(err))),
        "median_error_2d_m": float(np.median(err)),
        "p95_error_2d_m": perc(err, 95),
        "mean_confidence": mean(sub["confidence"]) if "confidence" in sub else np.nan,
        "median_confidence": float(np.median(sub["confidence"])) if "confidence" in sub else np.nan,
        "mean_fixposition_sigma_xy_m": mean(sig),
        "median_fixposition_sigma_xy_m": float(np.median(sig)),
        "p95_fixposition_sigma_xy_m": perc(sig, 95),
        "max_fixposition_sigma_xy_m": float(np.max(sig)),
        "mean_time_diff_s": mean(sub["time_diff_s"]) if "time_diff_s" in sub else np.nan,
        "max_time_diff_s": float(np.max(sub["time_diff_s"])) if "time_diff_s" in sub else np.nan,
    })
    return base


def read_metrics(run_dirs, sigma_good, sigma_bad):
    rows, records = [], []
    for run_dir in run_dirs:
        files = sorted(glob.glob(os.path.join(run_dir, "*_matched.csv")))
        if not files:
            print(f"WARNING: no *_matched.csv in {run_dir}")
        for path in files:
            method = method_from_file(path)
            df = pd.read_csv(path)
            req = ["time_s", "error_2d_m", "fixposition_sigma_xy_m"]
            missing = [c for c in req if c not in df.columns]
            if missing:
                print(f"WARNING: skip {path}, missing {missing}")
                continue
            for segment, mask in masks(df, sigma_good, sigma_bad).items():
                rows.append(summarize(df, method, run_dir, segment, mask))
            records.append({
                "run_dir": run_dir,
                "run_name": os.path.basename(run_dir.rstrip("/")),
                "method": method,
                "file_path": path,
            })
    return pd.DataFrame(rows), pd.DataFrame(records)


def select_best(metrics, files, sigma_good):
    seg = f"MAIN_RELIABLE_OPEN_sigma_lt_{sigma_good:.2f}m"
    main = metrics[(metrics["segment"] == seg) & (metrics["samples"] > 0)].copy()
    if main.empty:
        raise RuntimeError(f"No rows for {seg}")
    rows = []
    for method, group in main.groupby("method"):
        best = group.sort_values(["rmse_2d_m", "samples"], ascending=[True, False]).iloc[0].to_dict()
        match = files[(files["method"] == method) & (files["run_dir"] == best["run_dir"])]
        best["source_file"] = match["file_path"].iloc[0] if len(match) else ""
        rows.append(best)
    return pd.DataFrame(rows)


def mean_metrics(metrics):
    numeric = [
        "samples", "sample_share_pct", "rmse_2d_m", "mae_2d_m", "median_error_2d_m",
        "p95_error_2d_m", "mean_confidence", "median_confidence",
        "mean_fixposition_sigma_xy_m", "median_fixposition_sigma_xy_m",
        "p95_fixposition_sigma_xy_m", "max_fixposition_sigma_xy_m",
        "mean_time_diff_s", "max_time_diff_s",
    ]
    rows = []
    for (method, segment), g in metrics.groupby(["method", "segment"]):
        row = {"method": method, "segment": segment, "n_runs": int(g["run_name"].nunique())}
        for c in numeric:
            row[f"{c}_mean"] = mean(g[c])
            row[f"{c}_std"] = std(g[c])
            row[f"{c}_min"] = float(np.nanmin(g[c])) if g[c].notna().any() else np.nan
            row[f"{c}_max"] = float(np.nanmax(g[c])) if g[c].notna().any() else np.nan
        rows.append(row)
    return pd.DataFrame(rows)


def copy_best(best, out_dir):
    best_dir = os.path.join(out_dir, "final_best_per_method")
    no_wheel_dir = os.path.join(out_dir, "final_best_per_method_no_wheel")
    os.makedirs(best_dir, exist_ok=True)
    os.makedirs(no_wheel_dir, exist_ok=True)
    for row in best.itertuples(index=False):
        if not os.path.exists(row.source_file):
            continue
        name = file_for_method(row.method)
        shutil.copy2(row.source_file, os.path.join(best_dir, name))
        if row.method != "Wheel odom":
            shutil.copy2(row.source_file, os.path.join(no_wheel_dir, name))
    return best_dir, no_wheel_dir


def final_summary(input_dir, sigma_good, sigma_bad):
    rows = []
    for path in sorted(glob.glob(os.path.join(input_dir, "*_matched.csv"))):
        method = method_from_file(path)
        df = pd.read_csv(path)
        for segment, mask in masks(df, sigma_good, sigma_bad).items():
            rows.append(summarize(df, method, input_dir, segment, mask))
    return pd.DataFrame(rows)


def plot_rmse(summary, plots_dir, sigma_good, tag):
    main = f"MAIN_RELIABLE_OPEN_sigma_lt_{sigma_good:.2f}m"
    deg = f"UNDER_PANEL_OR_DEGRADED_sigma_ge_{sigma_good:.2f}m"
    df = summary[summary["segment"].isin([main, deg])].copy()
    if df.empty:
        return
    methods = ordered(df["method"].unique())
    x = np.arange(len(methods))
    width = 0.35
    plt.figure(figsize=(11, 6))
    for i, seg in enumerate([main, deg]):
        vals = []
        for m in methods:
            r = df[(df["method"] == m) & (df["segment"] == seg)]
            vals.append(float(r["rmse_2d_m"].iloc[0]) if len(r) else np.nan)
        plt.bar(x + (i - 0.5) * width, vals, width, label=seg)
    plt.xticks(x, methods, rotation=20, ha="right")
    plt.ylabel("2D RMSE vs Fixposition reference [m]")
    plt.title(f"Final RMSE split by reference segment ({tag})")
    plt.grid(True, axis="y")
    plt.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(plots_dir, f"final_rmse_split_{tag}.png"), dpi=200)
    plt.close()


def plot_mean(mean_df, plots_dir, sigma_good):
    seg = f"MAIN_RELIABLE_OPEN_sigma_lt_{sigma_good:.2f}m"
    df = mean_df[mean_df["segment"] == seg].copy()
    if df.empty:
        return
    methods = ordered(df["method"].unique())
    df = df.set_index("method").loc[methods].reset_index()
    x = np.arange(len(df))
    yerr = df["rmse_2d_m_std"].fillna(0.0)
    plt.figure(figsize=(10, 6))
    plt.bar(x, df["rmse_2d_m_mean"], yerr=yerr, capsize=5)
    plt.xticks(x, df["method"], rotation=20, ha="right")
    plt.ylabel("Mean RMSE across runs [m]")
    plt.title("Mean RMSE across runs, reliable segment only")
    plt.grid(True, axis="y")
    plt.tight_layout()
    plt.savefig(os.path.join(plots_dir, "mean_rmse_across_runs_main_segment.png"), dpi=200)
    plt.close()


def plot_error_time(input_dir, plots_dir, sigma_good, tag):
    files = sorted(glob.glob(os.path.join(input_dir, "*_matched.csv")))
    if not files:
        return
    plt.figure(figsize=(13, 6))
    df0 = None
    for path in files:
        method = method_from_file(path)
        df = pd.read_csv(path)
        if df0 is None:
            df0 = df
        plt.plot(df["time_s"], df["error_2d_m"], linewidth=1, label=method)
    if df0 is not None:
        t = df0["time_s"].to_numpy()
        bad = (df0["fixposition_sigma_xy_m"] >= sigma_good).to_numpy()
        start, prev = None, None
        for ti, bi in zip(t, bad):
            if bi and start is None:
                start = ti
            if (not bi) and start is not None:
                plt.axvspan(start, prev, alpha=0.08)
                start = None
            prev = ti
        if start is not None:
            plt.axvspan(start, prev, alpha=0.08)
    plt.xlabel("Time [s]")
    plt.ylabel("2D error [m]")
    plt.title(f"Final error over time ({tag}); shaded = degraded reference")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(plots_dir, f"final_error_over_time_{tag}.png"), dpi=200)
    plt.close()


def write_report(out_dir, run_dirs, best, mean_df, final, sigma_good, sigma_bad):
    path = os.path.join(out_dir, "final_report.md")
    main = f"MAIN_RELIABLE_OPEN_sigma_lt_{sigma_good:.2f}m"
    deg = f"UNDER_PANEL_OR_DEGRADED_sigma_ge_{sigma_good:.2f}m"
    best_main = best.sort_values("rmse_2d_m")
    final_main = final[final["segment"] == main].copy().sort_values("rmse_2d_m")
    mean_main = mean_df[mean_df["segment"] == main].copy().sort_values("rmse_2d_m_mean")
    with open(path, "w") as f:
        f.write("# Final localization benchmark results\n\n")
        f.write(f"Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n\n")
        f.write("## Input run directories\n\n")
        for rd in run_dirs:
            f.write(f"- `{rd}`\n")
        f.write("\n")
        f.write("## Selection rule\n\n")
        f.write(f"Best run per method is selected by lowest RMSE where `fixposition_sigma_xy_m < {sigma_good:.2f} m`.\n")
        f.write(f"The under-panel/degraded segment is `fixposition_sigma_xy_m >= {sigma_good:.2f} m`; bad reference is `>= {sigma_bad:.2f} m`.\n\n")
        f.write("## Best run selected per method\n\n")
        f.write("| Method | Selected run | Samples | RMSE [m] | Median error [m] | p95 error [m] |\n")
        f.write("|---|---|---:|---:|---:|---:|\n")
        for r in best_main.itertuples(index=False):
            f.write(f"| {r.method} | `{r.run_name}` | {int(r.samples)} | {r.rmse_2d_m:.4f} | {r.median_error_2d_m:.4f} | {r.p95_error_2d_m:.4f} |\n")
        f.write("\n## Final best-per-method result, reliable/open segment\n\n")
        f.write("| Rank | Method | RMSE [m] | Samples | Share [%] | Median error [m] | p95 error [m] |\n")
        f.write("|---:|---|---:|---:|---:|---:|---:|\n")
        for i, r in enumerate(final_main.itertuples(index=False), start=1):
            f.write(f"| {i} | {r.method} | {r.rmse_2d_m:.4f} | {int(r.samples)} | {r.sample_share_pct:.2f} | {r.median_error_2d_m:.4f} | {r.p95_error_2d_m:.4f} |\n")
        f.write("\n## Mean performance across all runs, reliable/open segment\n\n")
        f.write("| Method | Runs | Mean RMSE [m] | Std RMSE [m] | Min RMSE [m] | Max RMSE [m] |\n")
        f.write("|---|---:|---:|---:|---:|---:|\n")
        for r in mean_main.itertuples(index=False):
            stdtxt = "" if pd.isna(r.rmse_2d_m_std) else f"{r.rmse_2d_m_std:.4f}"
            f.write(f"| {r.method} | {int(r.n_runs)} | {r.rmse_2d_m_mean:.4f} | {stdtxt} | {r.rmse_2d_m_min:.4f} | {r.rmse_2d_m_max:.4f} |\n")
        f.write("\n## Final split: reliable/open vs under-panel/degraded\n\n")
        f.write("| Method | Segment | Samples | RMSE [m] | Median error [m] | p95 error [m] | Median ref sigma [m] |\n")
        f.write("|---|---|---:|---:|---:|---:|---:|\n")
        show = final[final["segment"].isin([main, deg, f"bad_reference_sigma_ge_{sigma_bad:.2f}m"])]
        for r in show.sort_values(["method", "segment"]).itertuples(index=False):
            f.write(f"| {r.method} | {r.segment} | {int(r.samples)} | {r.rmse_2d_m:.4f} | {r.median_error_2d_m:.4f} | {r.p95_error_2d_m:.4f} | {r.median_fixposition_sigma_xy_m:.4f} |\n")
        f.write("\n## Thesis wording\n\n")
        f.write(f"For the final benchmark, the best run for each method was selected based on RMSE in the reliable Fixposition-reference segment (`fixposition_sigma_xy_m < {sigma_good:.2f} m`). The remaining trajectory was reported separately as a degraded/under-panel segment and was not interpreted as hard ground truth. Wheel odometry was retained as a baseline, while a separate no-wheel figure set was generated to avoid scale distortion in the SLAM comparison plots.\n")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--run-dirs", nargs="+", required=True)
    p.add_argument("--out-dir", required=True)
    p.add_argument("--sigma-good", type=float, default=0.30)
    p.add_argument("--sigma-bad", type=float, default=1.00)
    args = p.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    tables = os.path.join(args.out_dir, "tables")
    plots = os.path.join(args.out_dir, "plots")
    os.makedirs(tables, exist_ok=True)
    os.makedirs(plots, exist_ok=True)

    print("Reading metrics...")
    metrics, files = read_metrics(args.run_dirs, args.sigma_good, args.sigma_bad)
    if metrics.empty:
        raise RuntimeError("No metrics computed. Check input directories.")
    metrics.to_csv(os.path.join(tables, "all_run_segment_metrics.csv"), index=False)
    files.to_csv(os.path.join(tables, "input_files_index.csv"), index=False)

    print("Selecting best run per method...")
    best = select_best(metrics, files, args.sigma_good)
    best.to_csv(os.path.join(tables, "best_run_selection.csv"), index=False)

    print("Computing mean metrics...")
    mean_df = mean_metrics(metrics)
    mean_df.to_csv(os.path.join(tables, "mean_metrics_across_runs.csv"), index=False)

    print("Copying best matched CSVs...")
    best_dir, no_wheel_dir = copy_best(best, args.out_dir)

    print("Creating final summaries...")
    final = final_summary(best_dir, args.sigma_good, args.sigma_bad)
    final_no_wheel = final_summary(no_wheel_dir, args.sigma_good, args.sigma_bad)
    final.to_csv(os.path.join(tables, "final_segment_summary_with_wheel.csv"), index=False)
    final_no_wheel.to_csv(os.path.join(tables, "final_segment_summary_no_wheel.csv"), index=False)

    print("Creating plots...")
    plot_rmse(final, plots, args.sigma_good, "with_wheel")
    plot_rmse(final_no_wheel, plots, args.sigma_good, "no_wheel")
    plot_mean(mean_df, plots, args.sigma_good)
    plot_error_time(best_dir, plots, args.sigma_good, "with_wheel")
    plot_error_time(no_wheel_dir, plots, args.sigma_good, "no_wheel")

    print("Writing report...")
    write_report(args.out_dir, args.run_dirs, best, mean_df, final, args.sigma_good, args.sigma_bad)

    print("\nDone.")
    print(f"Final output: {args.out_dir}")
    print(f"Open report:\nless {os.path.join(args.out_dir, 'final_report.md')}")


if __name__ == "__main__":
    main()
