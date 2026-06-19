#!/usr/bin/env python3
"""
Analyze localization method performance while accounting for Fixposition reference reliability.

This version is tailored to the existing matched CSV format:
time_s,ref_x,ref_y,est_x_aligned,est_y_aligned,error_2d_m,confidence,fixposition_sigma_xy_m,time_diff_s

It does NOT need to re-match with Fixposition reliability files, because each matched CSV
already contains fixposition_sigma_xy_m.

Usage:
  cd ~/proj2_ws/Project2

  python3 analyze_runs_by_reference_quality.py \
    --runs-dir analysis_results/visual_all_best_20260614_173040 \
    --out-dir analysis_results/reference_quality_analysis_20260614_173040

Outputs:
  - reference_quality_summary.csv
  - reference_quality_report.md
  - rmse_by_reference_quality.png
  - sample_count_by_reference_quality.png
  - error_vs_reference_sigma.png
  - error_over_time_by_method.png
  - per-method filtered csv files
"""

import argparse
import glob
import os
from datetime import datetime

import numpy as np
import pandas as pd

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def method_name_from_file(path):
    base = os.path.basename(path).replace("_matched.csv", "")
    mapping = {
        "fast_lio1_bag": "FAST-LIO1 bag",
        "fast_lio2_live": "FAST-LIO2",
        "kiss_icp": "KISS-ICP",
        "lio_sam": "LIO-SAM",
        "wheel_odom": "Wheel odom",
    }
    return mapping.get(base, base)


def quality_label(sigma, good, bad):
    if pd.isna(sigma):
        return "unknown"
    if sigma < 0.10:
        return "excellent_sigma_lt_0.10m"
    if sigma < good:
        return f"good_sigma_0.10_{good:.2f}m"
    if sigma < bad:
        return f"degraded_sigma_{good:.2f}_{bad:.2f}m"
    return f"bad_sigma_ge_{bad:.2f}m"


def rmse(x):
    x = np.asarray(x, dtype=float)
    x = x[~np.isnan(x)]
    if len(x) == 0:
        return np.nan
    return float(np.sqrt(np.mean(x ** 2)))


def pct(n, d):
    return 0.0 if d == 0 else 100.0 * n / d


def summarize(df, method, segment):
    if len(df) == 0:
        return {
            "method": method,
            "segment": segment,
            "samples": 0,
            "sample_share_pct": np.nan,
            "rmse_2d_m": np.nan,
            "mae_2d_m": np.nan,
            "median_error_2d_m": np.nan,
            "p95_error_2d_m": np.nan,
            "mean_error_2d_m": np.nan,
            "mean_confidence": np.nan,
            "median_confidence": np.nan,
            "mean_fixposition_sigma_xy_m": np.nan,
            "median_fixposition_sigma_xy_m": np.nan,
            "p95_fixposition_sigma_xy_m": np.nan,
            "max_fixposition_sigma_xy_m": np.nan,
            "mean_time_diff_s": np.nan,
            "max_time_diff_s": np.nan,
        }

    err = df["error_2d_m"].astype(float)
    sig = df["fixposition_sigma_xy_m"].astype(float)

    return {
        "method": method,
        "segment": segment,
        "samples": int(len(df)),
        "sample_share_pct": np.nan,
        "rmse_2d_m": rmse(err),
        "mae_2d_m": float(np.mean(np.abs(err))),
        "median_error_2d_m": float(np.median(err)),
        "p95_error_2d_m": float(np.percentile(err, 95)),
        "mean_error_2d_m": float(np.mean(err)),
        "mean_confidence": float(np.mean(df["confidence"])) if "confidence" in df.columns else np.nan,
        "median_confidence": float(np.median(df["confidence"])) if "confidence" in df.columns else np.nan,
        "mean_fixposition_sigma_xy_m": float(np.mean(sig)),
        "median_fixposition_sigma_xy_m": float(np.median(sig)),
        "p95_fixposition_sigma_xy_m": float(np.percentile(sig, 95)),
        "max_fixposition_sigma_xy_m": float(np.max(sig)),
        "mean_time_diff_s": float(np.mean(df["time_diff_s"])) if "time_diff_s" in df.columns else np.nan,
        "max_time_diff_s": float(np.max(df["time_diff_s"])) if "time_diff_s" in df.columns else np.nan,
    }


def process_file(path, out_dir, sigma_good, sigma_bad):
    method = method_name_from_file(path)
    df = pd.read_csv(path)

    required = ["time_s", "error_2d_m", "fixposition_sigma_xy_m"]
    missing = [c for c in required if c not in df.columns]
    if missing:
        raise ValueError(f"{path} missing columns: {missing}")

    df["reference_quality"] = df["fixposition_sigma_xy_m"].apply(
        lambda s: quality_label(s, sigma_good, sigma_bad)
    )
    df["reference_usable_main"] = df["fixposition_sigma_xy_m"] < sigma_good

    safe_method = method.replace(" ", "_").replace("/", "_")
    df.to_csv(os.path.join(out_dir, f"{safe_method}_with_reference_quality.csv"), index=False)

    rows = []
    rows.append(summarize(df, method, "all_samples"))
    rows.append(summarize(df[df["fixposition_sigma_xy_m"] < 0.10], method, "excellent_sigma_lt_0.10m"))
    rows.append(summarize(df[(df["fixposition_sigma_xy_m"] >= 0.10) & (df["fixposition_sigma_xy_m"] < sigma_good)], method, f"good_sigma_0.10_{sigma_good:.2f}m"))
    rows.append(summarize(df[(df["fixposition_sigma_xy_m"] >= sigma_good) & (df["fixposition_sigma_xy_m"] < sigma_bad)], method, f"degraded_sigma_{sigma_good:.2f}_{sigma_bad:.2f}m"))
    rows.append(summarize(df[df["fixposition_sigma_xy_m"] >= sigma_bad], method, f"bad_sigma_ge_{sigma_bad:.2f}m"))
    rows.append(summarize(df[df["reference_usable_main"]], method, f"MAIN_USABLE_sigma_lt_{sigma_good:.2f}m"))
    rows.append(summarize(df[~df["reference_usable_main"]], method, f"NOT_MAIN_sigma_ge_{sigma_good:.2f}m"))

    # Fill sample shares per method
    total = len(df)
    for r in rows:
        r["sample_share_pct"] = pct(r["samples"], total)

    return method, df, rows


def make_rmse_plot(summary, out_dir, sigma_good, sigma_bad):
    segs = [
        f"MAIN_USABLE_sigma_lt_{sigma_good:.2f}m",
        f"degraded_sigma_{sigma_good:.2f}_{sigma_bad:.2f}m",
        f"bad_sigma_ge_{sigma_bad:.2f}m",
    ]
    plot_df = summary[summary["segment"].isin(segs)].copy()
    if plot_df.empty:
        return

    methods = list(plot_df["method"].drop_duplicates())
    x = np.arange(len(methods))
    width = 0.25

    plt.figure(figsize=(12, 6))
    for i, seg in enumerate(segs):
        vals = []
        for m in methods:
            row = plot_df[(plot_df["method"] == m) & (plot_df["segment"] == seg)]
            vals.append(float(row["rmse_2d_m"].iloc[0]) if len(row) else np.nan)
        plt.bar(x + (i - 1) * width, vals, width, label=seg)

    plt.xticks(x, methods, rotation=20, ha="right")
    plt.ylabel("2D RMSE versus Fixposition reference [m]")
    plt.title("Localization RMSE by Fixposition reference quality")
    plt.grid(True, axis="y")
    plt.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(out_dir, "rmse_by_reference_quality.png"), dpi=200)
    plt.close()


def make_sample_plot(summary, out_dir, sigma_good, sigma_bad):
    segs = [
        f"MAIN_USABLE_sigma_lt_{sigma_good:.2f}m",
        f"degraded_sigma_{sigma_good:.2f}_{sigma_bad:.2f}m",
        f"bad_sigma_ge_{sigma_bad:.2f}m",
    ]
    plot_df = summary[summary["segment"].isin(segs)].copy()
    if plot_df.empty:
        return

    methods = list(plot_df["method"].drop_duplicates())
    x = np.arange(len(methods))
    width = 0.25

    plt.figure(figsize=(12, 6))
    for i, seg in enumerate(segs):
        vals = []
        for m in methods:
            row = plot_df[(plot_df["method"] == m) & (plot_df["segment"] == seg)]
            vals.append(int(row["samples"].iloc[0]) if len(row) else 0)
        plt.bar(x + (i - 1) * width, vals, width, label=seg)

    plt.xticks(x, methods, rotation=20, ha="right")
    plt.ylabel("Matched samples")
    plt.title("Sample count by Fixposition reference quality")
    plt.grid(True, axis="y")
    plt.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(out_dir, "sample_count_by_reference_quality.png"), dpi=200)
    plt.close()


def make_error_vs_sigma_plot(method_dfs, out_dir):
    plt.figure(figsize=(10, 7))
    for method, df in method_dfs:
        sub = df[["fixposition_sigma_xy_m", "error_2d_m"]].dropna()
        if len(sub) > 5000:
            sub = sub.sample(5000, random_state=42)
        plt.scatter(sub["fixposition_sigma_xy_m"], sub["error_2d_m"], s=5, alpha=0.35, label=method)

    plt.xlabel("Fixposition reported sigma_xy [m]")
    plt.ylabel("2D error versus Fixposition reference [m]")
    plt.title("Localization error versus Fixposition reference uncertainty")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(out_dir, "error_vs_reference_sigma.png"), dpi=200)
    plt.close()


def make_error_time_plot(method_dfs, out_dir, sigma_good, sigma_bad):
    plt.figure(figsize=(13, 6))
    for method, df in method_dfs:
        plt.plot(df["time_s"], df["error_2d_m"], linewidth=1, label=method)

    # Add reference uncertainty background from first method
    if method_dfs:
        df0 = method_dfs[0][1]
        t = df0["time_s"]
        sig = df0["fixposition_sigma_xy_m"]
        ymin, ymax = plt.ylim()

        degraded = sig >= sigma_good
        bad = sig >= sigma_bad

        # Mark bad/degraded as transparent spans using contiguous ranges
        def spans(mask):
            ranges = []
            start = None
            prev_t = None
            for ti, mi in zip(t, mask):
                if mi and start is None:
                    start = ti
                if not mi and start is not None:
                    ranges.append((start, prev_t))
                    start = None
                prev_t = ti
            if start is not None:
                ranges.append((start, prev_t))
            return ranges

        for a, b in spans(degraded):
            plt.axvspan(a, b, alpha=0.08)
        for a, b in spans(bad):
            plt.axvspan(a, b, alpha=0.12)

    plt.xlabel("Time [s]")
    plt.ylabel("2D error [m]")
    plt.title("Localization error over time; shaded areas indicate degraded Fixposition reference")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(out_dir, "error_over_time_by_method.png"), dpi=200)
    plt.close()


def save_report(summary, out_dir, sigma_good, sigma_bad):
    path = os.path.join(out_dir, "reference_quality_report.md")
    main_seg = f"MAIN_USABLE_sigma_lt_{sigma_good:.2f}m"
    main = summary[summary["segment"] == main_seg].copy().sort_values("rmse_2d_m")

    with open(path, "w") as f:
        f.write("# Localization results filtered by Fixposition reference quality\n\n")
        f.write(f"Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n\n")

        f.write("## Why this analysis is needed\n\n")
        f.write(
            "The Fixposition trajectory is a fused reference trajectory, not absolute ground truth. "
            "Because the reported horizontal uncertainty increases strongly during part of the recording, "
            "the localization methods are evaluated separately for reliable and degraded reference segments.\n\n"
        )

        f.write("## Reference-quality thresholds\n\n")
        f.write("- Excellent: `sigma_xy < 0.10 m`\n")
        f.write(f"- Main usable: `sigma_xy < {sigma_good:.2f} m`\n")
        f.write(f"- Degraded: `{sigma_good:.2f} m <= sigma_xy < {sigma_bad:.2f} m`\n")
        f.write(f"- Bad / not suitable as hard reference: `sigma_xy >= {sigma_bad:.2f} m`\n\n")

        f.write("## Main result: reliable Fixposition reference only\n\n")
        f.write("| Rank | Method | Samples | RMSE [m] | MAE [m] | Median error [m] | p95 error [m] | Median ref sigma [m] | Sample share [%] |\n")
        f.write("|---:|---|---:|---:|---:|---:|---:|---:|---:|\n")
        for i, row in enumerate(main.itertuples(index=False), start=1):
            f.write(
                f"| {i} | {row.method} | {int(row.samples)} | {row.rmse_2d_m:.4f} | "
                f"{row.mae_2d_m:.4f} | {row.median_error_2d_m:.4f} | {row.p95_error_2d_m:.4f} | "
                f"{row.median_fixposition_sigma_xy_m:.4f} | {row.sample_share_pct:.2f} |\n"
            )

        f.write("\n## Full summary\n\n")
        f.write("| Method | Segment | Samples | Share [%] | RMSE [m] | Median error [m] | p95 error [m] | Median ref sigma [m] | p95 ref sigma [m] |\n")
        f.write("|---|---|---:|---:|---:|---:|---:|---:|---:|\n")
        for row in summary.itertuples(index=False):
            def fmt(x):
                return "" if pd.isna(x) else f"{x:.4f}"
            f.write(
                f"| {row.method} | {row.segment} | {int(row.samples)} | {row.sample_share_pct:.2f} | "
                f"{fmt(row.rmse_2d_m)} | {fmt(row.median_error_2d_m)} | {fmt(row.p95_error_2d_m)} | "
                f"{fmt(row.median_fixposition_sigma_xy_m)} | {fmt(row.p95_fixposition_sigma_xy_m)} |\n"
            )

        f.write("\n## Thesis wording\n\n")
        f.write(
            "The localization methods are evaluated with respect to the Fixposition fused reference trajectory. "
            "Since the Fixposition reference itself reports degraded horizontal uncertainty during part of the recording, "
            f"the main RMSE comparison is based only on samples with `sigma_xy < {sigma_good:.2f} m`. "
            "Segments with higher reference uncertainty are reported separately and are not interpreted as hard ground truth.\n"
        )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs-dir", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--sigma-good", type=float, default=0.30)
    parser.add_argument("--sigma-bad", type=float, default=1.00)
    args = parser.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)

    files = sorted(glob.glob(os.path.join(args.runs_dir, "*_matched.csv")))
    if not files:
        raise FileNotFoundError(f"No *_matched.csv files found in {args.runs_dir}")

    all_rows = []
    method_dfs = []

    print("Processing:")
    for fpath in files:
        print(f"  - {fpath}")
        method, df, rows = process_file(fpath, args.out_dir, args.sigma_good, args.sigma_bad)
        all_rows.extend(rows)
        method_dfs.append((method, df))

    summary = pd.DataFrame(all_rows)
    summary.to_csv(os.path.join(args.out_dir, "reference_quality_summary.csv"), index=False)

    make_rmse_plot(summary, args.out_dir, args.sigma_good, args.sigma_bad)
    make_sample_plot(summary, args.out_dir, args.sigma_good, args.sigma_bad)
    make_error_vs_sigma_plot(method_dfs, args.out_dir)
    make_error_time_plot(method_dfs, args.out_dir, args.sigma_good, args.sigma_bad)
    save_report(summary, args.out_dir, args.sigma_good, args.sigma_bad)

    print("\nDone.")
    print(f"Results saved in: {args.out_dir}")
    print(f"Open report:")
    print(f"less {os.path.join(args.out_dir, 'reference_quality_report.md')}")


if __name__ == "__main__":
    main()
