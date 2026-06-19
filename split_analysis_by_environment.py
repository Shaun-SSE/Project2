#!/usr/bin/env python3
"""
Split an existing rich localization analysis into:
1. Open-air segment
2. Under-solar-panels segment

Default split:
- open_air: fixposition_sigma_xy_m < 0.30 m
- under_panels: fixposition_sigma_xy_m >= 0.30 m

Why this split?
The Fixposition uncertainty increases strongly under the solar panels in this dataset.
Using the reported horizontal sigma gives an objective way to separate open GNSS-friendly
conditions from degraded under-panel conditions.

Important:
This script uses the already matched/aligned CSV files from localization_analysis_all_rich.py.
That means the same global trajectory alignment is preserved. This is usually the fairest way
to compare local performance, because each segment is not re-aligned independently.

Run:
  python3 split_analysis_by_environment.py --input-dir analysis_results/all_best_YYYYMMDD_HHMMSS

Optional:
  python3 split_analysis_by_environment.py --input-dir ... --sigma-threshold 0.50
"""

import argparse
import csv
import math
import os
from pathlib import Path

import numpy as np
import pandas as pd

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


REQUIRED_COLUMNS = {
    "time_s",
    "ref_x",
    "ref_y",
    "est_x_aligned",
    "est_y_aligned",
    "error_2d_m",
    "confidence",
    "fixposition_sigma_xy_m",
    "time_diff_s",
}


def method_name_from_file(path: Path) -> str:
    name = path.name
    name = name.replace("_matched.csv", "")
    mapping = {
        "fast_lio1_bag": "FAST-LIO1_bag",
        "fast_lio2_live": "FAST-LIO2_live",
        "kiss_icp": "KISS-ICP",
        "lio_sam": "LIO-SAM",
        "wheel_odom": "Wheel_odom",
        "ekf_filtered": "EKF_filtered",
    }
    return mapping.get(name, name)


def distance_traveled(df: pd.DataFrame) -> float:
    if len(df) < 2:
        return 0.0
    xy = df[["ref_x", "ref_y"]].to_numpy(dtype=float)
    diffs = np.diff(xy, axis=0)
    return float(np.sum(np.linalg.norm(diffs, axis=1)))


def summarize_segment(method: str, segment: str, df: pd.DataFrame) -> dict:
    if len(df) == 0:
        return {
            "method": method,
            "segment": segment,
            "usable": False,
            "samples": 0,
            "duration_s": "",
            "distance_m": "",
            "rmse_2d_m": "",
            "mae_2d_m": "",
            "median_2d_m": "",
            "p95_2d_m": "",
            "max_2d_m": "",
            "mean_confidence": "",
            "min_confidence": "",
            "mean_fixposition_sigma_xy_m": "",
            "median_fixposition_sigma_xy_m": "",
            "mean_time_diff_s": "",
        }

    err = df["error_2d_m"].to_numpy(dtype=float)
    conf = df["confidence"].to_numpy(dtype=float)
    sigma = df["fixposition_sigma_xy_m"].to_numpy(dtype=float)
    dt = df["time_diff_s"].to_numpy(dtype=float)

    duration = float(df["time_s"].max() - df["time_s"].min()) if len(df) > 1 else 0.0
    distance = distance_traveled(df)

    return {
        "method": method,
        "segment": segment,
        "usable": True,
        "samples": int(len(df)),
        "duration_s": duration,
        "distance_m": distance,
        "rmse_2d_m": float(math.sqrt(np.mean(err ** 2))),
        "mae_2d_m": float(np.mean(err)),
        "median_2d_m": float(np.median(err)),
        "p95_2d_m": float(np.percentile(err, 95)),
        "max_2d_m": float(np.max(err)),
        "mean_confidence": float(np.mean(conf)),
        "min_confidence": float(np.min(conf)),
        "mean_fixposition_sigma_xy_m": float(np.nanmean(sigma)),
        "median_fixposition_sigma_xy_m": float(np.nanmedian(sigma)),
        "mean_time_diff_s": float(np.mean(dt)),
    }


def save_segment_csvs(method: str, open_df: pd.DataFrame, panel_df: pd.DataFrame, out_dir: Path):
    method_safe = (
        method.lower()
        .replace("-", "_")
        .replace(" ", "_")
        .replace("/", "_")
    )
    open_df.to_csv(out_dir / f"{method_safe}_open_air_samples.csv", index=False)
    panel_df.to_csv(out_dir / f"{method_safe}_under_panels_samples.csv", index=False)


def make_rmse_plot(summary: pd.DataFrame, out_dir: Path):
    usable = summary[summary["usable"] == True].copy()
    if usable.empty:
        return

    methods = list(usable["method"].drop_duplicates())
    segments = ["open_air", "under_panels"]

    x = np.arange(len(methods))
    width = 0.38

    plt.figure(figsize=(11, 5))

    for i, segment in enumerate(segments):
        values = []
        for method in methods:
            row = usable[(usable["method"] == method) & (usable["segment"] == segment)]
            if len(row) == 0:
                values.append(np.nan)
            else:
                values.append(float(row.iloc[0]["rmse_2d_m"]))

        offset = (-width / 2) if i == 0 else (width / 2)
        plt.bar(x + offset, values, width, label=segment.replace("_", " "))

    plt.xticks(x, methods, rotation=20, ha="right")
    plt.ylabel("2D RMSE [m]")
    plt.title("2D RMSE split by environment")
    plt.grid(axis="y")
    plt.legend()
    plt.tight_layout()
    plt.savefig(out_dir / "rmse_environment_split.png", dpi=200)
    plt.close()


def make_error_boxplot(all_data: dict, out_dir: Path):
    labels = []
    data = []

    for method, segments in all_data.items():
        for segment_name, df in segments.items():
            if len(df) == 0:
                continue
            labels.append(f"{method}\n{segment_name.replace('_', ' ')}")
            data.append(df["error_2d_m"].to_numpy(dtype=float))

    if not data:
        return

    plt.figure(figsize=(12, 6))
    plt.boxplot(data, labels=labels, showfliers=False)
    plt.ylabel("2D error [m]")
    plt.title("2D error distribution by method and environment")
    plt.xticks(rotation=25, ha="right")
    plt.grid(axis="y")
    plt.tight_layout()
    plt.savefig(out_dir / "error_distribution_environment_split.png", dpi=200)
    plt.close()


def make_sigma_plot(reference_df: pd.DataFrame, threshold: float, out_dir: Path):
    if reference_df is None or reference_df.empty:
        return

    plt.figure(figsize=(12, 5))
    plt.plot(reference_df["time_s"], reference_df["fixposition_sigma_xy_m"], label="Fixposition horizontal sigma")
    plt.axhline(threshold, linestyle="--", label=f"Split threshold = {threshold:.2f} m")
    plt.xlabel("Time [s]")
    plt.ylabel("Fixposition horizontal sigma [m]")
    plt.title("Environment split based on Fixposition uncertainty")
    plt.legend()
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(out_dir / "fixposition_sigma_environment_split.png", dpi=200)
    plt.close()


def write_markdown_report(summary: pd.DataFrame, threshold: float, out_dir: Path):
    path = out_dir / "environment_split_report.md"

    with open(path, "w") as f:
        f.write("# Environment split localization report\n\n")
        f.write(f"Split rule:\n\n")
        f.write(f"- Open air: `fixposition_sigma_xy_m < {threshold:.2f} m`\n")
        f.write(f"- Under panels: `fixposition_sigma_xy_m >= {threshold:.2f} m`\n\n")
        f.write(
            "The metrics are computed from the already matched and globally aligned CSV files. "
            "This preserves the same alignment for the whole route and avoids artificially improving "
            "each segment by re-aligning it independently.\n\n"
        )

        f.write("## Results\n\n")
        f.write("| Method | Segment | Samples | Duration [s] | Distance [m] | 2D RMSE [m] | MAE [m] | P95 [m] | Max [m] | Mean confidence | Mean sigma [m] |\n")
        f.write("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n")

        display = summary.copy()
        display = display[display["usable"] == True]
        display = display.sort_values(["segment", "rmse_2d_m"])

        for _, r in display.iterrows():
            f.write(
                f"| {r['method']} | {r['segment']} | "
                f"{int(r['samples'])} | "
                f"{float(r['duration_s']):.1f} | "
                f"{float(r['distance_m']):.1f} | "
                f"{float(r['rmse_2d_m']):.4f} | "
                f"{float(r['mae_2d_m']):.4f} | "
                f"{float(r['p95_2d_m']):.4f} | "
                f"{float(r['max_2d_m']):.4f} | "
                f"{float(r['mean_confidence']):.3f} | "
                f"{float(r['mean_fixposition_sigma_xy_m']):.3f} |\n"
            )

        f.write("\n## Generated plots\n\n")
        f.write("- `rmse_environment_split.png`\n")
        f.write("- `error_distribution_environment_split.png`\n")
        f.write("- `fixposition_sigma_environment_split.png`\n")
        f.write("\n## Generated CSV files\n\n")
        f.write("- `environment_split_summary.csv`\n")
        f.write("- Per-method `*_open_air_samples.csv`\n")
        f.write("- Per-method `*_under_panels_samples.csv`\n")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input-dir", required=True, help="Folder containing *_matched.csv files from rich analysis.")
    parser.add_argument("--out-dir", default=None, help="Output folder. Default: <input-dir>/environment_split")
    parser.add_argument("--sigma-threshold", type=float, default=0.30, help="Threshold in meters for under-panel split.")
    parser.add_argument("--min-samples", type=int, default=10)
    args = parser.parse_args()

    input_dir = Path(args.input_dir).expanduser().resolve()
    out_dir = Path(args.out_dir).expanduser().resolve() if args.out_dir else input_dir / "environment_split"
    out_dir.mkdir(parents=True, exist_ok=True)

    matched_files = sorted(input_dir.glob("*_matched.csv"))
    if not matched_files:
        raise FileNotFoundError(f"No *_matched.csv files found in {input_dir}")

    rows = []
    all_data = {}
    reference_for_sigma_plot = None

    for path in matched_files:
        method = method_name_from_file(path)
        df = pd.read_csv(path)

        if not REQUIRED_COLUMNS.issubset(df.columns):
            print(f"Skipping {path.name}: missing required columns.")
            continue

        # Keep a representative reference/sigma series for the split plot
        if reference_for_sigma_plot is None and len(df) > 0:
            reference_for_sigma_plot = df[["time_s", "fixposition_sigma_xy_m"]].copy()

        open_df = df[df["fixposition_sigma_xy_m"] < args.sigma_threshold].copy()
        panel_df = df[df["fixposition_sigma_xy_m"] >= args.sigma_threshold].copy()

        save_segment_csvs(method, open_df, panel_df, out_dir)

        all_data[method] = {
            "open_air": open_df,
            "under_panels": panel_df,
        }

        if len(open_df) >= args.min_samples:
            rows.append(summarize_segment(method, "open_air", open_df))
        else:
            rows.append(summarize_segment(method, "open_air", open_df))

        if len(panel_df) >= args.min_samples:
            rows.append(summarize_segment(method, "under_panels", panel_df))
        else:
            rows.append(summarize_segment(method, "under_panels", panel_df))

    summary = pd.DataFrame(rows)

    # Mark segments with too few samples as unusable
    if not summary.empty:
        summary.loc[summary["samples"] < args.min_samples, "usable"] = False

    summary.to_csv(out_dir / "environment_split_summary.csv", index=False)

    make_rmse_plot(summary, out_dir)
    make_error_boxplot(all_data, out_dir)
    make_sigma_plot(reference_for_sigma_plot, args.sigma_threshold, out_dir)
    write_markdown_report(summary, args.sigma_threshold, out_dir)

    print("\nEnvironment split finished.")
    print(f"Input:  {input_dir}")
    print(f"Output: {out_dir}")
    print("\nSummary:")
    usable = summary[summary["usable"] == True].copy()
    if usable.empty:
        print("No usable segment results.")
    else:
        usable = usable.sort_values(["segment", "rmse_2d_m"])
        print(usable[["method", "segment", "samples", "rmse_2d_m", "p95_2d_m", "mean_confidence", "mean_fixposition_sigma_xy_m"]].to_string(index=False))


if __name__ == "__main__":
    main()
