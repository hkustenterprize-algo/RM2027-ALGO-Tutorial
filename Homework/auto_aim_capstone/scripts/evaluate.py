#!/usr/bin/env python3
"""
RM2027 Auto-Aim Capstone — Evaluation & Visualization Script
Reads output/eval_report.json and output/sim_log_*.csv, generates output/eval_summary.png.
"""

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_csv(path: Path):
    data = {}
    with path.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            for k, v in row.items():
                data.setdefault(k, []).append(float(v))
    return {k: np.array(v) for k, v in data.items()}


def main():
    parser = argparse.ArgumentParser(description="Plot RM2027 Auto-Aim Capstone evaluation summary")
    parser.add_argument("--output-dir", default="output", help="Directory containing eval_report.json and sim_log_*.csv")
    args = parser.parse_args()

    out_dir = Path(args.output_dir)
    report_path = out_dir / "eval_report.json"
    if not report_path.exists():
        raise FileNotFoundError(f"Missing {report_path}. Run ./build/auto_aim_sim first.")

    report = json.loads(report_path.read_text(encoding="utf-8"))
    scenarios = report["scenarios"]

    # Create a 2x2 diagnostic figure
    fig, axes = plt.subplots(2, 2, figsize=(14, 9), dpi=130)
    fig.suptitle(
        f"RM2027 Auto-Aim Capstone Evaluation Summary  |  Mode: {report['mode']}  |  Total Score: {report['total_score']:.2f}/100",
        fontsize=13,
        fontweight="bold",
    )

    # Panel 1: Per-scenario score & hit rate bar chart
    ax = axes[0, 0]
    names = [s["name"] for s in scenarios]
    scores = [s["score"] for s in scenarios]
    hit_rates = [s["hit_rate"] * 100.0 for s in scenarios]
    x = np.arange(len(names))
    w = 0.36
    b1 = ax.bar(x - w / 2, scores, w, label="Score (0-100)", color="#2b7bba")
    b2 = ax.bar(x + w / 2, hit_rates, w, label="Hit Rate (%)", color="#2ca02c")
    ax.set_xticks(x)
    ax.set_xticklabels(names)
    ax.set_ylim(0, 112)
    ax.set_ylabel("Value")
    ax.set_title("Per-Scenario Score & Hit Rate")
    ax.grid(axis="y", linestyle="--", alpha=0.4)
    ax.legend()
    for bars in (b1, b2):
        for bar in bars:
            h = bar.get_height()
            ax.annotate(f"{h:.1f}", (bar.get_x() + bar.get_width() / 2, h),
                        ha="center", va="bottom", fontsize=8)

    # Pick the richest available scenario log for time-series diagnostics
    preferred = ["spin_fast_move", "composite", "spin_slow", "patrol"]
    chosen_name = None
    for cand in preferred:
        if (out_dir / f"sim_log_{cand}.csv").exists():
            chosen_name = cand
            break

    if chosen_name is not None:
        log = load_csv(out_dir / f"sim_log_{chosen_name}.csv")
        t = log["t"]
        valid = log["est_valid"] > 0.5

        # Panel 2: EKF vs GT center position (cx, cy)
        ax = axes[0, 1]
        ax.plot(t, log["gt_cx"], label="GT cx", color="#1f77b4", linewidth=1.6)
        ax.plot(t[valid], log["est_cx"][valid], "--", label="EKF cx", color="#ff7f0e", linewidth=1.3)
        ax.plot(t, log["gt_cy"], label="GT cy", color="#2ca02c", linewidth=1.6)
        ax.plot(t[valid], log["est_cy"][valid], "--", label="EKF cy", color="#d62728", linewidth=1.3)
        ax.set_title(f"Whole-Vehicle Center Tracking ({chosen_name})")
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("Position (m)")
        ax.grid(True, linestyle="--", alpha=0.4)
        ax.legend(ncol=2, fontsize=8)

        # Panel 3: EKF vs GT spin velocity (vyaw)
        ax = axes[1, 0]
        ax.plot(t, log["gt_vyaw"], label="GT vyaw", color="#1f77b4", linewidth=1.8)
        ax.plot(t[valid], log["est_vyaw"][valid], label="EKF vyaw", color="#d62728", linewidth=1.3, alpha=0.9)
        ax.set_title(f"Spin Angular Velocity Estimation ({chosen_name})")
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("vyaw (rad/s)")
        ax.grid(True, linestyle="--", alpha=0.4)
        ax.legend(fontsize=9)

        # Panel 4: Gimbal Yaw Tracking + Cumulative Shots/Hits
        ax = axes[1, 1]
        ax.plot(t, np.degrees(log["cmd_yaw"]), label="Cmd Yaw (deg)", color="#9467bd", linewidth=1.4)
        ax.plot(t, np.degrees(log["gimbal_yaw"]), "--", label="Gimbal Yaw (deg)", color="#17becf", linewidth=1.4)
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("Yaw (deg)")
        ax.grid(True, linestyle="--", alpha=0.4)
        ax2 = ax.twinx()
        ax2.plot(t, log["shots"], ":", label="Shots", color="#7f7f7f", linewidth=1.2)
        ax2.plot(t, log["hits"], "-", label="Hits", color="#2ca02c", linewidth=1.6)
        ax2.set_ylabel("Cumulative Count")
        ax.set_title(f"Gimbal Tracking & Combat Hits ({chosen_name})")
        lines1, labels1 = ax.get_legend_handles_labels()
        lines2, labels2 = ax2.get_legend_handles_labels()
        ax.legend(lines1 + lines2, labels1 + labels2, loc="upper left", fontsize=8)

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    fig_path = out_dir / "eval_summary.png"
    plt.savefig(fig_path)
    plt.close(fig)
    print(f"[evaluate.py] Saved diagnostic plot to: {fig_path}")


if __name__ == "__main__":
    main()
