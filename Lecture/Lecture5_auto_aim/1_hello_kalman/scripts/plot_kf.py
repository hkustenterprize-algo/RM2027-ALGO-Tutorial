#!/usr/bin/env python3
"""Plot 6D Constant-Velocity Kalman Filter results from output/kf_log.csv."""
import csv
import os
import sys
import numpy as np
import matplotlib

if not os.environ.get("DISPLAY"):
    matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    csv_path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.path.dirname(__file__), "..", "output", "kf_log.csv"
    )
    out_img = os.path.join(os.path.dirname(csv_path), "kf_result.png")

    data = {}
    with open(csv_path, "r") as f:
        reader = csv.DictReader(f)
        for col in reader.fieldnames:
            data[col] = []
        for row in reader:
            for col in reader.fieldnames:
                data[col].append(float(row[col]))
    for k in data:
        data[k] = np.array(data[k])

    t = data["t"]
    valid = data["meas_valid"] > 0.5

    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)

    # 1. Position X
    ax = axes[0]
    ax.axvspan(4.4, 4.75, color="gray", alpha=0.2, label="Occluded (predict only)")
    ax.scatter(t[valid], data["meas_x"][valid], s=8, alpha=0.45, color="#ff7f0e", label="Noisy PnP Meas x")
    ax.plot(t, data["true_x"], "k--", lw=1.6, label="Ground Truth x")
    ax.plot(t, data["est_x"], color="#1f77b4", lw=2.0, label="KF Estimate x")
    ax.set_ylabel("X (m)")
    ax.set_title("6D Constant-Velocity Kalman Filter (Armor Tracking)")
    ax.legend(loc="upper left", ncol=2, fontsize=9)
    ax.grid(True, alpha=0.3)

    # 2. Velocity Vx
    ax = axes[1]
    ax.axvspan(4.4, 4.75, color="gray", alpha=0.2)
    ax.plot(t[valid], np.clip(data["raw_vx"][valid], -6, 6), color="#ff7f0e", alpha=0.35, lw=0.9, label="Raw Diff vx (clipped)")
    ax.plot(t, data["true_vx"], "k--", lw=1.6, label="Ground Truth vx")
    ax.plot(t, data["est_vx"], color="#2ca02c", lw=2.0, label="KF Estimate vx")
    ax.set_ylabel("Vx (m/s)")
    ax.legend(loc="upper right", fontsize=9)
    ax.grid(True, alpha=0.3)

    # 3. NIS
    ax = axes[2]
    ax.axvspan(4.4, 4.75, color="gray", alpha=0.2)
    ax.plot(t[valid], data["nis"][valid], color="#9467bd", lw=1.2, label="NIS = y^T S^-1 y")
    ax.axhline(7.815, color="r", linestyle="--", lw=1.2, label="chi2(dof=3, 95%) = 7.81")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("NIS")
    ax.set_ylim(0, min(25, max(12, np.percentile(data["nis"][valid], 98) * 1.2)))
    ax.legend(loc="upper right", fontsize=9)
    ax.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig(out_img, dpi=150)
    print(f"Saved plot -> {out_img}")
    if os.environ.get("DISPLAY"):
        plt.show()


if __name__ == "__main__":
    main()
