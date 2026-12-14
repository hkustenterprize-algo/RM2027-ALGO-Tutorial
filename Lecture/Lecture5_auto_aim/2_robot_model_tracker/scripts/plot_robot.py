#!/usr/bin/env python3
"""Plot 13D RobotModel EKF tracking results from output/robot_log.csv."""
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
        os.path.dirname(__file__), "..", "output", "robot_log.csv"
    )
    out_img = os.path.join(os.path.dirname(csv_path), "robot_result.png")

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
    fig, axes = plt.subplots(2, 2, figsize=(11, 8))

    # 1. Top-down XY trajectory
    ax = axes[0, 0]
    ax.scatter(data["obs0_x"], data["obs0_y"], s=6, alpha=0.35, color="#ff7f0e", label="Visible Armor Obs")
    ax.plot(data["true_cx"], data["true_cy"], "k--", lw=1.6, label="True Center")
    ax.plot(data["est_cx"], data["est_cy"], color="#1f77b4", lw=2.0, label="EKF Est Center")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_title("Top-Down Trajectory (gimbal_odom)")
    ax.axis("equal")
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)

    # 2. Angular velocity vyaw
    ax = axes[0, 1]
    ax.plot(t, data["true_vyaw"], "k--", lw=1.6, label="True vyaw (4.0 rad/s)")
    ax.plot(t, data["est_vyaw"], color="#2ca02c", lw=2.0, label="EKF Est vyaw")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("vyaw (rad/s)")
    ax.set_title("Spin Angular Velocity Convergence")
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)

    # 3. Radii r1 & r2
    ax = axes[1, 0]
    ax.plot(t, data["true_r1"], "k--", lw=1.4, label="True r1 (0.26 m)")
    ax.plot(t, data["true_r2"], "k:", lw=1.4, label="True r2 (0.20 m)")
    ax.plot(t, data["est_r1"], color="#d62728", lw=1.8, label="EKF Est r1")
    ax.plot(t, data["est_r2"], color="#1f77b4", lw=1.8, label="EKF Est r2")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Radius (m)")
    ax.set_title("Dual-Radius Estimation (r1 vs r2)")
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)

    # 4. Matched Armor ID & obs count
    ax = axes[1, 1]
    ax.step(t, data["matched_id"], where="post", color="#9467bd", lw=1.5, label="Matched Armor ID (0~3)")
    ax.fill_between(t, 0, data["obs_cnt"], step="post", alpha=0.2, color="#17becf", label="Visible Armor Count (1 or 2)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("ID / Count")
    ax.set_yticks([0, 1, 2, 3])
    ax.set_title("Armor Switching & Single/Double Observations")
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig(out_img, dpi=150)
    print(f"Saved plot -> {out_img}")
    if os.environ.get("DISPLAY"):
        plt.show()


if __name__ == "__main__":
    main()
