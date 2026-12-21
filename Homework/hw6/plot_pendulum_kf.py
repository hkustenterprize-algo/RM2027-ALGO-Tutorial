#!/usr/bin/env python3
"""Plot the pendulum KF estimate against the true state."""

import csv
import os
import sys

import numpy as np
import matplotlib

if not os.environ.get("DISPLAY"):
    matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    csv_path = sys.argv[1] if len(sys.argv) > 1 else "pendulum_kf_log.csv"
    data = {}
    with open(csv_path, newline="") as f:
        reader = csv.DictReader(f)
        for name in reader.fieldnames:
            data[name] = []
        for row in reader:
            for name in reader.fieldnames:
                data[name].append(float(row[name]))
    for name in data:
        data[name] = np.asarray(data[name])

    has_vertical_kf = "vertical_kf_angle" in data
    ekf_label = "EKF estimate" if has_vertical_kf else "KF estimate"
    impulse_time = None
    if "impulse" in data:
        impulse_mask = (data["step"] == 25) & (data["impulse"] > 0.5)
        if np.any(impulse_mask):
            impulse_time = data["time"][impulse_mask][0]
    fig, axes = plt.subplots(2, 1, figsize=(9, 7), sharex=True)

    axes[0].plot(data["time"], data["true_angle"], "k--", label="true angle")
    axes[0].scatter(data["time"], data["observed_angle"], s=14, alpha=0.45,
                    label="observed angle")
    axes[0].plot(data["time"], data["estimated_angle"], lw=2,
                 label=ekf_label)
    if has_vertical_kf:
        axes[0].plot(data["time"], data["vertical_kf_angle"], lw=1.6,
                     label="vertical-linearized KF")
    if impulse_time is not None:
        axes[0].axvline(impulse_time, color="gray", ls=":", lw=1.2,
                        label="velocity impulse")
    axes[0].set_ylabel("Angle (rad)")
    axes[0].set_title("Pendulum: KF estimate vs true state")
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(data["time"], data["true_omega"], "k--",
                 label="true angular velocity")
    axes[1].plot(data["time"], data["estimated_omega"], lw=2,
                 label=ekf_label)
    if has_vertical_kf:
        axes[1].plot(data["time"], data["vertical_kf_omega"], lw=1.6,
                     label="vertical-linearized KF")
    if impulse_time is not None:
        axes[1].axvline(impulse_time, color="gray", ls=":", lw=1.2)
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("Angular velocity (rad/s)")
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)

    plt.tight_layout()
    out_path = os.path.join(
        os.path.dirname(csv_path) or ".", "pendulum_kf_result.png"
    )
    plt.savefig(out_path, dpi=150)
    print(f"Saved plot -> {out_path}")
    if os.environ.get("DISPLAY") and matplotlib.get_backend().lower() != "agg":
        plt.show()


if __name__ == "__main__":
    main()
