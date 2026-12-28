#!/usr/bin/env python3
import csv
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

def load_csv(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: [float(r[k]) for r in rows] for k in rows[0]}

# 1. Plot Part 1 EKF
if os.path.exists("output/ekf.csv"):
    d = load_csv("output/ekf.csv")
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.6), dpi=160)
    ax1.plot(d["true_x"], d["true_y"], "k--", lw=2.0, label="True Path")
    ax1.scatter(d["gps_x"], d["gps_y"], s=18, color="#EF4444", alpha=0.55, label="Noisy GPS")
    ax1.plot(d["est_x"], d["est_y"], color="#059669", lw=2.4, label="EKF Estimate")
    ax1.set_title("Part 1: 11M Minibus Turning EKF (XY Trajectory)")
    ax1.set_xlabel("x (m)")
    ax1.set_ylabel("y (m)")
    ax1.axis("equal")
    ax1.grid(True, ls=":", alpha=0.5)
    ax1.legend()

    ax2.plot(d["t"], d["true_theta"], "k--", lw=2.0, label="True Heading (rad)")
    ax2.plot(d["t"], d["est_theta"], color="#2563EB", lw=2.2, label="EKF Heading (rad)")
    ax2.set_title("Heading Angle Estimation (Unobserved Directly!)")
    ax2.set_xlabel("t (s)")
    ax2.set_ylabel("theta (rad)")
    ax2.grid(True, ls=":", alpha=0.5)
    ax2.legend()

    plt.tight_layout()
    plt.savefig("output/t4_ekf_result.png", dpi=160)
    print("Saved output/t4_ekf_result.png")

# 2. Plot Part 2 MPC (supports single or multi-tag comparison)
tags = [
    ("tuned",      "Tuned (PASS)",                              "#059669", "-"),
    ("default",    "Default",                                   "#059669", "-"),
    ("short_N",    "Short Horizon (Small N -> Late Brake)",     "#DC2626", "--"),
    ("large_r",    "Large Control Weight (Large r -> Gentle)",  "#2563EB", "-."),
    ("early_stop", "Over-damped (Small q_pos / Large q_vel)",   "#D97706", ":"),
]
avail = [(t, lbl, c, ls) for (t, lbl, c, ls) in tags if os.path.exists(f"output/mpc_{t}.csv")]
if avail:
    fig, axes = plt.subplots(3, 1, figsize=(9.8, 8.0), sharex=True, dpi=160)
    for idx, (t, lbl, c, ls) in enumerate(avail):
        d = load_csv(f"output/mpc_{t}.csv")
        if idx == 0:
            axes[0].plot(d["t"], d["p_ref"], color="#94A3B8", ls=":", lw=1.6, label="Reference (Cruise -> Stop at 10 m)")
            axes[0].axhline(10.0, color="#64748B", ls="--", lw=1.0, alpha=0.6)
            axes[2].axhline(3.0, color="#94A3B8", ls=":", lw=1.2, label="Accel Limit (+/- 3 m/s^2)")
            axes[2].axhline(-3.0, color="#94A3B8", ls=":", lw=1.2)
        axes[0].plot(d["t"], d["p"], color=c, ls=ls, lw=2.3, label=lbl)
        axes[1].plot(d["t"], d["v"], color=c, ls=ls, lw=2.3, label=lbl)
        axes[2].plot(d["t"], d["a"], color=c, ls=ls, lw=2.3, label=lbl)

    axes[0].set_ylabel("Position p (m)")
    axes[0].set_title("Part 2: 1D Car Constrained MPC Tuning Comparison (Target: 10 m)")
    axes[0].grid(True, ls=":", alpha=0.5)
    axes[0].legend(loc="lower right", fontsize=8.8)

    axes[1].set_ylabel("Velocity v (m/s)")
    axes[1].grid(True, ls=":", alpha=0.5)

    axes[2].set_ylabel("Accel u=a (m/s^2)")
    axes[2].set_xlabel("Time t (s)")
    axes[2].grid(True, ls=":", alpha=0.5)
    axes[2].legend(loc="lower right", fontsize=8.8)

    plt.tight_layout()
    plt.savefig("output/t4_mpc_result.png", dpi=160)
    print("Saved output/t4_mpc_result.png")
