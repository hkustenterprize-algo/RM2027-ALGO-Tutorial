#!/usr/bin/env python3
"""Plot PID vs Symmetric-Window MPC & 3-Gate Fire Control from Aim_L3 Demo 2."""
import csv
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

os.makedirs("output", exist_ok=True)

ts, ref_y, pid_y, mpc_p, mpc_a, mpc_acc, mpc_f, pid_f = [], [], [], [], [], [], [], []
with open("output/mpc_fire_log.csv") as f:
    for row in csv.DictReader(f):
        ts.append(float(row["t"]))
        ref_y.append(float(row["ref_yaw_deg"]))
        pid_y.append(float(row["pid_yaw_deg"]))
        mpc_p.append(float(row["mpc_plan_deg"]))
        mpc_a.append(float(row["mpc_actual_deg"]))
        mpc_acc.append(float(row["mpc_acc"]))
        mpc_f.append(int(row["mpc_fire"]))
        pid_f.append(int(row["pid_fire"]))

fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.5, 6.2), sharex=True, dpi=150)

ax1.plot(ts, ref_y, color="#94A3B8", linestyle="--", linewidth=1.5, label="Ideal Sawtooth Ref")
ax1.plot(ts, pid_y, color="#DC2626", linewidth=1.4, alpha=0.85, label="Step PID Gimbal")
ax1.plot(ts, mpc_a, color="#059669", linewidth=2.2, label="Symmetric-Window MPC Gimbal")

fire_t = [t for t, f in zip(ts, mpc_f) if f == 1]
fire_y = [y for y, f in zip(mpc_a, mpc_f) if f == 1]
ax1.scatter(fire_t, fire_y, color="#F59E0B", edgecolor="#92400E", s=38, zorder=5, label="MPC 3-Gate Fire")

ax1.set_title("Spinning Target Armor-Switch Tracking: Step PID vs Symmetric MPC + Fire Gate", fontweight="bold")
ax1.set_ylabel("Gimbal Yaw (deg)")
ax1.grid(True, linestyle="--", alpha=0.35)
ax1.legend(loc="upper right", ncol=2, fontsize=9)

ax2.plot(ts, mpc_acc, color="#2563EB", linewidth=1.8, label="MPC Feedforward Acc (rad/s^2)")
ax2.axhline(35.0, color="#DC2626", linestyle=":", linewidth=1.3, label="Hard Bound (±35 rad/s^2)")
ax2.axhline(-35.0, color="#DC2626", linestyle=":", linewidth=1.3)
ax2.set_xlabel("Time (s)")
ax2.set_ylabel("Angular Acc (rad/s^2)")
ax2.grid(True, linestyle="--", alpha=0.35)
ax2.legend(loc="upper right", fontsize=9)

plt.tight_layout()
plt.savefig("output/mpc_fire_result.png", dpi=150)
print("Saved output/mpc_fire_result.png")
