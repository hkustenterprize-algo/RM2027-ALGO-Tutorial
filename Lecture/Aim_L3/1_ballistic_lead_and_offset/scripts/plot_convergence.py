#!/usr/bin/env python3
"""Plot outer-loop 3D miss error convergence for Aim_L3 Demo 1."""
import csv
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

os.makedirs("output", exist_ok=True)

iters, miss_mm = [], []
with open("output/convergence.csv") as f:
    for row in csv.DictReader(f):
        iters.append(int(row["iter"]))
        miss_mm.append(max(float(row["miss_mm"]), 1e-3))

fig, ax = plt.subplots(figsize=(7.6, 4.3), dpi=180)
ax.semilogy(iters, miss_mm, "-o", color="#2563EB", linewidth=2.5, markersize=8,
            markerfacecolor="#FFFFFF", markeredgewidth=2.2, zorder=4, label="True 3D Miss Error (mm)")
ax.axhline(5.0, color="#059669", linestyle="--", linewidth=1.5, zorder=2, label="Pass Threshold (5.0 mm)")

for x, y in zip(iters, miss_mm):
    lbl = f"{y:.1f} mm" if y >= 1.0 else (f"{y:.2f} mm" if y >= 0.01 else "< 0.01 mm")
    offset_y = 1.45 if x == 0 else (1.55 if x < len(iters) - 1 else 1.75)
    ax.text(x, y * offset_y, lbl, ha="center", va="bottom", fontsize=9.5,
            fontweight="bold", color="#0F172A")

ax.set_title("Outer Fixed-Point Iteration: 3D Miss Error Convergence", fontsize=12.5, fontweight="bold", pad=10)
ax.set_xlabel("Outer Iteration k  (0 = Initial Coaxial Guess)", fontsize=10.5)
ax.set_ylabel("True 3D Miss Error (mm, log scale)", fontsize=10.5)
ax.set_xticks(iters)
ax.set_ylim(3e-4, max(miss_mm) * 4.5)
ax.grid(True, which="both", linestyle="--", alpha=0.35)
ax.spines["top"].set_visible(False)
ax.spines["right"].set_visible(False)
ax.legend(loc="upper right", fontsize=9.5)

plt.tight_layout()
plt.savefig("output/ballistic_compare.png", dpi=180)
print("Saved output/ballistic_compare.png")
