#!/usr/bin/env python3
"""Plot target and ICP-aligned point clouds from icp_results.csv."""

import csv
import os
import sys

import numpy as np
import matplotlib

if not os.environ.get("DISPLAY"):
    matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    csv_path = sys.argv[1] if len(sys.argv) > 1 else "icp_results.csv"
    clouds = {}
    with open(csv_path, newline="") as f:
        for row in csv.DictReader(f):
            case = int(row["case"])
            name = row["cloud"]
            clouds.setdefault(case, {}).setdefault(name, []).append(
                [float(row["x"]), float(row["y"]), float(row["z"])]
            )

    cases = sorted(clouds)
    fig = plt.figure(figsize=(6 * len(cases), 6))
    for i, case in enumerate(cases, start=1):
        ax = fig.add_subplot(1, len(cases), i, projection="3d")
        target = np.asarray(clouds[case]["target"])
        aligned = np.asarray(clouds[case]["aligned"])
        ax.scatter(target[:, 0], target[:, 1], target[:, 2], s=3, alpha=0.45,
                   label="target")
        ax.scatter(aligned[:, 0], aligned[:, 1], aligned[:, 2], s=3, alpha=0.45,
                   label="ICP result")
        ax.set_title(f"Case {case}")
        ax.set_xlabel("x")
        ax.set_ylabel("y")
        ax.set_zlabel("z")
        ax.set_box_aspect((1, 1, 1))
        ax.legend(loc="upper right")

    plt.tight_layout()
    out_path = os.path.join(os.path.dirname(csv_path) or ".", "icp_result.png")
    plt.savefig(out_path, dpi=150)
    print(f"Saved plot -> {out_path}")
    if os.environ.get("DISPLAY") and matplotlib.get_backend().lower() != "agg":
        plt.show()


if __name__ == "__main__":
    main()
