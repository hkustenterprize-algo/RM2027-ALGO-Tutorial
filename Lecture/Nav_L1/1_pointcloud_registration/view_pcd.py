#!/usr/bin/env python3
"""轻量点云配准可视化脚本（仅依赖 numpy + matplotlib，支持 ASCII / Binary .pcd）。

支持点击左侧复选框，随时勾选/取消显示任意点云层（同时控制 2D 俯视图与 3D 视图）。

默认用法（跑完任意配准 demo 后直接执行）：
    python3 view_pcd.py
自定义文件：
    python3 view_pcd.py target.pcd source.pcd /tmp/aligned.pcd
"""

import sys
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import CheckButtons


def load_pcd_xyz(path: str) -> np.ndarray:
    """读取只含 x y z 的 .pcd 文件（兼容 ascii 和 binary 两种格式）。"""
    with open(path, "rb") as f:
        data_type, num_points = "ascii", 0
        while True:
            line = f.readline().decode("utf-8", errors="ignore").strip()
            if line.startswith("POINTS"):
                num_points = int(line.split()[1])
            elif line.startswith("DATA"):
                data_type = line.split()[1]
                break
        if data_type == "ascii":
            return np.loadtxt(f, dtype=np.float32, usecols=(0, 1, 2))
        return np.frombuffer(f.read(num_points * 12), dtype=np.float32).reshape(-1, 3)


def main():
    # 默认展示：目标点云（灰）、配准前源点云（红）、配准后结果（绿）
    if len(sys.argv) == 1:
        items = [
            ("../data/target.pcd", "target (map)", "#555555", 10, 0.55),
            ("../data/source.pcd", "source (before)", "#e74c3c", 5, 0.45),
            ("/tmp/aligned.pcd",   "aligned (after)", "#2ecc71", 6, 0.85),
        ]
    else:
        palette = ["#555555", "#e74c3c", "#2ecc71", "#3498db"]
        items = [(p, p, palette[i % len(palette)], 6, 0.7) for i, p in enumerate(sys.argv[1:])]

    fig = plt.figure(figsize=(13.5, 5.5))
    # 预留左侧区域放置复选框
    fig.subplots_adjust(left=0.22, right=0.98, top=0.90, bottom=0.12, wspace=0.18)
    ax2d = fig.add_subplot(1, 2, 1)
    ax3d = fig.add_subplot(1, 2, 2, projection="3d")

    labels, colors, artists = [], [], {}
    for path, label, color, size, alpha in items:
        pts = load_pcd_xyz(path)
        full_label = f"{label}\n({len(pts)} pts)"
        sc2d = ax2d.scatter(pts[:, 0], pts[:, 1], s=size, c=color, alpha=alpha, label=label)
        sc3d = ax3d.scatter(pts[:, 0], pts[:, 1], pts[:, 2], s=size, c=color, alpha=alpha)
        labels.append(full_label)
        colors.append(color)
        artists[full_label] = (sc2d, sc3d)

    ax2d.set_title("Top-Down View (XY)")
    ax2d.set_xlabel("X [m]")
    ax2d.set_ylabel("Y [m]")
    ax2d.set_aspect("equal", adjustable="box")
    ax2d.grid(True, linestyle="--", alpha=0.3)

    ax3d.set_title("3D View (drag to rotate)")
    ax3d.set_xlabel("X [m]")
    ax3d.set_ylabel("Y [m]")
    ax3d.set_zlabel("Z [m]")

    # 左侧交互复选框：点击任意一项即可切换对应点云在 2D/3D 中的可见性
    ax_chk = fig.add_axes([0.015, 0.35, 0.16, 0.32])
    ax_chk.set_title("Toggle Clouds", fontsize=10, pad=6)
    check = CheckButtons(ax_chk, labels, [True] * len(labels))
    for text, color in zip(check.labels, colors):
        text.set_color(color)
        text.set_fontweight("bold")
        text.set_fontsize(9)

    def on_toggle(clicked_label):
        sc2d, sc3d = artists[clicked_label]
        visible = not sc2d.get_visible()
        sc2d.set_visible(visible)
        sc3d.set_visible(visible)
        fig.canvas.draw_idle()

    check.on_clicked(on_toggle)
    plt.show()


if __name__ == "__main__":
    main()
