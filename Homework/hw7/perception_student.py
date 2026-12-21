"""实验一（学生版）：单扇区坡面拟合与一维障碍膨胀。

先补全 fit_ground() 和 inflate()，再运行本文件观察结果和图示。
思路见 tutorial_notes_v3.md 的 7.1.1、7.1.2 和动手实验一；
参考实现见 Lecture/Lecture7_nav/experiments/perception_solution.py。
"""
import argparse

import matplotlib.pyplot as plt
import numpy as np
from scipy.ndimage import distance_transform_edt


# 前沿位置、横向中心、纵深、宽度、高度（米）
BOXES = [(2.1, -0.19, 0.38, 0.42, 0.12), (5.6, 0.38, 0.4, 0.65, 0.48)]


def simulate_cloud():
    rng = np.random.default_rng(7)
    floor = rng.uniform(0, 8, 480)
    angles = np.random.default_rng(9)
    angle = angles.uniform(-np.pi / 12, np.pi / 12, floor.size)
    # 保持地面点的径向距离，把落在箱底的点移到箱旁。
    for front, center, depth, width, _ in BOXES:
        inside = ((floor * np.cos(angle) >= front) &
                  (floor * np.cos(angle) <= front + depth) &
                  (np.abs(floor * np.sin(angle) - center) <= width / 2))
        angle[inside] = -np.sign(center) * angles.uniform(0.09, 0.24, inside.sum())

    xs = [floor * np.cos(angle)]
    ys = [floor * np.sin(angle)]
    offsets = [np.zeros_like(floor)]
    for front, center, depth, width, height in BOXES:
        xs.extend([np.full(40, front), rng.uniform(front, front + depth, 60)])
        ys.append(angles.uniform(center - width / 2, center + width / 2, 100))
        offsets.extend([rng.uniform(0, height, 40), np.full(60, height)])

    x, y = np.concatenate(xs), np.concatenate(ys)
    distance = np.hypot(x, y)
    offset = np.concatenate(offsets)
    height = 0.19 * np.clip(distance - 2.5, 0, 2.5) + offset + rng.normal(0, 0.007 + 0.001 * distance)
    return x, y, height, offset > 0


def simulate_scan():
    x, y, height, obstacle = simulate_cloud()
    distance = np.hypot(x, y)
    order = np.argsort(distance)
    return distance[order], height[order], obstacle[order]


def inflate(hits, radius):
    """把命中点投到 5 厘米栅格，并沿距离轴做一维膨胀。

    返回 (grid_x, cost)：
    - grid_x：160 个栅格中心到雷达的水平距离；
    - cost：障碍所在格取 1，空格按到最近障碍的距离线性衰减到 radius 处的 0，
      没有障碍时全为 0。
    """
    # TODO:
    # 1. 将 hits 按 0.05 米分辨率投入 160 格布尔栅格；
    # 2. 计算每个空格到最近障碍格的距离；
    # 3. 用 max(0, 1 - clearance / radius) 得到通行代价；
    # 4. 返回栅格中心坐标和各格代价。
    raise NotImplementedError("请实现 inflate() 的栅格投影与一维膨胀")


def fit_ground(distance, height):
    """从每个 0.5 米距离箱的最低回波中拟合单段坡面。

    返回 (ground, groups, segment)：
    - ground：按每个点的距离预测的地面高度；
    - groups：每段地面线所用低点的索引列表；
    - segment：每个点所属的段编号。
    """
    # TODO:
    # 1. 按 np.floor(distance / 0.5) 分箱，每箱取高度最低的回波索引；
    # 2. 逐点延长当前线段：已有至少两个点时做一次多项式拟合，
    #    若新低点与预测高度相差超过 5 厘米就另起一段；
    # 3. 用相邻两段首尾低点的距离中点作为分段边界，得到 segment；
    # 4. 每段用该段低点拟合直线（单点段用常数），计算所有点的 ground。
    raise NotImplementedError("请实现 fit_ground() 的坡面拟合与分段")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--threshold", type=float, default=0.06, help="地面高度容差（米）")
    parser.add_argument("--radius", type=float, default=0.5, help="膨胀半径（米）")
    args = parser.parse_args()
    if not (0 < args.threshold < np.inf and 0 < args.radius < np.inf):
        parser.error("容差和半径必须为有限正数")

    distance, height, obstacle = simulate_scan()
    ground, _, segment = fit_ground(distance, height)
    detected = np.abs(height - ground) > args.threshold
    grid_x, cost = inflate(distance[detected], args.radius)
    print("误报点", np.sum(detected & ~obstacle), "漏检点", np.sum(~detected & obstacle),
          "正代价格数", np.count_nonzero(cost))

    fig, (scan, grid) = plt.subplots(2, 1, sharex=True, layout="constrained")
    scan.scatter(distance, height, c=np.where(detected, "tab:orange", "tab:blue"), s=12)
    for i in np.unique(segment):
        mask = segment == i
        scan.plot(distance[mask], ground[mask], label=f"Ground segment {i+1}")
    scan.set(ylabel="Height (m)", title="Orange = detected obstacle")
    scan.legend()
    grid.fill_between(grid_x, cost, step="mid", alpha=0.6)
    grid.set(xlabel="Distance (m)", ylabel="Relative cost", ylim=(0, 1.05))
    plt.show()


if __name__ == "__main__":
    main()
