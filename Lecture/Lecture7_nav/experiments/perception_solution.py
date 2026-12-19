"""实验一：单扇区坡面拟合与一维障碍膨胀。"""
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
    # 将不等间距回波投到 5 厘米的等距栅格，避免把回波序号当作距离。
    occupied = np.zeros(160, dtype=bool)
    occupied[np.floor(hits / 0.05).astype(int)] = True
    cost = np.zeros(occupied.size)
    if occupied.any():
        clearance = distance_transform_edt(~occupied, sampling=0.05)
        cost = np.maximum(0, 1 - clearance / radius)
    return (np.arange(occupied.size) + 0.5) * 0.05, cost


def fit_ground(distance, height):
    # 每半米选一个最低回波，拟合单段坡面。
    bins = np.floor(distance / 0.5)
    lowest = []
    for index in np.unique(bins):
        members = np.flatnonzero(bins == index)
        lowest.append(members[np.argmin(height[members])])
    # 逐步延长当前线段。新低点偏离预测地面超过 5 厘米时另起一段。
    groups = [[]]
    for point in lowest:
        current = groups[-1]
        if len(current) >= 2:
            line = np.polyfit(distance[current], height[current], 1)
            if abs(np.polyval(line, distance[point]) - height[point]) > 0.05:
                groups.append([])
        groups[-1].append(point)

    breaks = [(distance[a[-1]] + distance[b[0]]) / 2 for a, b in zip(groups, groups[1:])]
    segment = np.searchsorted(breaks, distance)
    ground = np.empty_like(height)
    for i, group in enumerate(groups):
        mask = segment == i
        line = np.polyfit(distance[group], height[group], min(1, len(group) - 1))
        ground[mask] = np.polyval(line, distance[mask])
    return ground, groups, segment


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
