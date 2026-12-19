"""实验二：在同一张四邻域地图上比较 Dijkstra 和 A*。"""
import argparse
import heapq

import matplotlib.pyplot as plt
import numpy as np


def search(cost, start, goal, use_astar):
    def estimate(cell):
        if not use_astar:
            return 0
        return abs(cell[0] - goal[0]) + abs(cell[1] - goal[1])

    queue = [(estimate(start), 0, start)]
    best = {start: 0}
    parent = {}
    expanded = []
    while queue:
        _, distance, cell = heapq.heappop(queue)
        if distance != best[cell]:
            continue
        expanded.append(cell)
        if cell == goal:
            path = [goal]
            while path[-1] != start:
                path.append(parent[path[-1]])
            return path[::-1], distance, expanded

        x, y = cell
        for nx, ny in [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]:
            if not (0 <= nx < cost.shape[1] and 0 <= ny < cost.shape[0]):
                continue
            neighbor = (nx, ny)
            candidate = distance + cost[ny, nx]
            if candidate < best.get(neighbor, np.inf):
                best[neighbor] = candidate
                parent[neighbor] = cell
                heapq.heappush(queue, (candidate + estimate(neighbor), candidate, neighbor))
    raise ValueError("终点不可达")


def corridor_map(penalty):
    cost = np.ones((23, 35))
    cost[4:, 15:20] = np.inf
    cost[15, 15:20] = 1 + penalty
    start, goal = (3, 12), (31, 12)
    return cost, start, goal


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--penalty", type=int, default=2, help="窄门每格附加代价")
    args = parser.parse_args()
    if args.penalty < 0:
        parser.error("附加代价必须非负")
    cost, start, goal = corridor_map(args.penalty)
    _, axes = plt.subplots(2, 1, figsize=(8, 8), layout="constrained")
    for ax, name in zip(axes, ["Dijkstra", "A*"]):
        path, total, expanded = search(cost, start, goal, name == "A*")
        print(name, "步数", len(path) - 1, "总代价", total, "出队节点", len(expanded))
        ax.imshow(cost, cmap=plt.get_cmap("Oranges").with_extremes(bad="#283747"),
                  vmin=1, vmax=max(2, 1 + args.penalty))
        ax.scatter(*zip(*expanded), s=5, color="steelblue")
        ax.plot(*zip(*path), color="darkred", linewidth=2)
        ax.set_title(f"{name}   cost = {total:g}   expanded = {len(expanded)}")
    plt.show()


if __name__ == "__main__":
    main()
