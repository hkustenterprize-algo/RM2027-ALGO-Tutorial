"""实验二（学生版）：在同一张四邻域地图上比较 Dijkstra 和 A*。

先补全 search()，再运行参数实验。思路见 tutorial_notes_v3.md 的 7.2.1、7.2.2
和动手实验二；参考实现见 Lecture/Lecture7_nav/experiments/planning_solution.py。
"""
import argparse
import heapq

import matplotlib.pyplot as plt
import numpy as np


def search(cost, start, goal, use_astar):
    """在四邻域栅格上搜索从 start 到 goal 的最小代价路径。

    cost[y, x] 是进入该格的代价，inf 表示不可通行。
    返回 (path, total_cost, expanded)：
    - path：从起点到终点的格子坐标列表；
    - total_cost：路径累计代价；
    - expanded：按出队顺序记录的有效扩展格子。
    use_astar 为 False 时只按已走代价排序（Dijkstra）；
    为 True 时再加上到终点的曼哈顿距离估计（A*）。
    终点不可达时抛出 ValueError。
    """
    # TODO:
    # 1. 用优先队列存放候选，记录每个格子的已知最小代价和前驱；
    # 2. 每次取出有效的最小候选并加入 expanded，终点出队时回溯路径；
    # 3. 向上下左右四格扩展，越界跳过，用更低的代价更新 best 和前驱；
    # 4. A* 的排序键为已走代价加曼哈顿距离，Dijkstra 不加估计。
    raise NotImplementedError("请实现 search() 的 Dijkstra / A* 搜索")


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
