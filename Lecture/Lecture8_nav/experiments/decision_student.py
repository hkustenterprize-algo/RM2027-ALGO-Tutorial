"""实验二（学生版）：比较普通顺序节点与反应式顺序节点的逐帧执行。

先补全 simulate() 中的节点 tick 逻辑，再运行参数实验。
门状态更新、迭代和输出已经给出。思路见 tutorial_notes_v2.md 的 8.2.5
和动手实验二；参考实现见 decision_solution.py。
"""
import argparse


def simulate(reactive, closed_at, duration):
    """逐轮模拟根节点的 tick。

    普通 Sequence 只在没有运行中的动作时检查门条件；ReactiveSequence 每轮都检查。
    门关闭时：若动作正在运行则“中止”，否则“等待”，根节点返回 FAILURE。
    门打开时：进度加一（最多到 7），动作状态为“前进”；
    进度小于 7 返回 RUNNING，否则返回 SUCCESS。
    黑板保留 progress，重新启动时从当前位置继续。

    每轮 yield (tick, open, check, action, progress, status)，
    其中 check 表示本轮是否检查了门条件。
    """
    board = {"open": True, "progress": 0}
    running = False
    for tick in range(1, 31):
        board["open"] = not closed_at <= tick < closed_at + duration
        # TODO: 根据节点类型、门状态和 running 计算本轮的
        #       check、action、status，并更新 running 和 board["progress"]。
        raise NotImplementedError("请实现 simulate() 中的顺序节点 tick 逻辑")
        yield tick, board["open"], check, action, board["progress"], status
        if status == "SUCCESS":
            break


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--closed-at", type=int, default=3, choices=range(1, 8))
    parser.add_argument("--duration", type=int, default=3, choices=range(1, 11))
    args = parser.parse_args()
    for reactive in (False, True):
        print("ReactiveSequence" if reactive else "Sequence")
        print("轮次 门状态 条件节点 动作 进度 根节点")
        for tick, opened, check, action, progress, status in simulate(reactive, args.closed_at, args.duration):
            print(tick, "开" if opened else "关", "检查" if check else "跳过", action, progress, status)
