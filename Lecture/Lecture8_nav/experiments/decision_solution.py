"""比较普通顺序节点与反应式顺序节点的逐帧执行。"""
import argparse


def simulate(reactive, closed_at, duration):
    board = {"open": True, "progress": 0}
    running = False
    for tick in range(1, 31):
        board["open"] = not closed_at <= tick < closed_at + duration
        check = reactive or not running
        if check and not board["open"]:
            action = "中止" if running else "等待"
            running = False
            status = "FAILURE"
        else:
            board["progress"] += 1
            running = board["progress"] < 7
            status = "RUNNING" if running else "SUCCESS"
            action = "前进"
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
