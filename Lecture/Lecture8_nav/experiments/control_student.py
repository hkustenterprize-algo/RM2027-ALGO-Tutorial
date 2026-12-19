"""实验一（学生版）：理想单轮车跟踪 S 弯，比较前视距离与曲率限速。

先补全 simulate() 中被 TODO 标出的追踪算法，再运行参数实验。
路径生成、仿真步进、延迟队列和绘图已经给出。
思路见 tutorial_notes_v2.md 的 8.1.1、8.1.2 和动手实验一；
参考实现见 control_solution.py。
"""
import argparse
import numpy as np
import matplotlib.pyplot as plt


def simulate(lookahead, regulate, *, offset=0.0, trace=None, delay_steps=0, lookahead_time=None):
    x = np.linspace(0, 14, 1401)
    path = np.column_stack((x, 1.3 * np.sin(x * np.pi / 6)**3))
    position = path[0] + [0, offset]
    yaw = 0.0
    nearest = 0
    history = []
    dt = 0.05
    pending = [0.0] * delay_steps
    speed = 1.0
    for step in range(2000):
        distances = np.linalg.norm(path - position, axis=1)
        # ===== 需要你实现的纯追踪算法 =====
        # TODO 1: 从 nearest 开始向路径前方找最近的路径点，并用它更新 nearest。
        # TODO 2: 若小车到路径终点的距离小于 0.06 米，返回 (path, np.array(history))。
        # TODO 3: lookahead_time 不为 None 时，用它和当前 speed 计算前视距离，
        #         并限制在 0.3 到 1.8 米；否则直接使用参数 lookahead。
        # TODO 4: 从 nearest 起沿路径向前找第一个距离 position 不小于前视距离的点，
        #         作为 target；若一直到终点都不够远，就取路径终点。
        # TODO 5: 计算 delta = target - position，把 delta 投影到车体横向（左为正），
        #         得到 lateral，再算曲率 curvature = 2 * lateral / (delta · delta)。
        # TODO 6: 默认 speed = 1.0；regulate=True 时按曲率限速：
        #         固定前视距离的上限为 0.65，动态前视距离的上限为 0.4、下限为 0.35。
        raise NotImplementedError("请完成 simulate() 中的纯追踪与曲率限速")
        # ===== 以下为脚手架 =====
        if trace is not None:
            trace.append((*position, yaw, *target, speed, lookahead))
        pending.append(speed * curvature)
        omega = pending.pop(0)
        if delay_steps:
            omega = np.clip(omega, -2.5, 2.5)
        history.append([step * dt, *position, speed, distances[nearest], omega])
        position += speed * dt * np.array([np.cos(yaw), np.sin(yaw)])
        yaw += omega * dt
    raise RuntimeError("未在规定步数内到达终点")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lookahead", type=float, default=0.6, help="前视距离（米）")
    args = parser.parse_args()
    if not 0.1 <= args.lookahead <= 4:
        parser.error("前视距离请取 0.1 到 4 米")
    _, (route, rates) = plt.subplots(2, 1, layout="constrained")
    for regulated, name in [(False, "PP"), (True, "Curvature limit")]:
        path, log = simulate(args.lookahead, regulated)
        time, x, y, speed, error, omega = log.T
        print(name, f"用时 {time[-1]+0.05:.2f} s，最大偏差 {error.max():.3f} m，峰值角速度 {abs(omega).max():.2f} rad/s")
        if not regulated:
            route.plot(*path.T, "k:", label="Reference")
        route.plot(x, y, "--" if regulated else "-", label=name)
        rates.plot(time, speed, label=name)
    route.set(xlabel="x (m)", ylabel="y (m)", aspect="equal")
    rates.set(xlabel="Time (s)", ylabel="Speed (m/s)", ylim=(0, 1.2))
    for ax in (route, rates):
        ax.legend(fontsize=8)
    plt.show()


if __name__ == "__main__":
    main()
