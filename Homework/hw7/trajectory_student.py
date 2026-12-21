"""实验三（学生版）：给穿过弯道的样条曲线分配时间。

先补全 speed_profile()，再运行参数实验。思路见 tutorial_notes_v3.md 的 7.3.1
和动手实验三；参考实现见 Lecture/Lecture7_nav/experiments/trajectory_solution.py。
"""
import argparse

import matplotlib.pyplot as plt
import numpy as np
from scipy.interpolate import CubicSpline


def speed_profile(points, curvature, acceleration):
    """按曲率和纵向加速度上限计算每个采样点的速度和时间。

    points 是 N×2 的采样点，curvature 是各点的绝对曲率，
    acceleration 是纵向加减速度上限。
    返回 (speed, time)：
    - speed：各点速度，起终点为 0；
    - time：各点到达时间，time[0] = 0。
    """
    # TODO:
    # 1. 计算相邻采样点之间的距离；
    # 2. 按横向加速度上限 0.6 m/s² 和直线限速 2 m/s 给出各点初始速度上限；
    # 3. 起终点速度置 0；
    # 4. 从起点正向扫描，用加速度上限限制相邻点之间能加速到多快；
    # 5. 从终点反向扫描，用加速度上限限制前一点必须降到多慢；
    # 6. 根据每段距离和两端平均速度求用时段，累加得到 time。
    raise NotImplementedError("请实现 speed_profile() 的速度规划与时间分配")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--accel", type=float, default=0.8, help="纵向加减速度上限（米/秒²）")
    args = parser.parse_args()
    if not 0 < args.accel < np.inf:
        parser.error("加速度上限必须为有限正数")

    waypoints = np.array([[0, 0], [3, 0], [4, 0.3], [4.5, 2], [5, 4], [8, 4]])
    knots = np.r_[0, np.cumsum(np.linalg.norm(np.diff(waypoints, axis=0), axis=1))]
    curve = CubicSpline(knots, waypoints, bc_type="natural")
    samples = np.linspace(0, knots[-1], 401)
    points = curve(samples)
    dx, dy = curve(samples, 1).T
    ddx, ddy = curve(samples, 2).T
    curvature = np.abs(dx * ddy - dy * ddx) / np.hypot(dx, dy)**3
    speed, time = speed_profile(points, curvature, args.accel)
    print(f"总用时 {time[-1]:.2f} 秒，峰值速度 {speed.max():.2f} 米/秒")

    fig, (route, profile) = plt.subplots(2, 1, layout="constrained")
    route.plot(*waypoints.T, "o--", color="gray")
    dots = route.scatter(*points.T, c=speed, s=12, vmin=0, vmax=2)
    fig.colorbar(dots, ax=route, label="Speed (m/s)")
    route.set(aspect="equal", xlabel="x (m)", ylabel="y (m)")
    profile.plot(time, speed)
    profile.set(xlabel="Time (s)", ylabel="Speed (m/s)", ylim=(0, 2.1))
    plt.show()


if __name__ == "__main__":
    main()
