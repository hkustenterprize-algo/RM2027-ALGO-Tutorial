"""实验三：给穿过弯道的样条曲线分配时间。"""
import argparse

import matplotlib.pyplot as plt
import numpy as np
from scipy.interpolate import CubicSpline


def speed_profile(points, curvature, acceleration):
    lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
    # 横向加速度上限 0.6 m/s²，直线限速 2 m/s。
    speed = np.minimum(2, np.sqrt(0.6 / np.maximum(curvature, 1e-9)))
    speed[0] = speed[-1] = 0
    for i, length in enumerate(lengths):
        speed[i + 1] = min(speed[i + 1], np.sqrt(speed[i]**2 + 2 * acceleration * length))
    for i in reversed(range(len(lengths))):
        speed[i] = min(speed[i], np.sqrt(speed[i + 1]**2 + 2 * acceleration * lengths[i]))
    duration = 2 * lengths / (speed[:-1] + speed[1:])
    return speed, np.r_[0, np.cumsum(duration)]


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
