"""理想单轮车跟踪 S 弯，比较前视距离与曲率限速。"""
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
        nearest += int(np.argmin(distances[nearest:]))
        if distances[-1] < 0.06:
            return path, np.array(history)
        if lookahead_time is not None:
            lookahead = np.clip(speed * lookahead_time, 0.3, 1.8)
        ahead = np.flatnonzero(distances[nearest:] >= lookahead)
        target = path[nearest + ahead[0]] if ahead.size else path[-1]
        delta = target - position
        lateral = delta @ [-np.sin(yaw), np.cos(yaw)]
        curvature = 2 * lateral / (delta @ delta)
        speed = 1.0
        if regulate:
            dynamic = lookahead_time is not None
            turn_limit = 0.4 if dynamic else 0.65
            speed = np.clip(turn_limit / max(abs(curvature), 1e-8), 0.35 if dynamic else 0, 1.0)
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
