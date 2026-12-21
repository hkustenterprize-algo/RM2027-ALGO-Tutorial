"""实验一（学生版）：理想单轮车跟踪 S 弯，比较三种纯追踪控制器。

统一的 simulate() 负责仿真步进；三个控制器都是独立的函数，
接收当前状态并返回速度与转向指令。每个时间步 yield 一次，
动画每帧从三个生成器各取一步，因此可以在控制器里打断点单步观察。
先补全 _track() 和两个限速控制器中的 TODO，再运行参数实验。
思路见 tutorial_notes_v4.md 的 8.1.1、8.1.2 和动手实验一；
参考实现见 Lecture/Lecture8_nav/experiments/control_solution.py。
"""
import argparse
import itertools
from functools import partial

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import FancyArrowPatch

DT = 0.05
MAX_STEPS = 2000
ARRIVAL_DISTANCE = 0.06
SPEED_FILTER_GAIN = 0.1  # 用滤波速度计算前视距离时的低通系数


def reference_path():
    x = np.linspace(0, 14, 1401)
    return np.column_stack((x, 1.3 * np.sin(x * np.pi / 6)**3))


def _track(path, position, yaw, nearest, lookahead):
    """公共纯追踪几何：更新最近路径点，寻找前视点并计算曲率。"""
    distances = np.linalg.norm(path - position, axis=1)
    # ===== 需要你实现的纯追踪几何 =====
    # TODO 1: 从 nearest 开始向路径前方找最近的路径点，并用它更新 nearest。
    # TODO 2: 若小车到路径终点的距离小于 0.06 米，返回 None 表示已经到达。
    # TODO 3: 从 nearest 起沿路径向前找第一个距离 position 不小于 lookahead 的点，
    #         作为 target；若一直到终点都不够远，就取路径终点。
    # TODO 4: 计算 delta = target - position，把 delta 投影到车体横向（左为正），
    #         得到 lateral，再算曲率 curvature = 2 * lateral / (delta · delta)。
    #         最后返回 (nearest, target, curvature, distances[nearest])。
    raise NotImplementedError("请完成 _track() 中的纯追踪几何")
    # ===== 以下为脚手架 =====
    return nearest, target, curvature, distances[nearest]


def _delayed_omega(pending, command, delay_steps):
    """转向指令延迟队列：delay_steps 为 0 时当拍生效。"""
    pending.append(command)
    omega = pending.pop(0)
    if delay_steps:
        omega = np.clip(omega, -2.5, 2.5)
    return omega


def _advance(position, yaw, speed, omega):
    """按理想单轮车模型前进一个时间步。"""
    position = position + speed * DT * np.array([np.cos(yaw), np.sin(yaw)])
    yaw = yaw + omega * DT
    return position, yaw


def _command(nearest, target, curvature, error, speed, lookahead):
    """打包控制器给出的指令和下一步需要的状态。"""
    return {
        "nearest": nearest,
        "target": target,
        "curvature": curvature,
        "error": error,
        "speed": speed,
        "lookahead": lookahead,
    }


def _record(step, position, yaw, target, speed, error, omega, lookahead):
    """生成一个时间步的记录，供动画逐帧读取。"""
    return {
        "time": step * DT,
        "x": float(position[0]),
        "y": float(position[1]),
        "yaw": float(yaw),
        "target_x": float(target[0]),
        "target_y": float(target[1]),
        "speed": float(speed),
        "error": float(error),
        "omega": float(omega),
        "lookahead": float(lookahead),
    }


def pure_pursuit(state, lookahead):
    """匀速纯追踪：固定前视距离，线速度恒为 1 m/s。"""
    geometry = _track(state["path"], state["position"], state["yaw"],
                      state["nearest"], lookahead)
    if geometry is None:
        return None
    nearest, target, curvature, error = geometry
    speed = 1.0
    return _command(nearest, target, curvature, error, speed, lookahead)


def curvature_limited_pursuit(state, lookahead):
    """曲率限速纯追踪：固定前视距离，角速度幅值限制在 0.65 rad/s。"""
    geometry = _track(state["path"], state["position"], state["yaw"],
                      state["nearest"], lookahead)
    if geometry is None:
        return None
    nearest, target, curvature, error = geometry
    # TODO 5: 固定前视距离下按曲率限速，让角速度幅值不超过 0.65 rad/s；
    #         speed 限制在 0 到 1 之间（注意曲率可能为 0）。
    raise NotImplementedError("请完成 curvature_limited_pursuit() 中的曲率限速")
    return _command(nearest, target, curvature, error, speed, lookahead)


def velocity_scaled_lookahead_pursuit(state, lookahead_time):
    """速度缩放前视纯追踪：前视距离随车速变化，并按曲率限速。"""
    # TODO 6: 用上一轮保存的滤波速度 state.get("lookahead_speed", state["speed"])
    #         向当前车速 state["speed"] 平滑更新（SPEED_FILTER_GAIN），再用更新后的
    #         lookahead_speed 乘 lookahead_time 得到 lookahead，并限制在 0.3 到 1.0 米。
    #         直接用瞬时速度会让前视距离和曲率限速互相反馈，减速时速度指令来回振荡。
    raise NotImplementedError("请完成 velocity_scaled_lookahead_pursuit() 中的前视距离计算")
    # ===== 以下为脚手架 =====
    geometry = _track(state["path"], state["position"], state["yaw"],
                      state["nearest"], lookahead)
    if geometry is None:
        return None
    nearest, target, curvature, error = geometry
    # TODO 7: 动态前视距离下按曲率限速：角速度幅值不超过 0.65 rad/s，
    #         speed 下限为 0.35 m/s，上限为 1 m/s。
    raise NotImplementedError("请完成 velocity_scaled_lookahead_pursuit() 中的曲率限速")
    command = _command(nearest, target, curvature, error, speed, lookahead)
    command["lookahead_speed"] = lookahead_speed
    return command

def simulate(controller, *, offset=0.0, trace=None, delay_steps=0):
    """统一仿真循环：每步调用 controller(state) 得到指令并推进状态。"""
    path = reference_path()
    state = {
        "path": path,
        "position": path[0] + [0, offset],
        "yaw": 0.0,
        "nearest": 0,
        "speed": 1.0,
    }
    pending = [0.0] * delay_steps
    for step in range(MAX_STEPS):
        command = controller(state)
        if command is None:
            return path
        target = command["target"]
        speed = command["speed"]
        lookahead = command["lookahead"]
        omega = _delayed_omega(pending, speed * command["curvature"], delay_steps)
        if trace is not None:
            trace.append((*state["position"], state["yaw"], *target, speed, lookahead))
        yield _record(step, state["position"], state["yaw"], target, speed,
                      command["error"], omega, lookahead)
        state["position"], state["yaw"] = _advance(
            state["position"], state["yaw"], speed, omega)
        state["nearest"] = command["nearest"]
        state["speed"] = speed
        if "lookahead_speed" in command:
            state["lookahead_speed"] = command["lookahead_speed"]
    raise RuntimeError("未在规定步数内到达终点")


def print_summary(name, run):
    """在某个控制器跑完时打印用时、RMSE 和峰值角速度。"""
    times = run["times"]
    errors = run["errors"]
    omegas = run["omegas"]
    rmse = float(np.sqrt(np.mean(np.square(errors))))
    print(name, f"用时 {times[-1]+DT:.2f} s，RMSE {rmse:.3f} m，"
                f"峰值角速度 {max(abs(w) for w in omegas):.2f} rad/s")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lookahead", type=float, default=0.6, help="前视距离（米）")
    parser.add_argument("--lookahead-time", type=float, default=0.6,
                        help="速度缩放前视控制器的时间参数（秒）")
    parser.add_argument("--offset", type=float, default=-0.05, help="初始横向误差（米，负值在路径下方）")
    parser.add_argument("--accel-limit", type=float, default=0.6, help="总加速度上限（米/秒²）")
    args = parser.parse_args()
    if not 0.1 <= args.lookahead <= 4:
        parser.error("前视距离请取 0.1 到 4 米")
    if not 0 < args.lookahead_time < np.inf:
        parser.error("前视时间必须是有限正数")
    if not np.isfinite(args.offset):
        parser.error("初始横向误差必须为有限值")
    if not 0 < args.accel_limit < np.inf:
        parser.error("加速度上限必须为有限正数")

    path = reference_path()
    controllers = [
        ("PP", partial(pure_pursuit, lookahead=args.lookahead)),
        ("Curvature limit", partial(curvature_limited_pursuit, lookahead=args.lookahead)),
        ("Velocity-scaled lookahead",
         partial(velocity_scaled_lookahead_pursuit, lookahead_time=args.lookahead_time)),
    ]

    # 上方三个子图分别显示一个控制器，下方合并显示三条速度曲线。
    fig, axes = plt.subplots(4, 1, figsize=(9, 11), layout="constrained")
    route_axes = axes[:3]
    rates = axes[3]
    runs = []
    arrow_half = 0.18
    for index, (name, controller) in enumerate(controllers):
        stream = simulate(controller, offset=args.offset)
        color = f"C{index}"
        route = route_axes[index]
        route.plot(*path.T, "k:", label="Reference")
        route_line, = route.plot([], [], color=color, label=name)
        target_line, = route.plot([], [], "-", color=color, linewidth=0.8, alpha=0.7)
        target_dot, = route.plot([], [], "o", markerfacecolor="none",
                                 markeredgecolor=color, markersize=6, label="Lookahead")
        start_x, start_y = path[0, 0], path[0, 1] + args.offset
        route_arrow = FancyArrowPatch(
            (start_x - arrow_half, start_y), (start_x + arrow_half, start_y),
            arrowstyle="-|>", mutation_scale=12, color=color, linewidth=1.5, zorder=5)
        route.add_patch(route_arrow)
        route.set(title=name, xlabel="x (m)", ylabel="y (m)", aspect="equal",
                  xlim=(path[0, 0] - 0.5, path[-1, 0] + 0.5),
                  ylim=(path[:, 1].min() - 0.6, path[:, 1].max() + 0.6))
        rate_line, = rates.plot([], [], color=color, label=name)
        rate_dot, = rates.plot([], [], "o", color=color, markersize=4)
        violation_line, = rates.plot([], [], linestyle="none", marker="x",
                                     color="red", markersize=6,
                                     label=f"{name} > accel limit")
        runs.append({
            "name": name,
            "stream": stream,
            "done": False,
            "color": color,
            "times": [],
            "xs": [],
            "ys": [],
            "speeds": [],
            "errors": [],
            "omegas": [],
            "violation_times": [],
            "violation_speeds": [],
            "route_line": route_line,
            "route_arrow": route_arrow,
            "target_line": target_line,
            "target_dot": target_dot,
            "rate_line": rate_line,
            "rate_dot": rate_dot,
            "violation_line": violation_line,
        })
        route.legend(fontsize=8, loc="upper left")
    rates.set(xlabel="Time (s)", ylabel="Speed (m/s)", ylim=(0, 1.2), xlim=(0, 5))
    rates.legend(fontsize=8, ncol=2, loc="upper right")

    animation = None

    def update(frame):
        latest_time = 0.0
        for run in runs:
            if not run["done"]:
                try:
                    record = next(run["stream"])
                except StopIteration:
                    run["done"] = True
                    print_summary(run["name"], run)
                else:
                    previous_speed = run["speeds"][-1] if run["speeds"] else record["speed"]
                    # 总加速度由切向加速度和向心加速度合成。
                    total_accel = np.hypot(
                        (record["speed"] - previous_speed) / DT,
                        record["speed"] * abs(record["omega"]))
                    violating = total_accel > args.accel_limit
                    run["times"].append(record["time"])
                    run["xs"].append(record["x"])
                    run["ys"].append(record["y"])
                    run["speeds"].append(record["speed"])
                    run["errors"].append(record["error"])
                    run["omegas"].append(record["omega"])
                    if violating:
                        run["violation_times"].append(record["time"])
                        run["violation_speeds"].append(record["speed"])
                    run["route_line"].set_data(run["xs"], run["ys"])
                    dx = arrow_half * np.cos(record["yaw"])
                    dy = arrow_half * np.sin(record["yaw"])
                    run["route_arrow"].set_positions(
                        (record["x"] - dx, record["y"] - dy),
                        (record["x"] + dx, record["y"] + dy))
                    run["route_arrow"].set_color("tab:red" if violating else run["color"])
                    run["target_line"].set_data(
                        [record["x"], record["target_x"]],
                        [record["y"], record["target_y"]])
                    run["target_dot"].set_data([record["target_x"]], [record["target_y"]])
                    run["rate_line"].set_data(run["times"], run["speeds"])
                    run["rate_dot"].set_data([record["time"]], [record["speed"]])
                    run["violation_line"].set_data(
                        run["violation_times"], run["violation_speeds"])
            if run["times"]:
                latest_time = max(latest_time, run["times"][-1])
        rates.set_xlim(0, max(5.0, latest_time + 2.0))
        if all(run["done"] for run in runs) and animation is not None:
            animation.event_source.stop()
        return [artist for run in runs for artist in (
            run["route_line"], run["route_arrow"], run["target_line"], run["target_dot"],
            run["rate_line"], run["rate_dot"], run["violation_line"])]

    if plt.get_backend().lower() == "agg":
        # 无图形界面时直接按帧推进，保证仍能打印各控制器的结果。
        for frame in itertools.count():
            update(frame)
            if all(run["done"] for run in runs):
                break
        return

    animation = FuncAnimation(fig, update, frames=itertools.count(),
                              interval=30, repeat=False, blit=False)
    plt.show()


if __name__ == "__main__":
    main()
