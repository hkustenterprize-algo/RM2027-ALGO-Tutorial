// ============================================================================
// Aim T3 例程 1：动目标提前量 + 非同轴枪管偏置 —— 内外双层嵌套弹道解算（参考答案）
//
// 核心结构（一共只有两层循环，运行后直接看终端缩进日志即可看清调用关系）：
//   外层循环（不动点迭代）：按 t_fly 外推敌方目标 + 按 (yaw, pitch) 算非同轴枪口坐标
//     └── 内层循环（空气阻力）：在当前 (d, h) 下反复抬高瞄准点，求真实 pitch 与 t_fly
// ============================================================================

#include <Eigen/Dense>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>

// ---------------- 1. 物理与机器人参数（已给定） ----------------
constexpr double kGravity     = 9.81;  // 重力加速度 (m/s^2)
constexpr double kBulletSpeed = 20.0;  // 17mm 小弹丸初速 v0 (m/s)
// 17mm 弹丸空气阻力系数 k = (Cd * rho * pi * r^2) / (2 * m)
constexpr double kDragCoeff   = (0.47 * 1.169 * M_PI * 0.0085 * 0.0085) / (2.0 * 0.003);
constexpr double kDelay       = 0.05;  // 系统总延迟：通信 + 控制 + 发弹 (s)

// 非同轴云台几何参数（以双 Yaw 过洞哨兵为例）
constexpr double kBigYaw      = 1.92;  // 大 Yaw 当前朝向 (~110 deg)
constexpr double kArmRadius   = 0.25;  // 大 Yaw 到小 Yaw 轴心的偏置臂长 (m)
constexpr double kBarrelX     = 0.22;  // 小 Yaw Pitch 轴到枪口的前伸长度 (m)
constexpr double kBarrelZ     = 0.05;  // 枪口相对 Pitch 轴的竖直偏置 (m)

// 敌方整车当前状态（来自 Aim T2 的 11 维整车 EKF 输出）
const Eigen::Vector3d kEnemyCenter(5.20, 0.45, 0.60); // 车体中心位置 (m)
const Eigen::Vector3d kEnemyVel(-0.50, 1.40, 0.00);   // 车体平移速度 (m/s)
constexpr double kEnemyYaw0   = 2.53;                 // 当前朝向角 (rad)
constexpr double kEnemyVyaw   = 2.50;                 // 小陀螺角速度 (rad/s)
constexpr double kArmorRadius = 0.26;                 // 装甲板半径 (m)

// ---------------- 2. 辅助函数：预测 dt 秒后的目标装甲板 3D 位置 ----------------
Eigen::Vector3d predictArmor(double dt) {
    // 车体中心按匀速直线外推，装甲板绕中心按匀角速度旋转
    Eigen::Vector3d c = kEnemyCenter + kEnemyVel * dt;
    double ang = kEnemyYaw0 + kEnemyVyaw * dt;
    return {c.x() + kArmorRadius * std::cos(ang),
            c.y() + kArmorRadius * std::sin(ang),
            c.z()};
}

// ---------------- 3. Task 01：非同轴枪口正运动学 (FK) ----------------
// 给定当前假定的枪管世界偏航角 yaw 与仰角 pitch（抬头为正），
// 返回真实出弹口 P_muzzle 在 gimbal_odom 坐标系下的 3D 位置
Eigen::Vector3d computeMuzzle(double yaw, double pitch) {
    // 第 1 步：大 Yaw 末端（即小 Yaw 转轴中心）在世界系下的坐标
    Eigen::Vector3d o_small(kArmRadius * std::cos(kBigYaw),
                            kArmRadius * std::sin(kBigYaw),
                            0.0);

    // 第 2 步：枪口在枪管局部系 (kBarrelX, 0, kBarrelZ) 经 Pitch 抬头后的水平/竖直投影
    double r_local = kBarrelX * std::cos(pitch) - kBarrelZ * std::sin(pitch);
    double z_local = kBarrelX * std::sin(pitch) + kBarrelZ * std::cos(pitch);

    // 第 3 步：再绕 Z 轴旋转到世界偏航角 yaw，加上小 Yaw 轴心坐标
    return o_small + Eigen::Vector3d(r_local * std::cos(yaw),
                                     r_local * std::sin(yaw),
                                     z_local);
}

// ---------------- 4. Task 02：内层循环 —— 17mm 空气阻力逐次高度补偿 ----------------
// 已知本轮「枪口到预测目标」的水平距离 d 与高度差 h，反解仰角 pitch 与飞行时间 t_fly
void solveAirDragInner(double d, double h, double &pitch_out, double &t_fly_out) {
    double h_aim = h;  // 虚拟瞄准高度初值：先直接瞄准目标真实高度 h
    double theta = 0.0;
    double t_fly = 0.0;

    for (int in = 1; in <= 15; ++in) {
        // 用虚拟瞄准高度算出本轮试射仰角
        theta = std::atan2(h_aim, d);
        // Aim T2 学过的 17mm 水平风阻飞行时间公式：t = (e^(k*d) - 1) / (k * v0 * cos(theta))
        t_fly = (std::exp(kDragCoeff * d) - 1.0) / (kDragCoeff * kBulletSpeed * std::cos(theta));
        // 正向代入计算弹丸飞到水平距离 d 时的实际高度 z_hit
        double z_hit = kBulletSpeed * std::sin(theta) * t_fly - 0.5 * kGravity * t_fly * t_fly;
        // 高度残差 dz：> 0 说明打低了，需要把下一次瞄准高度再抬高 dz
        double dz = h - z_hit;

        bool converged = (std::abs(dz) < 1e-6);
        std::cout << (converged ? "  └── " : "  ├── ")
                  << "[内层 iter " << in << "] "
                  << "试射 pitch=" << std::fixed << std::setprecision(2) << (theta * 180.0 / M_PI) << " deg"
                  << " -> 落点 z=" << std::setprecision(4) << z_hit << " m"
                  << ", 误差 dz=" << std::showpos << std::setprecision(2) << (dz * 1000.0) << " mm"
                  << std::noshowpos
                  << (converged ? "  [内层收敛!]\n" : (dz > 0 ? "  -> 抬高瞄准点\n" : "  -> 压低瞄准点\n"));

        if (converged) break;
        h_aim += dz;  // 逐次高度补偿：打低多少，下次就抬高多少
    }

    pitch_out = theta;
    t_fly_out = t_fly;
}

// ---------------- 5. 物理验证：从真实枪口发射 17mm 弹丸，计算真实 3D 脱靶距离 (m) ----------------
double evaluateTrueMiss(double yaw, double pitch, double t_fly) {
    Eigen::Vector3d muzzle = computeMuzzle(yaw, pitch);
    Eigen::Vector3d target = predictArmor(kDelay + t_fly);
    // 水平风阻正向位移 d(t) = ln(1 + k * v0 * cos(pitch) * t) / k
    double vx0 = kBulletSpeed * std::cos(pitch);
    double vz0 = kBulletSpeed * std::sin(pitch);
    double d_fly = std::log(1.0 + kDragCoeff * vx0 * t_fly) / kDragCoeff;
    double z_fly = vz0 * t_fly - 0.5 * kGravity * t_fly * t_fly;
    Eigen::Vector3d bullet = muzzle + Eigen::Vector3d(d_fly * std::cos(yaw), d_fly * std::sin(yaw), z_fly);
    return (target - bullet).norm();
}

// ---------------- 6. 主程序（Task 03：外层不动点迭代循环） ----------------
int main() {
    // 第 0 步：用当前静止目标初始化（同轴粗估初值）
    Eigen::Vector3d p0 = predictArmor(0.0);
    double yaw   = std::atan2(p0.y(), p0.x());
    double pitch = std::atan2(p0.z(), p0.head<2>().norm());
    double t_fly = p0.head<2>().norm() / kBulletSpeed;

    std::filesystem::create_directories("output");
    std::ofstream csv("output/convergence.csv");
    csv << "iter,miss_mm,dt_ms\n";

    double init_miss = evaluateTrueMiss(yaw, pitch, t_fly);
    csv << "0," << (init_miss * 1000.0) << ",0.0\n";

    std::cout << "================ Aim T3 例程 1：内外双层嵌套迭代调用过程 ================\n";
    std::cout << "[初值 iter 0] 同轴粗估: yaw=" << std::fixed << std::setprecision(2) << (yaw * 180.0 / M_PI)
              << " deg, pitch=" << (pitch * 180.0 / M_PI)
              << " deg, t_fly=" << std::setprecision(1) << (t_fly * 1000.0)
              << " ms | 真实 3D 脱靶=" << (init_miss * 1000.0) << " mm\n\n";

    // 外层不动点迭代：不断把新算出的 (yaw, pitch, t_fly) 代回下一轮，直到不再变化
    for (int out = 1; out <= 10; ++out) {
        // (1) 外推总提前量 (kDelay + t_fly) 后的目标装甲板 3D 位置
        double t_pred = kDelay + t_fly;
        Eigen::Vector3d p_target = predictArmor(t_pred);

        // (2) 调用非同轴正运动学，算出当前假定姿态 (yaw, pitch) 下的真实枪口位置
        Eigen::Vector3d p_muzzle = computeMuzzle(yaw, pitch);

        // (3) 计算目标相对枪口的向量 rel，拆出水平距离 d 和高度差 h
        Eigen::Vector3d rel = p_target - p_muzzle;
        double yaw_new = std::atan2(rel.y(), rel.x());
        double d_real  = rel.head<2>().norm();
        double h_real  = rel.z();

        std::cout << "[外层 iter " << out << "] 外推 t=" << std::setprecision(3) << t_pred
                  << " s -> FK 枪口 -> 相对距 d=" << d_real << " m, h=" << h_real << " m\n";

        // (4) 进入内层循环：求解含 17mm 空气阻力的 (pitch_new, t_fly_new)
        double pitch_new = 0.0, t_fly_new = 0.0;
        solveAirDragInner(d_real, h_real, pitch_new, t_fly_new);

        // (5) 记录本轮变化量与真实 3D 脱靶误差
        double dt_diff  = std::abs(t_fly_new - t_fly);
        double ang_diff = std::hypot(yaw_new - yaw, pitch_new - pitch);
        double miss_now = evaluateTrueMiss(yaw_new, pitch_new, t_fly_new);

        csv << out << "," << (miss_now * 1000.0) << "," << (dt_diff * 1000.0) << "\n";

        std::cout << "[外层 iter " << out << " 结束] "
                  << "yaw=" << std::setprecision(2) << (yaw_new * 180.0 / M_PI) << " deg, "
                  << "pitch=" << (pitch_new * 180.0 / M_PI) << " deg, "
                  << "t_fly=" << std::setprecision(3) << (t_fly_new * 1000.0) << " ms"
                  << " | |dt|=" << std::setprecision(4) << (dt_diff * 1000.0) << " ms"
                  << " | 3D 脱靶=" << std::setprecision(2) << (miss_now * 1000.0) << " mm\n\n";

        yaw   = yaw_new;
        pitch = pitch_new;
        t_fly = t_fly_new;

        // (6) 当飞行时间与角度变化都小于 1e-6 时，说明达到不动点自洽，提前跳出！
        if (dt_diff < 1e-6 && ang_diff < 1e-6) break;
    }

    double final_miss = evaluateTrueMiss(yaw, pitch, t_fly);
    if (final_miss < 0.005) {
        std::cout << ">>> [PASS] 内外双层迭代收敛完成！最终 3D 命中误差 = "
                  << std::setprecision(2) << (final_miss * 1000.0) << " mm (< 5 mm)\n";
    }
    return 0;
}
