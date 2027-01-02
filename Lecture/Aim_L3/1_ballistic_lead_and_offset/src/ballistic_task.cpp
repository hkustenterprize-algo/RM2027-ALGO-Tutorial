// ============================================================================
// Aim T3 例程 1：动目标提前量 + 非同轴枪管偏置 —— 内外双层嵌套弹道解算（学生练习模板）
//
// 请依次补全下方 Task 01 ~ Task 03，使程序打印出完整的内外双层调用日志，
// 且最终 3D 命中误差收敛至 < 5 mm 并输出 [PASS]。
// ============================================================================

#include <Eigen/Dense>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>

// ---------------- 1. 物理与机器人参数（已给定） ----------------
constexpr double kGravity     = 9.81;
constexpr double kBulletSpeed = 20.0;
constexpr double kDragCoeff   = (0.47 * 1.169 * M_PI * 0.0085 * 0.0085) / (2.0 * 0.003);
constexpr double kDelay       = 0.05;

constexpr double kBigYaw      = 1.92;
constexpr double kArmRadius   = 0.25;
constexpr double kBarrelX     = 0.22;
constexpr double kBarrelZ     = 0.05;

const Eigen::Vector3d kEnemyCenter(5.20, 0.45, 0.60);
const Eigen::Vector3d kEnemyVel(-0.50, 1.40, 0.00);
constexpr double kEnemyYaw0   = 2.53;
constexpr double kEnemyVyaw   = 2.50;
constexpr double kArmorRadius = 0.26;

// 预测 dt 秒后的目标装甲板 3D 位置
Eigen::Vector3d predictArmor(double dt) {
    Eigen::Vector3d c = kEnemyCenter + kEnemyVel * dt;
    double ang = kEnemyYaw0 + kEnemyVyaw * dt;
    return {c.x() + kArmorRadius * std::cos(ang),
            c.y() + kArmorRadius * std::sin(ang),
            c.z()};
}

// ==================== Task 01：非同轴枪口正运动学 (FK) ====================
// 提示：
//   1. 小 Yaw 轴心：o_small = (kArmRadius * cos(kBigYaw), kArmRadius * sin(kBigYaw), 0)
//   2. 枪口局部 (kBarrelX, 0, kBarrelZ) 经 Pitch 抬头后：
//        r_local = kBarrelX * cos(pitch) - kBarrelZ * sin(pitch)
//        z_local = kBarrelX * sin(pitch) + kBarrelZ * cos(pitch)
//   3. 再绕 Z 轴旋转到 yaw，加上 o_small 返回。
Eigen::Vector3d computeMuzzle(double yaw, double pitch) {
    (void)yaw;
    (void)pitch;
    // TODO: 补全非同轴枪口正运动学
    return Eigen::Vector3d::Zero();
}

// ==================== Task 02：内层循环 —— 17mm 空气阻力迭代 ====================
// 提示：
//   令 h_aim = h，循环最多 15 次：
//     theta = atan2(h_aim, d)
//     t_fly = (exp(kDragCoeff * d) - 1.0) / (kDragCoeff * kBulletSpeed * cos(theta))
//     z_hit = kBulletSpeed * sin(theta) * t_fly - 0.5 * kGravity * t_fly * t_fly
//     dz = h - z_hit
//     打印本轮内层迭代日志；若 |dz| < 1e-6 则 break，否则 h_aim += dz。
void solveAirDragInner(double d, double h, double &pitch_out, double &t_fly_out) {
    // TODO: 补全内层 17mm 空气阻力逐次高度补偿循环
    pitch_out = std::atan2(h, d);
    t_fly_out = d / kBulletSpeed;
}

double evaluateTrueMiss(double yaw, double pitch, double t_fly) {
    Eigen::Vector3d muzzle = computeMuzzle(yaw, pitch);
    Eigen::Vector3d target = predictArmor(kDelay + t_fly);
    double vx0 = kBulletSpeed * std::cos(pitch);
    double vz0 = kBulletSpeed * std::sin(pitch);
    double d_fly = std::log(1.0 + kDragCoeff * vx0 * t_fly) / kDragCoeff;
    double z_fly = vz0 * t_fly - 0.5 * kGravity * t_fly * t_fly;
    Eigen::Vector3d bullet = muzzle + Eigen::Vector3d(d_fly * std::cos(yaw), d_fly * std::sin(yaw), z_fly);
    return (target - bullet).norm();
}

int main() {
    Eigen::Vector3d p0 = predictArmor(0.0);
    double yaw   = std::atan2(p0.y(), p0.x());
    double pitch = std::atan2(p0.z(), p0.head<2>().norm());
    double t_fly = p0.head<2>().norm() / kBulletSpeed;

    std::filesystem::create_directories("output");
    std::ofstream csv("output/convergence.csv");
    csv << "iter,miss_mm,dt_ms\n";
    csv << "0," << (evaluateTrueMiss(yaw, pitch, t_fly) * 1000.0) << ",0.0\n";

    // ==================== Task 03：外层不动点迭代循环 ====================
    // 提示：循环 out = 1 .. 10：
    //   1. p_target = predictArmor(kDelay + t_fly)
    //   2. p_muzzle = computeMuzzle(yaw, pitch)
    //   3. rel = p_target - p_muzzle，算 yaw_new, d_real, h_real，打印本轮外层日志
    //   4. 调用 solveAirDragInner(d_real, h_real, pitch_new, t_fly_new)
    //   5. 更新 yaw/pitch/t_fly，写入 csv，若变化 < 1e-6 则 break
    // TODO: 补全外层不动点循环

    double final_miss = evaluateTrueMiss(yaw, pitch, t_fly);
    if (final_miss < 0.005) {
        std::cout << ">>> [PASS] 内外双层迭代收敛完成！最终 3D 命中误差 = "
                  << std::fixed << std::setprecision(2) << (final_miss * 1000.0) << " mm (< 5 mm)\n";
    } else {
        std::cout << ">>> [TODO] 当前 3D 脱靶误差 = "
                  << std::fixed << std::setprecision(1) << (final_miss * 1000.0)
                  << " mm，请补全 Task 01 ~ 03 使其收敛至 < 5 mm。\n";
    }
    return 0;
}
