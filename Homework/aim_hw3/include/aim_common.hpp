#pragma once

#include <cmath>

namespace aim_hw3 {

constexpr double kGravity = 9.81;
constexpr double kBulletSpeed = 20.0;  // 17mm 弹丸初速 (m/s)
constexpr double kDragCoeff17mm = (0.47 * 1.169 * M_PI * 0.0085 * 0.0085) / (2.0 * 0.003);
constexpr double kArmorSize = 0.16;    // 装甲板边长 (m)

// 物理系统延迟（仿真器与指令节点保持一致）
constexpr double kControlDelay = 0.02;  // 云台控制跟随延迟 (s)
constexpr double kShootDelay = 0.06;    // 拨弹/供弹发弹延迟 (s)

// 云台物理极限
constexpr double kMaxGimbalAcc = 35.0;  // rad/s^2
constexpr double kMaxGimbalVel = 8.0;   // rad/s

// 对称窗 TinyMPC 参数
constexpr int kMpcHorizon = 31;          // 奇数点（正中间 HALF = 15）
constexpr int kMpcHalfHorizon = kMpcHorizon / 2;
constexpr double kMpcDt = 0.015;         // 采样步长 (s)，总窗口 0.45 s

inline double normalizeAngle(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

struct AxisPlan {
    double angle = 0.0;
    double vel = 0.0;
    double acc = 0.0;
};

}  // namespace aim_hw3
