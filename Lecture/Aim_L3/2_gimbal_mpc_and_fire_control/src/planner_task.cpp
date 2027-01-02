// Aim T3 例程 2：对称时间窗 TinyMPC 云台轨迹规划 + 双提前量三重火控（学生练习模板）
// 直接使用与队内实车一致的 TinyMPC 原生 C++ 接口（third_party/tinympc/）。
// 请补全下方 Task 01 ~ Task 03，使 TinyMPC 火控命中率 >= 85% 并输出 [PASS]。

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>

#include "tinympc/tiny_api.hpp"

namespace {

constexpr double kGravity = 9.81;
constexpr double kBulletSpeed = 22.0;
constexpr double kControlDelay = 0.02;
constexpr double kShootDelay = 0.06;
constexpr double kShootRange = 0.55;
constexpr double kFireThresh = 0.035;
constexpr double kAimThresh = 0.045;
constexpr double kMaxGimbalAcc = 35.0;
constexpr double kMaxGimbalVel = 8.0;

constexpr int kHorizon = 41;
constexpr int kHalfHorizon = kHorizon / 2;
constexpr double kDt = 0.01;

inline double normalizeAngle(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

struct SpinTarget {
    Eigen::Vector3d center0{3.2, 0.0, 0.35};
    Eigen::Vector3d vel{0.0, 0.25, 0.0};
    double yaw0 = 0.0;
    double vyaw = 4.2;
    double r1 = 0.26;
    double r2 = 0.22;
};

struct IdealAim {
    double yaw = 0.0;
    double pitch = 0.0;
    double armor_yaw = 0.0;
    double armor_angle_diff = 0.0;
    int armor_id = 0;
};

struct AxisPlanResult {
    double angle = 0.0;
    double vel = 0.0;
    double acc = 0.0;
};

IdealAim computeIdealAimAt(const SpinTarget &target, double t_abs) {
    double t_fly = target.center0.head<2>().norm() / kBulletSpeed;
    IdealAim best;
    double min_diff = 1e9;

    for (int id = 0; id < 4; ++id) {
        double tf = t_fly;
        double yaw = 0.0, pitch = 0.0, a_yaw = 0.0;
        for (int it = 0; it < 4; ++it) {
            const double tp = t_abs + tf;
            const Eigen::Vector3d c = target.center0 + target.vel * tp;
            const double r = (id % 2 == 0) ? target.r1 : target.r2;
            a_yaw = normalizeAngle(target.yaw0 + target.vyaw * tp + id * 0.5 * M_PI);
            const Eigen::Vector3d p(c.x() - r * std::cos(a_yaw),
                                    c.y() - r * std::sin(a_yaw),
                                    c.z());
            yaw = std::atan2(p.y(), p.x());
            const double d = p.head<2>().norm();
            tf = d / kBulletSpeed;
            pitch = std::atan2(p.z() + 0.5 * kGravity * tf * tf, d);
        }
        const double diff = std::abs(normalizeAngle(a_yaw - yaw));
        if (diff < min_diff) {
            min_diff = diff;
            best = {yaw, pitch, a_yaw, diff, id};
        }
    }
    return best;
}

// 初始化单轴云台 TinyMPC 求解器（已为你配好 A/B/Q/R 与加速度硬约束）
TinySolver *createYawTinyMpcSolver() {
    Eigen::MatrixXd A(2, 2);
    A << 1.0, kDt,
         0.0, 1.0;
    Eigen::MatrixXd B(2, 1);
    B << 0.5 * kDt * kDt,
         kDt;
    Eigen::VectorXd f = Eigen::VectorXd::Zero(2);

    Eigen::Vector2d Q_vec(2.0e6, 0.0);
    Eigen::Matrix<double, 1, 1> R_vec(1.0);

    TinySolver *solver = nullptr;
    tiny_setup(&solver, A, B, f, Q_vec.asDiagonal(), R_vec.asDiagonal(),
               1.0, 2, 1, kHorizon, 0);

    Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, kHorizon, -1e17);
    Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, kHorizon, 1e17);
    Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, kHorizon - 1, -kMaxGimbalAcc);
    Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, kHorizon - 1, kMaxGimbalAcc);
    tiny_set_bound_constraints(solver, x_min, x_max, u_min, u_max);

    solver->settings->max_iter = 20;
    return solver;
}

// ==================== Task 01 ====================
// 构建对称时间窗 [-kHalfHorizon * kDt, +kHalfHorizon * kDt] 的 Yaw 参考轨迹矩阵 (2 x kHorizon)：
//   1. 记录中心点基准角 yaw0_out = computeIdealAimAt(target, t_center).yaw
//   2. 采样 kHorizon + 2 个时刻的 raw_yaws（覆盖 [-kHalfHorizon-1, +kHalfHorizon+1]）
//   3. 对每个 k in [0, kHorizon)：
//        x_ref(0, k) = normalizeAngle(raw_yaws[k+1] - yaw0_out)
//        x_ref(1, k) = clamp(normalizeAngle(raw_yaws[k+2] - raw_yaws[k]) / (2.0 * kDt), -kMaxGimbalVel, kMaxGimbalVel)
Eigen::MatrixXd buildSymmetricYawReference(const SpinTarget &target,
                                           double t_center,
                                           double &yaw0_out) {
    yaw0_out = computeIdealAimAt(target, t_center).yaw;
    // TODO: 补全对称时间窗采样与中心差分角速度
    return Eigen::MatrixXd::Zero(2, kHorizon);
}

// ==================== Task 02 ====================
// 调用 TinyMPC 求解器：
//   1. tiny_set_x0(solver, x_ref.col(0));
//   2. solver->work->Xref = x_ref;
//   3. tiny_solve(solver);
//   4. 从 solver->solution->x(..., kHalfHorizon) 与 solver->solution->u(0, kHalfHorizon) 提取三量前馈，
//      并把相对角加回 yaw0 后归一化
AxisPlanResult planGimbalYaw(TinySolver *solver,
                             const SpinTarget &target,
                             double t_center) {
    double yaw0 = 0.0;
    const Eigen::MatrixXd x_ref = buildSymmetricYawReference(target, t_center, yaw0);
    // TODO: 调用 TinyMPC 接口求解并提取中点三量前馈
    (void)solver;
    (void)x_ref;
    AxisPlanResult res;
    res.angle = yaw0;
    return res;
}

// ==================== Task 03 ====================
// 实现三重火控门控：
//   Gate 1（切板过渡关）：|plan_shoot.angle - ref_shoot.yaw| < kFireThresh
//   Gate 2（云台到位关）：|gimbal_yaw_actual - ideal_now.yaw| < kAimThresh
//   Gate 3（装甲板朝向关）：ref_shoot.armor_angle_diff < kShootRange
bool checkFireControl(const AxisPlanResult &plan_shoot,
                      const IdealAim &ref_shoot,
                      const IdealAim &ideal_now,
                      double gimbal_yaw_actual) {
    (void)plan_shoot;
    (void)ref_shoot;
    (void)ideal_now;
    (void)gimbal_yaw_actual;
    // TODO: 同时检查三道火控门控
    return false;
}

void stepGimbalPhysics(double &theta, double &omega, double acc_cmd, double dt) {
    acc_cmd = std::clamp(acc_cmd, -kMaxGimbalAcc, kMaxGimbalAcc);
    omega = std::clamp(omega + acc_cmd * dt, -kMaxGimbalVel, kMaxGimbalVel);
    theta = normalizeAngle(theta + omega * dt);
}

}  // namespace

int main() {
    const SpinTarget target;
    TinySolver *yaw_solver = createYawTinyMpcSolver();

    const int steps = 400;
    double mpc_yaw = computeIdealAimAt(target, 0.0).yaw;
    double mpc_vel = 0.0;
    int mpc_shots = 0, mpc_hits = 0;
    double mpc_max_acc_used = 0.0;

    for (int i = 0; i < steps; ++i) {
        const double t = i * kDt;
        const IdealAim ideal_now = computeIdealAimAt(target, t);
        const IdealAim ref_shoot = computeIdealAimAt(target, t + kShootDelay);

        const AxisPlanResult plan_ctrl = planGimbalYaw(yaw_solver, target, t + kControlDelay);
        const AxisPlanResult plan_shoot = planGimbalYaw(yaw_solver, target, t + kShootDelay);

        const double ff_acc = plan_ctrl.acc +
                              180.0 * normalizeAngle(plan_ctrl.angle - mpc_yaw) +
                              22.0 * (plan_ctrl.vel - mpc_vel);
        stepGimbalPhysics(mpc_yaw, mpc_vel, ff_acc, kDt);
        mpc_max_acc_used = std::max(mpc_max_acc_used, std::abs(plan_ctrl.acc));

        if (i % 8 == 0 && i > 20) {
            if (checkFireControl(plan_shoot, ref_shoot, ideal_now, mpc_yaw)) {
                ++mpc_shots;
                if (std::abs(normalizeAngle(plan_shoot.angle - ref_shoot.yaw)) < 0.045 &&
                    ref_shoot.armor_angle_diff < kShootRange) {
                    ++mpc_hits;
                }
            }
        }
    }

    const double mpc_rate = mpc_shots > 0 ? (100.0 * mpc_hits / mpc_shots) : 0.0;
    std::cout << "Symmetric TinyMPC + 3-Gate: shots=" << mpc_shots
              << ", hits=" << mpc_hits
              << ", hit_rate=" << std::fixed << std::setprecision(1) << mpc_rate << "%\n";

    if (mpc_shots >= 10 && mpc_rate >= 85.0 && mpc_max_acc_used <= kMaxGimbalAcc + 1e-3) {
        std::cout << "[PASS] 任务完成！\n";
    } else {
        std::cout << "[TODO] 请补全 Task 01 ~ 03，使火控命中率 >= 85% 且发射数 >= 10。\n";
    }
    return 0;
}
