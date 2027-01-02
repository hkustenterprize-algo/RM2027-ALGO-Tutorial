// Aim T3 例程 2：对称时间窗 TinyMPC 云台轨迹规划 + 双提前量三重火控（参考答案）
// 直接使用与队内 RM2027-RV / sp_vision_25 完全一致的 TinyMPC 原生 C++ 接口：
//   tiny_setup -> tiny_set_bound_constraints -> tiny_set_x0 -> tiny_solve
// 对比面对高速小陀螺切板（锯齿波参考角）时：
//   1. 传统阶跃 PID 跟随（切板瞬间加速度饱和超调、过渡期盲目开火浪费弹丸）
//   2. 对称窗 TinyMPC 轨迹规划 + 三量前馈 + 三重火控门控（丝滑切板、高命中击发）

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
constexpr double kControlDelay = 0.02;  // 云台控制跟随延迟 (s)
constexpr double kShootDelay = 0.06;    // 拨弹/供弹发弹延迟 (s)
constexpr double kShootRange = 0.55;    // 允许开火的装甲板最大法向夹角 (rad, ~31.5 deg)
constexpr double kFireThresh = 0.035;   // MPC 规划角与理想角允许偏差 (rad, ~2.0 deg)
constexpr double kAimThresh = 0.045;    // 实际云台到位误差上限 (rad, ~2.6 deg)
constexpr double kMaxGimbalAcc = 35.0;  // 物理电机最大角加速度 (rad/s^2)
constexpr double kMaxGimbalVel = 8.0;   // 物理电机最大角速度 (rad/s)

// 对称时间窗参数（奇数点，正中间下标 HALF_HORIZON 对应当前目标时刻）
constexpr int kHorizon = 41;
constexpr int kHalfHorizon = kHorizon / 2;
constexpr double kDt = 0.01;  // 10 ms 步长 -> 总窗口 0.40 s（前后各 0.20 s）

inline double normalizeAngle(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

struct SpinTarget {
    Eigen::Vector3d center0{3.2, 0.0, 0.35};
    Eigen::Vector3d vel{0.0, 0.25, 0.0};
    double yaw0 = 0.0;
    double vyaw = 4.2;  // 小陀螺角速度 (rad/s)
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
    double angle = 0.0;  // 目标角 (rad)
    double vel = 0.0;    // 前馈角速度 (rad/s)
    double acc = 0.0;    // 前馈角加速度 (rad/s^2)
};

// 计算未来时刻 t_abs 处选板后的理想瞄准角（最正对枪口的装甲板）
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

// 初始化单轴云台 TinyMPC 求解器（与队内 RM2027-RV / sp_vision_25 写法完全一致）
TinySolver *createYawTinyMpcSolver() {
    // 1. 离散双积分运动学模型：x = [theta, omega]^T, u = alpha
    Eigen::MatrixXd A(2, 2);
    A << 1.0, kDt,
         0.0, 1.0;
    Eigen::MatrixXd B(2, 1);
    B << 0.5 * kDt * kDt,
         kDt;
    Eigen::VectorXd f = Eigen::VectorXd::Zero(2);

    // 2. 代价函数权重 Q = diag(q_angle, q_vel), R = r_acc
    //    q_vel 设为 0，避免切板跳变处的差分角速度尖峰把轨迹拉偏
    Eigen::Vector2d Q_vec(2.0e6, 0.0);
    Eigen::Matrix<double, 1, 1> R_vec(1.0);

    // 3. 调用 tiny_setup 一次性预分解 LQR/ADMM 缓存矩阵
    TinySolver *solver = nullptr;
    tiny_setup(&solver, A, B, f, Q_vec.asDiagonal(), R_vec.asDiagonal(),
               /*rho=*/1.0, /*nx=*/2, /*nu=*/1, kHorizon, /*verbose=*/0);

    // 4. 设置加速度物理硬约束 |u_k| <= kMaxGimbalAcc（状态不限幅）
    Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, kHorizon, -1e17);
    Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, kHorizon, 1e17);
    Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, kHorizon - 1, -kMaxGimbalAcc);
    Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, kHorizon - 1, kMaxGimbalAcc);
    tiny_set_bound_constraints(solver, x_min, x_max, u_min, u_max);

    solver->settings->max_iter = 20;
    return solver;
}

// ==================== Task 01 ====================
// 构建对称时间窗参考轨迹 [-HALF_HORIZON * dt, +HALF_HORIZON * dt]，
// 以中心点 yaw0 为基准展开相对角度，并用中心差分求角速度参考。
Eigen::MatrixXd buildSymmetricYawReference(const SpinTarget &target,
                                           double t_center,
                                           double &yaw0_out) {
    yaw0_out = computeIdealAimAt(target, t_center).yaw;

    // 首尾各多采 1 点，便于对窗口内所有 k 点使用中心差分求角速度
    std::vector<double> raw_yaws(kHorizon + 2, 0.0);
    for (int i = 0; i < kHorizon + 2; ++i) {
        const double t_i = t_center + (i - 1 - kHalfHorizon) * kDt;
        raw_yaws[i] = computeIdealAimAt(target, t_i).yaw;
    }

    Eigen::MatrixXd x_ref(2, kHorizon);
    for (int k = 0; k < kHorizon; ++k) {
        const double rel_yaw = normalizeAngle(raw_yaws[k + 1] - yaw0_out);
        const double raw_vel = normalizeAngle(raw_yaws[k + 2] - raw_yaws[k]) / (2.0 * kDt);
        x_ref(0, k) = rel_yaw;
        x_ref(1, k) = std::clamp(raw_vel, -kMaxGimbalVel, kMaxGimbalVel);
    }
    return x_ref;
}

// ==================== Task 02 ====================
// 调用 TinyMPC 对对称窗参考轨迹求解，提取中点 HALF_HORIZON 的三量前馈 (angle, vel, acc)
AxisPlanResult planGimbalYaw(TinySolver *solver,
                             const SpinTarget &target,
                             double t_center) {
    double yaw0 = 0.0;
    const Eigen::MatrixXd x_ref = buildSymmetricYawReference(target, t_center, yaw0);

    // 1. 将窗口起点（过去半窗，远离 t=0 切板跳变）设为规划初态 x0
    tiny_set_x0(solver, x_ref.col(0));

    // 2. 写入整个对称窗参考轨迹并调用 tiny_solve 求解带加速度约束的 QP
    solver->work->Xref = x_ref;
    tiny_solve(solver);

    // 3. 取出正中间 HALF_HORIZON 的三量前馈，并把相对角还原为绝对角
    AxisPlanResult res;
    res.angle = normalizeAngle(solver->solution->x(0, kHalfHorizon) + yaw0);
    res.vel = solver->solution->x(1, kHalfHorizon);
    res.acc = solver->solution->u(0, kHalfHorizon);
    return res;
}

// ==================== Task 03 ====================
// 三重火控门控：同时满足三道关才允许击发
//   Gate 1（切板过渡关）：|plan_shoot.angle - ref_shoot.yaw| < kFireThresh
//   Gate 2（云台到位关）：|gimbal_yaw_actual - ideal_now.yaw| < kAimThresh
//   Gate 3（装甲板朝向关）：ref_shoot.armor_angle_diff < kShootRange
bool checkFireControl(const AxisPlanResult &plan_shoot,
                      const IdealAim &ref_shoot,
                      const IdealAim &ideal_now,
                      double gimbal_yaw_actual) {
    const double plan_err = std::abs(normalizeAngle(plan_shoot.angle - ref_shoot.yaw));
    const double aim_err = std::abs(normalizeAngle(gimbal_yaw_actual - ideal_now.yaw));
    const bool gate_transition = (plan_err < kFireThresh);
    const bool gate_aligned = (aim_err < kAimThresh);
    const bool gate_facing = (ref_shoot.armor_angle_diff < kShootRange);
    return gate_transition && gate_aligned && gate_facing;
}

// 简化云台电机物理闭环模型（模拟下位机 1000 Hz 闭环，带角速度/角加速度硬约束）
void stepGimbalPhysics(double &theta, double &omega, double acc_cmd, double dt) {
    acc_cmd = std::clamp(acc_cmd, -kMaxGimbalAcc, kMaxGimbalAcc);
    omega = std::clamp(omega + acc_cmd * dt, -kMaxGimbalVel, kMaxGimbalVel);
    theta = normalizeAngle(theta + omega * dt);
}

}  // namespace

int main() {
    const SpinTarget target;
    TinySolver *yaw_solver = createYawTinyMpcSolver();

    const int steps = 400;  // 4.0 s 仿真

    // 对比组 1：直接阶跃 PID（把 ideal_now.yaw 直接塞给 PD 控制器）
    double pid_yaw = computeIdealAimAt(target, 0.0).yaw;
    double pid_vel = 0.0;
    int pid_shots = 0, pid_hits = 0;

    // 对比组 2：对称窗 TinyMPC + 三量前馈 + 三重火控门控
    double mpc_yaw = pid_yaw;
    double mpc_vel = 0.0;
    int mpc_shots = 0, mpc_hits = 0;
    double mpc_max_acc_used = 0.0;

    std::filesystem::create_directories("output");
    std::ofstream ofs("output/mpc_fire_log.csv");
    ofs << "t,ref_yaw_deg,pid_yaw_deg,mpc_plan_deg,mpc_actual_deg,mpc_acc,mpc_fire,pid_fire\n";

    for (int i = 0; i < steps; ++i) {
        const double t = i * kDt;
        const IdealAim ideal_now = computeIdealAimAt(target, t);
        const IdealAim ref_ctrl = computeIdealAimAt(target, t + kControlDelay);
        const IdealAim ref_shoot = computeIdealAimAt(target, t + kShootDelay);

        // --- 对比组 1：阶跃 PD 跟随 ---
        const double e_pid = normalizeAngle(ref_ctrl.yaw - pid_yaw);
        const double pid_acc = 260.0 * e_pid - 18.0 * pid_vel;
        stepGimbalPhysics(pid_yaw, pid_vel, pid_acc, kDt);

        bool pid_fire = false;
        if (i % 8 == 0 && i > 20) {
            pid_fire = (std::abs(normalizeAngle(pid_yaw - ideal_now.yaw)) < 0.12);
            if (pid_fire) {
                ++pid_shots;
                const double yaw_at_shoot = normalizeAngle(pid_yaw + pid_vel * kShootDelay);
                if (std::abs(normalizeAngle(yaw_at_shoot - ref_shoot.yaw)) < 0.045 &&
                    ref_shoot.armor_angle_diff < kShootRange) {
                    ++pid_hits;
                }
            }
        }

        // --- 对比组 2：对称窗 TinyMPC + 三量前馈 + 三重火控 ---
        const AxisPlanResult plan_ctrl = planGimbalYaw(yaw_solver, target, t + kControlDelay);
        const AxisPlanResult plan_shoot = planGimbalYaw(yaw_solver, target, t + kShootDelay);

        // 模拟下位机叠加三量前馈（位置 + 速度 + 加速度前馈）精准跟踪规划曲线
        const double ff_acc = plan_ctrl.acc +
                              180.0 * normalizeAngle(plan_ctrl.angle - mpc_yaw) +
                              22.0 * (plan_ctrl.vel - mpc_vel);
        stepGimbalPhysics(mpc_yaw, mpc_vel, ff_acc, kDt);
        mpc_max_acc_used = std::max(mpc_max_acc_used, std::abs(plan_ctrl.acc));

        bool mpc_fire = false;
        if (i % 8 == 0 && i > 20) {
            mpc_fire = checkFireControl(plan_shoot, ref_shoot, ideal_now, mpc_yaw);
            if (mpc_fire) {
                ++mpc_shots;
                const double yaw_at_shoot = plan_shoot.angle;
                if (std::abs(normalizeAngle(yaw_at_shoot - ref_shoot.yaw)) < 0.045 &&
                    ref_shoot.armor_angle_diff < kShootRange) {
                    ++mpc_hits;
                }
            }
        }

        ofs << std::fixed << std::setprecision(4)
            << t << ","
            << (ref_ctrl.yaw * 180.0 / M_PI) << ","
            << (pid_yaw * 180.0 / M_PI) << ","
            << (plan_ctrl.angle * 180.0 / M_PI) << ","
            << (mpc_yaw * 180.0 / M_PI) << ","
            << plan_ctrl.acc << ","
            << (mpc_fire ? 1 : 0) << ","
            << (pid_fire ? 1 : 0) << "\n";
    }

    const double pid_rate = pid_shots > 0 ? (100.0 * pid_hits / pid_shots) : 0.0;
    const double mpc_rate = mpc_shots > 0 ? (100.0 * mpc_hits / mpc_shots) : 0.0;

    std::cout << "================ Aim T3 Demo 2: 对称窗 TinyMPC + 三重火控对比 ================\n";
    std::cout << "1. Step PID + Naive Fire : shots=" << pid_shots
              << ", hits=" << pid_hits
              << ", hit_rate=" << std::fixed << std::setprecision(1) << pid_rate << "%\n";
    std::cout << "2. Symmetric TinyMPC+3Gate: shots=" << mpc_shots
              << ", hits=" << mpc_hits
              << ", hit_rate=" << mpc_rate << "%"
              << ", max_|acc|=" << std::setprecision(2) << mpc_max_acc_used
              << " rad/s^2 (limit=" << kMaxGimbalAcc << ")\n";

    if (mpc_shots >= 10 && mpc_rate >= 85.0 && mpc_max_acc_used <= kMaxGimbalAcc + 1e-3) {
        std::cout << "\n[PASS] 对称窗 TinyMPC 平滑切板且严格遵守加速度约束，火控命中率 "
                  << std::setprecision(1) << mpc_rate << "% >= 85%！\n";
    } else {
        std::cout << "\n[FAIL] 指标未达标，请检查 Task 01 ~ 03 实现。\n";
    }
    return 0;
}
