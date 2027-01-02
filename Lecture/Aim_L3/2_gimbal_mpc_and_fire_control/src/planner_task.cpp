// ============================================================================
// Aim T3 例程 2：对称时间窗 TinyMPC 云台轨迹规划 + 三重火控（学生练习模板）
// 请依次补全下方 Task 01 ~ Task 03，使命中率 >= 85% 并输出 [PASS]。
// ============================================================================

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

#include "tinympc/tiny_api.hpp"  // 随工程自带在 third_party/tinympc/，仅依赖 Eigen3

constexpr double kControlDelay = 0.02;
constexpr double kShootDelay   = 0.06;
constexpr double kMaxAcc       = 35.0;
constexpr double kMaxVel       = 8.0;
constexpr double kFireThresh   = 0.035;
constexpr double kAimThresh    = 0.045;
constexpr double kShootRange   = 0.55;

constexpr int    kHorizon      = 41;
constexpr int    kHalfHorizon  = kHorizon / 2;
constexpr double kDt           = 0.01;

double normalizeAngle(double a) {
    while (a >  M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

struct IdealAim { double yaw; double angle_diff; };
struct AxisPlan { double angle = 0.0; double vel = 0.0; double acc = 0.0; };

IdealAim idealAimAt(double t) {
    const double cx = 3.2, cy = 0.25 * t;
    IdealAim best{0.0, 1e9};
    for (int id = 0; id < 4; ++id) {
        const double r = (id % 2 == 0) ? 0.26 : 0.22;
        const double a_yaw = normalizeAngle(4.2 * t + id * M_PI_2);
        const double px = cx - r * std::cos(a_yaw);
        const double py = cy - r * std::sin(a_yaw);
        const double yaw = std::atan2(py, px);
        const double diff = std::abs(normalizeAngle(a_yaw - yaw));
        if (diff < best.angle_diff) best = {yaw, diff};
    }
    return best;
}

// TinyMPC 初始化（已为你写好：模型 A/B、权重 Q/R 与加速度硬约束）
TinySolver *createYawSolver() {
    Eigen::MatrixXd A(2, 2); A << 1.0, kDt, 0.0, 1.0;
    Eigen::MatrixXd B(2, 1); B << 0.5 * kDt * kDt, kDt;
    Eigen::VectorXd f = Eigen::VectorXd::Zero(2);
    Eigen::Vector2d Q_vec(2.0e6, 0.0);
    Eigen::Matrix<double, 1, 1> R_vec(1.0);

    TinySolver *solver = nullptr;
    tiny_setup(&solver, A, B, f, Q_vec.asDiagonal(), R_vec.asDiagonal(),
               1.0, 2, 1, kHorizon, 0);

    Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, kHorizon,     -1e17);
    Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, kHorizon,      1e17);
    Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, kHorizon - 1, -kMaxAcc);
    Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, kHorizon - 1,  kMaxAcc);
    tiny_set_bound_constraints(solver, x_min, x_max, u_min, u_max);
    solver->settings->max_iter = 20;
    return solver;
}

// ==================== Task 01 ====================
// 构建对称时间窗 [-kHalfHorizon*kDt, +kHalfHorizon*kDt] 参考轨迹 (2 x kHorizon)：
//   1. 记录中心点基准角 yaw0_out = idealAimAt(t_center).yaw
//   2. 采样 kHorizon + 2 个点，用中心差分求参考角速度并 clamp 到 [-kMaxVel, kMaxVel]
Eigen::MatrixXd buildSymmetricYawReference(double t_center, double &yaw0_out) {
    yaw0_out = idealAimAt(t_center).yaw;
    // TODO: 补全对称时间窗采样与中心差分
    return Eigen::MatrixXd::Zero(2, kHorizon);
}

// ==================== Task 02 ====================
// 调用 TinyMPC 求解器：
//   1. tiny_set_x0(solver, x_ref.col(0));
//   2. solver->work->Xref = x_ref;
//   3. tiny_solve(solver);
//   4. 从 solver->solution->x / u 取出中点 kHalfHorizon 的三量前馈，并还原绝对角 (+ yaw0)
AxisPlan planGimbalYaw(TinySolver *solver, double t_center) {
    double yaw0 = 0.0;
    Eigen::MatrixXd x_ref = buildSymmetricYawReference(t_center, yaw0);
    (void)solver; (void)x_ref;
    // TODO: 调用 TinyMPC 接口并提取中点输出
    return {yaw0, 0.0, 0.0};
}

// ==================== Task 03 ====================
// 同时满足三道火控门控才允许击发：
//   Gate 1（切板过渡）：|plan_shoot.angle - ref_shoot.yaw| < kFireThresh
//   Gate 2（云台到位）：|gimbal_yaw - ideal_now.yaw|       < kAimThresh
//   Gate 3（板面朝向）：ref_shoot.angle_diff               < kShootRange
bool checkFireControl(const AxisPlan &plan_shoot, const IdealAim &ref_shoot,
                      const IdealAim &ideal_now, double gimbal_yaw) {
    (void)plan_shoot; (void)ref_shoot; (void)ideal_now; (void)gimbal_yaw;
    // TODO: 补全三重火控门控
    return false;
}

void stepGimbal(double &yaw, double &vel, double acc_cmd) {
    acc_cmd = std::clamp(acc_cmd, -kMaxAcc, kMaxAcc);
    vel     = std::clamp(vel + acc_cmd * kDt, -kMaxVel, kMaxVel);
    yaw     = normalizeAngle(yaw + vel * kDt);
}

int main() {
    TinySolver *yaw_solver = createYawSolver();
    double mpc_yaw = idealAimAt(0.0).yaw, mpc_vel = 0.0;
    int mpc_shots = 0, mpc_hits = 0;
    double max_acc_used = 0.0;

    for (int i = 0; i < 400; ++i) {
        double t = i * kDt;
        IdealAim ideal_now = idealAimAt(t);
        IdealAim ref_shoot = idealAimAt(t + kShootDelay);

        AxisPlan plan_ctrl  = planGimbalYaw(yaw_solver, t + kControlDelay);
        AxisPlan plan_shoot = planGimbalYaw(yaw_solver, t + kShootDelay);
        double ff_acc = plan_ctrl.acc + 180.0 * normalizeAngle(plan_ctrl.angle - mpc_yaw)
                                      +  22.0 * (plan_ctrl.vel - mpc_vel);
        stepGimbal(mpc_yaw, mpc_vel, ff_acc);
        max_acc_used = std::max(max_acc_used, std::abs(plan_ctrl.acc));

        if (i % 8 == 0 && i > 20 && checkFireControl(plan_shoot, ref_shoot, ideal_now, mpc_yaw)) {
            ++mpc_shots;
            if (std::abs(normalizeAngle(plan_shoot.angle - ref_shoot.yaw)) < 0.045 && ref_shoot.angle_diff < kShootRange)
                ++mpc_hits;
        }
    }

    double mpc_rate = mpc_shots ? 100.0 * mpc_hits / mpc_shots : 0.0;
    std::cout << "Symmetric TinyMPC + 3-Gate: shots=" << mpc_shots << ", hits=" << mpc_hits
              << ", hit_rate=" << std::fixed << std::setprecision(1) << mpc_rate << "%\n";
    std::cout << ((mpc_shots >= 10 && mpc_rate >= 85.0 && max_acc_used <= kMaxAcc + 1e-3)
                  ? "[PASS] 任务完成！\n"
                  : "[TODO] 请补全 Task 01 ~ 03，使火控命中率 >= 85% 且发射数 >= 10。\n");
    return 0;
}
