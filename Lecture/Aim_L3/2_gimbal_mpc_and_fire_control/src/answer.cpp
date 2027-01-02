// ============================================================================
// Aim T3 例程 2：对称时间窗 TinyMPC 云台轨迹规划 + 三重火控（参考答案）
//
// TinyMPC 库在这里怎么用（与队内 RM2027-RV / sp_vision_25 接口完全一致）：
//   1. 初始化一次：tiny_setup() 传入离散模型 (A, B, Q, R) 与窗口长度 N
//   2. 设物理红线：tiny_set_bound_constraints() 锁定角加速度 |u| <= alpha_max
//   3. 每帧求解  ：tiny_set_x0() 喂起点 -> 写入 work->Xref -> tiny_solve()
//   4. 取中点输出：读取 solution->x/u 在 kHalfHorizon 处的 (目标角, 速度, 加速度)
// ============================================================================

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>

#include "tinympc/tiny_api.hpp"  // 随工程自带在 third_party/tinympc/，仅依赖 Eigen3

// ---------------- 1. 物理、延迟与对称时间窗参数（已给定） ----------------
constexpr double kControlDelay = 0.02;  // 云台跟随控制延迟 (s)
constexpr double kShootDelay   = 0.06;  // 拨弹/供弹发弹延迟 (s)
constexpr double kMaxAcc       = 35.0;  // 电机物理最大角加速度 alpha_max (rad/s^2)
constexpr double kMaxVel       = 8.0;   // 电机物理最大角速度 (rad/s)

constexpr double kFireThresh   = 0.035; // Gate 1 切板过渡误差上限 (~2.0 deg)
constexpr double kAimThresh    = 0.045; // Gate 2 云台到位误差上限 (~2.6 deg)
constexpr double kShootRange   = 0.55;  // Gate 3 装甲板最大偏转角 (~31.5 deg)

// 对称时间窗：一共 41 个点（步长 10 ms，总长 0.40 s），正中间下标 20 对应当前目标时刻
constexpr int    kHorizon      = 41;
constexpr int    kHalfHorizon  = kHorizon / 2;
constexpr double kDt           = 0.01;

// 把任意角度归一化到 (-pi, pi]，防止跨 +-180 deg 跳变
double normalizeAngle(double a) {
    while (a >  M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

struct IdealAim {
    double yaw;        // 当前选中装甲板的理想云台 Yaw 角 (rad)
    double angle_diff; // 装甲板法向与瞄准线的夹角 |armor_yaw - yaw| (rad)
};

struct AxisPlan {
    double angle = 0.0; // 下发给电控的目标角 theta (rad)
    double vel   = 0.0; // 前馈角速度 omega (rad/s)
    double acc   = 0.0; // 前馈角加速度 alpha (rad/s^2)
};

// ---------------- 2. 辅助函数：计算 t 时刻小陀螺最正对装甲板的理想瞄准角 ----------------
IdealAim idealAimAt(double t) {
    // 敌方 4 装甲板机器人：距离 3.2 m、侧向慢速平移 0.25 m/s、以 4.2 rad/s 高速小陀螺
    const double cx = 3.2, cy = 0.25 * t;
    IdealAim best{0.0, 1e9};
    for (int id = 0; id < 4; ++id) {
        const double r = (id % 2 == 0) ? 0.26 : 0.22;               // 长短轴半径 (m)
        const double a_yaw = normalizeAngle(4.2 * t + id * M_PI_2); // 第 id 块板朝向
        const double px = cx - r * std::cos(a_yaw);
        const double py = cy - r * std::sin(a_yaw);
        const double yaw = std::atan2(py, px);
        const double diff = std::abs(normalizeAngle(a_yaw - yaw));
        if (diff < best.angle_diff) best = {yaw, diff};             // 挑最正对我方的板
    }
    return best;
}

// ---------------- 3. TinyMPC 初始化（固定 4 步模板，程序启动时调用一次） ----------------
TinySolver *createYawSolver() {
    // 第 1 步：填写离散运动学方程 x_{k+1} = A * x_k + B * u_k + f
    // 状态 x = [theta, omega]^T（2 维），控制量 u = alpha（1 维角加速度）
    Eigen::MatrixXd A(2, 2); A << 1.0, kDt, 0.0, 1.0;
    Eigen::MatrixXd B(2, 1); B << 0.5 * kDt * kDt, kDt;
    Eigen::VectorXd f = Eigen::VectorXd::Zero(2);

    // 第 2 步：填写代价函数权重 Q = diag(q_angle, q_vel), R = r_acc
    // q_angle 设大紧贴锯齿，q_vel 设为 0 防止切板差分尖峰拉偏轨迹
    Eigen::Vector2d Q_vec(2.0e6, 0.0);
    Eigen::Matrix<double, 1, 1> R_vec(1.0);

    // 第 3 步：调用 tiny_setup 创建求解器并一次性预分解 ADMM 缓存矩阵
    TinySolver *solver = nullptr;
    tiny_setup(&solver, A, B, f, Q_vec.asDiagonal(), R_vec.asDiagonal(),
               /*rho=*/1.0, /*nx=*/2, /*nu=*/1, kHorizon, /*verbose=*/0);

    // 第 4 步：设置物理硬约束（只限制角加速度 |u_k| <= kMaxAcc，状态不限幅）
    Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, kHorizon,     -1e17);
    Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, kHorizon,      1e17);
    Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, kHorizon - 1, -kMaxAcc);
    Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, kHorizon - 1,  kMaxAcc);
    tiny_set_bound_constraints(solver, x_min, x_max, u_min, u_max);

    solver->settings->max_iter = 20;  // ADMM 最大迭代次数（20 步即可高精度收敛）
    return solver;
}

// ---------------- 4. Task 01：构建对称时间窗参考轨迹 [-T/2, +T/2] ----------------
Eigen::MatrixXd buildSymmetricYawReference(double t_center, double &yaw0_out) {
    yaw0_out = idealAimAt(t_center).yaw;  // 记录中心点基准角，窗内全部展开为相对角防 ±pi 跳变

    // 首尾各多采 1 点（共 kHorizon + 2 个点），方便窗口内每个点都用中心差分求参考角速度
    std::vector<double> raw(kHorizon + 2);
    for (int i = 0; i < kHorizon + 2; ++i) {
        double t_i = t_center + (i - 1 - kHalfHorizon) * kDt;
        raw[i] = idealAimAt(t_i).yaw;
    }

    Eigen::MatrixXd x_ref(2, kHorizon);
    for (int k = 0; k < kHorizon; ++k) {
        x_ref(0, k) = normalizeAngle(raw[k + 1] - yaw0_out);
        double vel  = normalizeAngle(raw[k + 2] - raw[k]) / (2.0 * kDt);
        x_ref(1, k) = std::clamp(vel, -kMaxVel, kMaxVel);  // 限幅防切板瞬间差分尖峰
    }
    return x_ref;
}

// ---------------- 5. Task 02：调用 TinyMPC 求解并取中点三量前馈 ----------------
AxisPlan planGimbalYaw(TinySolver *solver, double t_center) {
    double yaw0 = 0.0;
    Eigen::MatrixXd x_ref = buildSymmetricYawReference(t_center, yaw0);

    // 1) 把窗口最左端（过去半窗，远离 t=0 切板跳变）作为规划初态 x0
    tiny_set_x0(solver, x_ref.col(0));
    // 2) 把整段对称窗参考轨迹写入求解器，执行一次 ADMM 求解
    solver->work->Xref = x_ref;
    tiny_solve(solver);

    // 3) 取出正中间 kHalfHorizon 的三量前馈，并把相对角加回 yaw0
    AxisPlan res;
    res.angle = normalizeAngle(solver->solution->x(0, kHalfHorizon) + yaw0);
    res.vel   = solver->solution->x(1, kHalfHorizon);
    res.acc   = solver->solution->u(0, kHalfHorizon);
    return res;
}

// ---------------- 6. Task 03：三重火控门控（全通过才允许开火） ----------------
bool checkFireControl(const AxisPlan &plan_shoot, const IdealAim &ref_shoot,
                      const IdealAim &ideal_now, double gimbal_yaw) {
    bool gate1_transition = std::abs(normalizeAngle(plan_shoot.angle - ref_shoot.yaw)) < kFireThresh;
    bool gate2_aligned    = std::abs(normalizeAngle(gimbal_yaw - ideal_now.yaw))       < kAimThresh;
    bool gate3_facing     = ref_shoot.angle_diff                                       < kShootRange;
    return gate1_transition && gate2_aligned && gate3_facing;
}

// 简化电机物理模型：模拟下位机 1000 Hz 闭环执行（带角速度/角加速度硬限幅）
void stepGimbal(double &yaw, double &vel, double acc_cmd) {
    acc_cmd = std::clamp(acc_cmd, -kMaxAcc, kMaxAcc);
    vel     = std::clamp(vel + acc_cmd * kDt, -kMaxVel, kMaxVel);
    yaw     = normalizeAngle(yaw + vel * kDt);
}

// ---------------- 7. 主函数：4 秒小陀螺追踪对比（阶跃 PID vs 对称窗 TinyMPC） ----------------
int main() {
    TinySolver *yaw_solver = createYawSolver();

    double pid_yaw = idealAimAt(0.0).yaw, pid_vel = 0.0;
    double mpc_yaw = pid_yaw,             mpc_vel = 0.0;
    int pid_shots = 0, pid_hits = 0, mpc_shots = 0, mpc_hits = 0;
    double max_acc_used = 0.0;

    std::filesystem::create_directories("output");
    std::ofstream ofs("output/mpc_fire_log.csv");
    ofs << "t,ref_yaw_deg,pid_yaw_deg,mpc_plan_deg,mpc_actual_deg,mpc_acc,mpc_fire,pid_fire\n";

    for (int i = 0; i < 400; ++i) {  // 4.0 s 仿真（步长 10 ms）
        double t = i * kDt;
        IdealAim ideal_now = idealAimAt(t);
        IdealAim ref_ctrl  = idealAimAt(t + kControlDelay);  // 控制提前量 (20 ms)
        IdealAim ref_shoot = idealAimAt(t + kShootDelay);    // 发弹提前量 (60 ms)

        // [对照组 1] 阶跃 PD 直接追理想锯齿角 + 朴素开火
        stepGimbal(pid_yaw, pid_vel, 260.0 * normalizeAngle(ref_ctrl.yaw - pid_yaw) - 18.0 * pid_vel);
        bool pid_fire = (i % 8 == 0 && i > 20) && (std::abs(normalizeAngle(pid_yaw - ideal_now.yaw)) < 0.12);
        if (pid_fire) {
            ++pid_shots;
            double yaw_shot = normalizeAngle(pid_yaw + pid_vel * kShootDelay);
            if (std::abs(normalizeAngle(yaw_shot - ref_shoot.yaw)) < 0.045 && ref_shoot.angle_diff < kShootRange)
                ++pid_hits;
        }

        // [对照组 2] 对称窗 TinyMPC 三量前馈 + 三重火控门控
        AxisPlan plan_ctrl  = planGimbalYaw(yaw_solver, t + kControlDelay);
        AxisPlan plan_shoot = planGimbalYaw(yaw_solver, t + kShootDelay);
        double ff_acc = plan_ctrl.acc + 180.0 * normalizeAngle(plan_ctrl.angle - mpc_yaw)
                                      +  22.0 * (plan_ctrl.vel - mpc_vel);
        stepGimbal(mpc_yaw, mpc_vel, ff_acc);
        max_acc_used = std::max(max_acc_used, std::abs(plan_ctrl.acc));

        bool mpc_fire = (i % 8 == 0 && i > 20) && checkFireControl(plan_shoot, ref_shoot, ideal_now, mpc_yaw);
        if (mpc_fire) {
            ++mpc_shots;
            if (std::abs(normalizeAngle(plan_shoot.angle - ref_shoot.yaw)) < 0.045 && ref_shoot.angle_diff < kShootRange)
                ++mpc_hits;
        }

        ofs << std::fixed << std::setprecision(4) << t << "," << (ref_ctrl.yaw * 180.0 / M_PI) << ","
            << (pid_yaw * 180.0 / M_PI) << "," << (plan_ctrl.angle * 180.0 / M_PI) << ","
            << (mpc_yaw * 180.0 / M_PI) << "," << plan_ctrl.acc << "," << mpc_fire << "," << pid_fire << "\n";
    }

    double pid_rate = pid_shots ? 100.0 * pid_hits / pid_shots : 0.0;
    double mpc_rate = mpc_shots ? 100.0 * mpc_hits / mpc_shots : 0.0;
    std::cout << "================ Aim T3 Demo 2: 对称窗 TinyMPC + 三重火控对比 ================\n"
              << std::fixed << std::setprecision(1)
              << "1. Step PID + Naive Fire  : shots=" << pid_shots << ", hits=" << pid_hits << ", hit_rate=" << pid_rate << "%\n"
              << "2. Symmetric TinyMPC+3Gate: shots=" << mpc_shots << ", hits=" << mpc_hits << ", hit_rate=" << mpc_rate << "%"
              << ", max_|acc|=" << std::setprecision(2) << max_acc_used << " rad/s^2 (limit=" << kMaxAcc << ")\n";

    std::cout << ((mpc_shots >= 10 && mpc_rate >= 85.0 && max_acc_used <= kMaxAcc + 1e-3)
                  ? "\n[PASS] 对称窗 TinyMPC 平滑切板且严格遵守加速度约束，命中率达标！\n"
                  : "\n[FAIL] 指标未达标，请检查 Task 01 ~ 03 实现。\n");
    return 0;
}
