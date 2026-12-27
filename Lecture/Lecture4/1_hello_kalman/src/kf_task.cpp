// Tutorial 4 课堂练习模板：6 维匀速目标卡尔曼滤波（Kalman Filter）
// 状态向量 x = [x, y, z, vx, vy, vz]^T（6 维：三维位置 + 三维速度）
// 观测向量 z = [x, y, z]^T            （3 维：仅能直接测到位置）
//
// 请按下方 Task 01 ~ Task 04 提示补全代码，然后在 1_hello_kalman/ 目录下编译运行：
//   cmake -B build && make -C build
//   ./build/kf_task
//   python3 scripts/plot_kf.py

#include <Eigen/Dense>  // 提供矩阵、向量运算（Matrix, Vector, Identity, inverse 等）
#include <cmath>        // 提供 std::sqrt 等数学函数
#include <filesystem>   // 提供创建输出目录 create_directories
#include <fstream>      // 提供写 CSV 日志文件 std::ofstream
#include <iomanip>      // 提供小数位格式控制 std::setprecision
#include <iostream>     // 提供终端打印 std::cout
#include <random>       // 提供高斯白噪声生成器（模拟传感器测量噪声）
#include <string>       // 提供字符串与命令行参数解析

#include "kf_config.hpp"  // 定义 KfParams 参数结构体与 loadParams()（从 config/kf_params.yaml 读取）

// 6 维匀速卡尔曼滤波器类
class KalmanFilter6D {
public:
    // 为常用固定维度 Eigen 矩阵/向量起简短别名，方便阅读
    using Vector6d   = Eigen::Matrix<double, 6, 1>;  // 6x1 状态向量
    using Matrix6d   = Eigen::Matrix<double, 6, 6>;  // 6x6 矩阵（F, P, Q）
    using Vector3d   = Eigen::Vector3d;              // 3x1 观测/位置向量
    using Matrix3d   = Eigen::Matrix3d;              // 3x3 矩阵（R, S）
    using Matrix3x6d = Eigen::Matrix<double, 3, 6>;  // 3x6 观测矩阵 H
    using Matrix6x3d = Eigen::Matrix<double, 6, 3>;  // 6x3 卡尔曼增益 K

    // 用第一帧观测位置与参数初始化滤波器
    void init(const Vector3d &init_pos, const KfParams &params) {
        // 1. 初始化状态向量 x_：前 3 维填初始位置，后 3 维初始速度设为 0
        x_.setZero();
        x_.head<3>() = init_pos;  // head<3>() 取出前 3 个元素 [x, y, z]

        // 2. 初始化协方差矩阵 P_（对角阵：前 3 个位置方差，后 3 个速度方差）
        P_.setZero();
        P_.diagonal() << params.P_pos, params.P_pos, params.P_pos,
                         params.P_vel, params.P_vel, params.P_vel;

        // 3. 设置过程噪声矩阵 Q_（对角阵，表示现实运动偏离匀速模型的程度）
        Q_.setZero();
        Q_.diagonal() << params.Q_pos, params.Q_pos, params.Q_pos,
                         params.Q_vel, params.Q_vel, params.Q_vel;

        // 4. 设置测量噪声矩阵 R_（3x3 对角阵，表示单帧观测的抖动方差）
        R_ = Matrix3d::Identity() * params.R_pos;

        // ==================== Task 01 ====================
        // 构造 3x6 观测矩阵 H_：只能测到前 3 维位置 [x, y, z]，测不到后 3 维速度
        // 提示：H_ = [I_3, 0_3]，可以用 H_.block<3, 3>(0, 0) 取出左上角 3x3 子块
        H_.setZero();
        H_.block<3,3>(0,0)=Matrix3d::Identity();
        // TODO: 将 H_ 左上角 3x3 设为单位阵 Matrix3d::Identity()
    }

    // ==================== Task 02 ====================
    // 预测步（Predict）：按匀速模型外推 dt 秒后的状态与协方差
    //   1) 构造 6x6 转移矩阵 F：x += vx*dt, y += vy*dt, z += vz*dt
    //   2) 先验状态预测：x_ = F * x_
    //   3) 先验协方差预测：P_ = F * P_ * F^T + Q_ * dt
    void predict(double dt) {
        Matrix6d F = Matrix6d::Identity();  // 先构造 6x6 单位阵
        // TODO: 填写 F(0, 3), F(1, 4), F(2, 5) 为 dt
        // TODO: 更新 x_ 和 P_（注意转置用 F.transpose()）
        F(0,3)=dt;F(1,4)=dt;F(2,5)=dt;
        x_=F*x_;
        P_=F*P_*F.transpose()+Q_*dt;
    }

    // ==================== Task 03 ====================
    // 更新步（Update）：融合新一帧位置观测 z，并返回本帧 NIS 指标
    //   1) 新息（残差）：     y = z - H_ * x_
    //   2) 新息协方差：       S = H_ * P_ * H_^T + R_
    //   3) 卡尔曼增益：       K = P_ * H_^T * S.inverse()
    //   4) 后验状态更新：     x_ = x_ + K * y
    //   5) 后验协方差更新：   P_ = (I - K * H_) * P_
    //   6) 计算并返回 NIS：   nis = y^T * S.inverse() * y
    double update(const Vector3d &z) {
        // TODO: 按上面 6 行公式补全更新步
        auto y=z-H_*x_;
        auto S=H_*P_*H_.transpose+R_;
        .
        01
14          return 0.0;
    }

    // ==================== Task 04 ====================
    // 提前量预测：返回未来 horizon 秒后的预测位置 p + v * horizon
    // 提示：x_.head<3>() 是当前估计位置，x_.tail<3>() 是当前估计速度
    Vector3d predictFuturePosition(double horizon) const {
        // TODO: 返回未来 horizon 秒后的 3D 位置
        (void)horizon;
        return x_.head<3>();
    }

    // 只读访问当前 6 维状态估计
    const Vector6d &state() const { return x_; }

private:
    Vector6d   x_ = Vector6d::Zero();      // 状态估计 [x, y, z, vx, vy, vz]^T
    Matrix6d   P_ = Matrix6d::Identity();  // 状态协方差矩阵（不确定度）
    Matrix6d   Q_ = Matrix6d::Identity();  // 过程噪声协方差
    Matrix3d   R_ = Matrix3d::Identity();  // 测量噪声协方差
    Matrix3x6d H_ = Matrix3x6d::Zero();    // 观测矩阵
};

// 生成仿真真值轨迹（0~2s 匀速；2~3.5s 急转反向；3.5~6s 再次匀速）
void groundTruth(double t, Eigen::Vector3d &pos, Eigen::Vector3d &vel) {
    if (t < 2.0) {
        vel << 1.5, 0.6, 0.0;
        pos << 3.0 + 1.5 * t, -0.5 + 0.6 * t, 0.35;
    } else if (t < 3.5) {
        double dt_seg = t - 2.0;
        vel << -1.2, 0.8, 0.0;
        pos << 6.0 - 1.2 * dt_seg, 0.7 + 0.8 * dt_seg, 0.35;
    } else {
        double dt_seg = t - 3.5;
        vel << 1.0, -0.9, 0.0;
        pos << 4.2 + 1.0 * dt_seg, 1.9 - 0.9 * dt_seg, 0.35;
    }
}

int main(int argc, char **argv) {
    // 1. 加载默认参数，并解析可选命令行缩放系数（方便现场调参对比）
    KfParams params = loadParams("config/kf_params.yaml");  // 从 YAML 读取参数，改完不用重新编译
    std::string out_path = "output/kf_log.csv";
    double q_scale = 1.0;  // --q_scale：整体放大或缩小 Q
    double r_scale = 1.0;  // --r_scale：整体放大或缩小 R

    for (int i = 1; i + 1 < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--q_scale")      q_scale = std::stod(argv[++i]);
        else if (arg == "--r_scale") r_scale = std::stod(argv[++i]);
        else if (arg == "--out")     out_path = argv[++i];
    }
    params.Q_pos *= q_scale;
    params.Q_vel *= q_scale;
    params.R_pos *= r_scale;

    // 2. 打开 CSV 输出文件，并准备模拟传感器测量噪声的高斯随机数
    std::filesystem::create_directories(std::filesystem::path(out_path).parent_path());
    std::ofstream csv(out_path);
    csv << "t,true_x,true_y,true_z,true_vx,true_vy,meas_valid,meas_x,meas_y,meas_z,"
           "raw_vx,est_x,est_y,est_z,est_vx,est_vy,pred_x,pred_y,nis\n";

    std::mt19937 rng(42);                              // 固定随机种子，保证每次结果可复现
    std::normal_distribution<double> nx(0.0, 0.045);   // x 方向测量噪声（标准差 4.5 cm）
    std::normal_distribution<double> ny(0.0, 0.035);   // y 方向测量噪声（标准差 3.5 cm）
    std::normal_distribution<double> nz(0.0, 0.020);   // z 方向测量噪声（标准差 2.0 cm）

    // 3. 仿真主循环：100 Hz（dt = 0.01 s），共运行 600 帧（6 秒）
    const double dt = 0.01;
    const int total_steps = 600;
    KalmanFilter6D kf;

    Eigen::Vector3d prev_meas = Eigen::Vector3d::Zero();
    bool has_prev_meas = false;
    double pos_err2 = 0.0, vel_err2 = 0.0, meas_err2 = 0.0;
    int valid_cnt = 0;

    for (int step = 0; step < total_steps; ++step) {
        double t = step * dt;
        Eigen::Vector3d true_pos, true_vel;
        groundTruth(t, true_pos, true_vel);

        // 模拟 4.40s ~ 4.75s 短暂遮挡（35 帧无观测，用来验证 KF 纯预测外推能力）
        bool occluded = (t >= 4.40 && t < 4.75);
        Eigen::Vector3d meas = true_pos + Eigen::Vector3d(nx(rng), ny(rng), nz(rng));

        // 核心滤波流程：第 0 帧初始化；之后每帧先 Predict，没被遮挡再 Update
        double nis = 0.0;
        if (step == 0) {
            kf.init(meas, params);
        } else {
            kf.predict(dt);
            if (!occluded) {
                nis = kf.update(meas);
            }
        }

        // 计算「直接相邻帧差分求速度」作为反面教材对比（噪声极大）
        double raw_vx = 0.0;
        if (!occluded) {
            if (has_prev_meas) raw_vx = (meas.x() - prev_meas.x()) / dt;
            prev_meas = meas;
            has_prev_meas = true;
            meas_err2 += (meas - true_pos).squaredNorm();
            valid_cnt++;
        } else {
            has_prev_meas = false;
        }

        // 记录估计值、提前量预测位置与均方误差
        const auto &x_est = kf.state();
        Eigen::Vector3d pred_pos = kf.predictFuturePosition(params.predict_horizon);
        pos_err2 += (x_est.head<3>() - true_pos).squaredNorm();
        vel_err2 += (x_est.tail<3>() - true_vel).squaredNorm();

        // 写入一行 CSV 日志供 scripts/plot_kf.py 绘图
        csv << std::fixed << std::setprecision(5)
            << t << "," << true_pos.x() << "," << true_pos.y() << "," << true_pos.z() << ","
            << true_vel.x() << "," << true_vel.y() << "," << (occluded ? 0 : 1) << ","
            << meas.x() << "," << meas.y() << "," << meas.z() << "," << raw_vx << ","
            << x_est(0) << "," << x_est(1) << "," << x_est(2) << ","
            << x_est(3) << "," << x_est(4) << "," << pred_pos.x() << "," << pred_pos.y() << ","
            << nis << "\n";
    }

    // 4. 打印均方根误差（RMSE），直观对比「原始带噪观测」与「KF 滤波估计」
    std::cout << "[KF Task] q_scale=" << q_scale << " r_scale=" << r_scale << "\n"
              << "  Raw Meas Pos RMSE : " << std::sqrt(meas_err2 / valid_cnt) << " m\n"
              << "  KF Est   Pos RMSE : " << std::sqrt(pos_err2 / total_steps) << " m\n"
              << "  KF Est   Vel RMSE : " << std::sqrt(vel_err2 / total_steps) << " m/s\n"
              << "  Saved log -> " << out_path << "\n";
    return 0;
}
