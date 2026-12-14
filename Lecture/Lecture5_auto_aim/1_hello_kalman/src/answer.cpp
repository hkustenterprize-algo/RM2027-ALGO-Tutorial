// 第 5 章 5.3 节 课堂练习参考答案：6 维匀速装甲板卡尔曼滤波（对标 RM2027-RV ArmorQueue）
// 用法（在 build/ 目录下运行）：
//   ./kf_answer                         # 使用 config/kf_params.yaml 默认参数
//   ./kf_answer --q_scale 100           # 将 Q 放大 100 倍（观察抖动）
//   ./kf_answer --q_scale 0.01          # 将 Q 缩小 100 倍（观察急停滞后）
//   ./kf_answer --r_scale 20            # 将 R 放大 20 倍

#include <Eigen/Dense>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <string>

struct KFParams {
    double P_pos = 0.5;
    double P_vel = 20.0;
    double Q_pos = 0.05;
    double Q_vel = 5.0;
    double R_pos = 0.002;
    double predict_horizon = 0.20;
};

static KFParams loadParams(const std::string &path) {
    KFParams p;
    std::ifstream ifs(path);
    if (!ifs.is_open()) return p;
    std::string line;
    while (std::getline(ifs, line)) {
        auto pos = line.find('#');
        if (pos != std::string::npos) line = line.substr(0, pos);
        auto colon = line.find(':');
        if (colon == std::string::npos) continue;
        std::string key = line.substr(0, colon);
        std::string val = line.substr(colon + 1);
        key.erase(0, key.find_first_not_of(" \t"));
        key.erase(key.find_last_not_of(" \t") + 1);
        std::istringstream iss(val);
        double v = 0.0;
        if (!(iss >> v)) continue;
        if (key == "P_pos") p.P_pos = v;
        else if (key == "P_vel") p.P_vel = v;
        else if (key == "Q_pos") p.Q_pos = v;
        else if (key == "Q_vel") p.Q_vel = v;
        else if (key == "R_pos") p.R_pos = v;
        else if (key == "predict_horizon") p.predict_horizon = v;
    }
    return p;
}

class ConstantVelocityKF {
public:
    using Vec6 = Eigen::Matrix<double, 6, 1>;
    using Mat6 = Eigen::Matrix<double, 6, 6>;
    using Vec3 = Eigen::Vector3d;
    using Mat3 = Eigen::Matrix3d;
    using Mat36 = Eigen::Matrix<double, 3, 6>;
    using Mat63 = Eigen::Matrix<double, 6, 3>;

    void init(const Vec3 &init_pos, const KFParams &params) {
        x_.setZero();
        x_.head<3>() = init_pos;

        P_.setZero();
        P_.diagonal() << params.P_pos, params.P_pos, params.P_pos,
                         params.P_vel, params.P_vel, params.P_vel;

        Q_.setZero();
        Q_.diagonal() << params.Q_pos, params.Q_pos, params.Q_pos,
                         params.Q_vel, params.Q_vel, params.Q_vel;

        R_ = Mat3::Identity() * params.R_pos;

        // Task 01：观测矩阵 H（从 6 维状态中取出 3 维位置）
        H_.setZero();
        H_.block<3, 3>(0, 0) = Mat3::Identity();
    }

    // Task 02：预测步（时间更新）
    void predict(double dt) {
        Mat6 F = Mat6::Identity();
        F(0, 3) = dt;
        F(1, 4) = dt;
        F(2, 5) = dt;

        x_ = F * x_;
        P_ = F * P_ * F.transpose() + Q_ * dt;
    }

    // Task 03：更新步（测量更新）并返回本帧 NIS
    double update(const Vec3 &z) {
        Vec3 y = z - H_ * x_;                              // 新息（残差）
        Mat3 S = H_ * P_ * H_.transpose() + R_;            // 新息协方差
        Mat63 K = P_ * H_.transpose() * S.inverse();       // 卡尔曼增益

        x_ = x_ + K * y;
        P_ = (Mat6::Identity() - K * H_) * P_;

        return y.transpose() * S.inverse() * y;            // NIS
    }

    // Task 04：根据当前估计状态，外推 horizon 秒后的预测位置
    Vec3 predictFuturePosition(double horizon) const {
        return x_.head<3>() + x_.tail<3>() * horizon;
    }

    const Vec6 &state() const { return x_; }

private:
    Vec6 x_ = Vec6::Zero();
    Mat6 P_ = Mat6::Identity();
    Mat6 Q_ = Mat6::Identity();
    Mat3 R_ = Mat3::Identity();
    Mat36 H_ = Mat36::Zero();
};

// 生成带变速与短暂遮挡的装甲板真值轨迹
static void groundTruth(double t, Eigen::Vector3d &pos, Eigen::Vector3d &vel) {
    // 0~2s 匀速右前移动；2~3.5s 急转反向；3.5~6s 再次匀速移动
    if (t < 2.0) {
        vel << 1.5, 0.6, 0.0;
        pos << 3.0 + 1.5 * t, -0.5 + 0.6 * t, 0.35;
    } else if (t < 3.5) {
        double tau = t - 2.0;
        vel << -1.2, 0.8, 0.0;
        pos << 6.0 - 1.2 * tau, 0.7 + 0.8 * tau, 0.35;
    } else {
        double tau = t - 3.5;
        vel << 1.0, -0.9, 0.0;
        pos << 4.2 + 1.0 * tau, 1.9 - 0.9 * tau, 0.35;
    }
}

int main(int argc, char **argv) {
    KFParams params = loadParams("../config/kf_params.yaml");
    std::string out_path = "../output/kf_log.csv";
    double q_scale = 1.0;
    double r_scale = 1.0;

    for (int i = 1; i + 1 < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--q_scale") q_scale = std::stod(argv[++i]);
        else if (arg == "--r_scale") r_scale = std::stod(argv[++i]);
        else if (arg == "--out") out_path = argv[++i];
    }
    params.Q_pos *= q_scale;
    params.Q_vel *= q_scale;
    params.R_pos *= r_scale;

    std::filesystem::create_directories(std::filesystem::path(out_path).parent_path());
    std::ofstream ofs(out_path);
    ofs << "t,true_x,true_y,true_z,true_vx,true_vy,meas_valid,meas_x,meas_y,meas_z,"
           "raw_vx,est_x,est_y,est_z,est_vx,est_vy,pred_x,pred_y,nis\n";

    std::mt19937 rng(42);
    std::normal_distribution<double> noise_x(0.0, 0.045);
    std::normal_distribution<double> noise_y(0.0, 0.035);
    std::normal_distribution<double> noise_z(0.0, 0.020);

    const double dt = 0.01;  // 100 Hz
    const int total_steps = 600;
    ConstantVelocityKF kf;

    Eigen::Vector3d prev_meas = Eigen::Vector3d::Zero();
    bool has_prev_meas = false;
    double pos_sq_err = 0.0, vel_sq_err = 0.0, meas_sq_err = 0.0;
    int valid_cnt = 0;

    for (int k = 0; k < total_steps; ++k) {
        double t = k * dt;
        Eigen::Vector3d true_pos, true_vel;
        groundTruth(t, true_pos, true_vel);

        // 模拟 4.4s ~ 4.75s 短暂遮挡（漏检 35 帧，处于匀速段，验证 KF 惯性外推能力）
        bool occluded = (t >= 4.40 && t < 4.75);
        Eigen::Vector3d meas = true_pos + Eigen::Vector3d(noise_x(rng), noise_y(rng), noise_z(rng));

        double nis = 0.0;
        double raw_vx = 0.0;
        if (k == 0) {
            kf.init(meas, params);
        } else {
            kf.predict(dt);
            if (!occluded) {
                nis = kf.update(meas);
            }
        }

        if (!occluded) {
            if (has_prev_meas) raw_vx = (meas.x() - prev_meas.x()) / dt;
            prev_meas = meas;
            has_prev_meas = true;
            meas_sq_err += (meas - true_pos).squaredNorm();
            valid_cnt++;
        } else {
            has_prev_meas = false;
        }

        const auto &st = kf.state();
        Eigen::Vector3d pred = kf.predictFuturePosition(params.predict_horizon);
        pos_sq_err += (st.head<3>() - true_pos).squaredNorm();
        vel_sq_err += (st.tail<3>() - true_vel).squaredNorm();

        ofs << std::fixed << std::setprecision(5)
            << t << "," << true_pos.x() << "," << true_pos.y() << "," << true_pos.z() << ","
            << true_vel.x() << "," << true_vel.y() << ","
            << (occluded ? 0 : 1) << "," << meas.x() << "," << meas.y() << "," << meas.z() << ","
            << raw_vx << "," << st(0) << "," << st(1) << "," << st(2) << ","
            << st(3) << "," << st(4) << "," << pred.x() << "," << pred.y() << "," << nis << "\n";
    }

    std::cout << "[KF Answer] q_scale=" << q_scale << " r_scale=" << r_scale << "\n"
              << "  Raw Meas Pos RMSE : " << std::sqrt(meas_sq_err / valid_cnt) << " m\n"
              << "  KF Est   Pos RMSE : " << std::sqrt(pos_sq_err / total_steps) << " m\n"
              << "  KF Est   Vel RMSE : " << std::sqrt(vel_sq_err / total_steps) << " m/s\n"
              << "  Saved log -> " << out_path << "\n";
    return 0;
}
