// 第 5 章 5.1.3 节 课堂练习模板：6 维匀速装甲板卡尔曼滤波
// 请按下方 Task 01 ~ Task 04 提示补全代码，然后编译运行：
//   mkdir -p build && cd build && cmake .. && make -j
//   ./kf_task
//   python3 ../scripts/plot_kf.py

#include <Eigen/Dense>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <string>

struct KalmanFilterParameters {
    double P_position = 0.5;
    double P_velocity = 20.0;
    double Q_position = 0.05;
    double Q_velocity = 5.0;
    double R_position = 0.002;
    double predict_horizon = 0.20;
};

static KalmanFilterParameters loadParameters(const std::string &file_path) {
    KalmanFilterParameters parameters;
    std::ifstream input_file(file_path);
    if (!input_file.is_open()) return parameters;
    std::string line;
    while (std::getline(input_file, line)) {
        auto comment_position = line.find('#');
        if (comment_position != std::string::npos) line = line.substr(0, comment_position);
        auto colon_position = line.find(':');
        if (colon_position == std::string::npos) continue;
        std::string key = line.substr(0, colon_position);
        std::string value_string = line.substr(colon_position + 1);
        key.erase(0, key.find_first_not_of(" \t"));
        key.erase(key.find_last_not_of(" \t") + 1);
        std::istringstream value_stream(value_string);
        double value = 0.0;
        if (!(value_stream >> value)) continue;
        if (key == "P_pos") parameters.P_position = value;
        else if (key == "P_vel") parameters.P_velocity = value;
        else if (key == "Q_pos") parameters.Q_position = value;
        else if (key == "Q_vel") parameters.Q_velocity = value;
        else if (key == "R_pos") parameters.R_position = value;
        else if (key == "predict_horizon") parameters.predict_horizon = value;
    }
    return parameters;
}

class ConstantVelocityKalmanFilter {
public:
    using Vector6d = Eigen::Matrix<double, 6, 1>;
    using Matrix6d = Eigen::Matrix<double, 6, 6>;
    using Vector3d = Eigen::Vector3d;
    using Matrix3d = Eigen::Matrix3d;
    using Matrix3x6d = Eigen::Matrix<double, 3, 6>;
    using Matrix6x3d = Eigen::Matrix<double, 6, 3>;

    void init(const Vector3d &initial_position, const KalmanFilterParameters &parameters) {
        x_.setZero();
        x_.head<3>() = initial_position;

        P_.setZero();
        P_.diagonal() << parameters.P_position, parameters.P_position, parameters.P_position,
                         parameters.P_velocity, parameters.P_velocity, parameters.P_velocity;

        Q_.setZero();
        Q_.diagonal() << parameters.Q_position, parameters.Q_position, parameters.Q_position,
                         parameters.Q_velocity, parameters.Q_velocity, parameters.Q_velocity;

        R_ = Matrix3d::Identity() * parameters.R_position;

        // ==================== Task 01 ====================
        // 设置观测矩阵 H_（3x6）：相机只能直接观测 3 维位置 [x, y, z]，无法直接观测速度
        H_.setZero();
        // TODO: 将 H_ 左上角 3x3 设为单位阵
        // H_.block<3, 3>(0, 0) = ...;
    }

    // ==================== Task 02 ====================
    // 实现预测步：构造匀速状态转移矩阵 F（x += vx*dt, y += vy*dt, z += vz*dt），
    // 并更新先验状态 x_ 与先验协方差 P_ = F * P_ * F^T + Q_ * dt
    void predict(double dt) {
        Matrix6d F = Matrix6d::Identity();
        // TODO: 填写 F(0, 3), F(1, 4), F(2, 5)
        // TODO: 更新 x_ 和 P_
        (void)dt;
        (void)F;
    }

    // ==================== Task 03 ====================
    // 实现更新步：
    //   1) 新息 y = z - H_ * x_
    //   2) 新息协方差 S = H_ * P_ * H_^T + R_
    //   3) 卡尔曼增益 K = P_ * H_^T * S.inverse()
    //   4) 状态更新 x_ = x_ + K * y
    //   5) 协方差更新 P_ = (I - K * H_) * P_
    //   6) 返回 NIS = y^T * S^{-1} * y
    double update(const Vector3d &z) {
        // TODO: 补全上述 6 步
        (void)z;
        return 0.0;
    }

    // ==================== Task 04 ====================
    // 计算提前量：返回未来 horizon 秒后的预测位置 p + v * horizon
    Vector3d predictFuturePosition(double horizon) const {
        // TODO: 返回未来位置
        (void)horizon;
        return x_.head<3>();
    }

    const Vector6d &state() const { return x_; }

private:
    Vector6d x_ = Vector6d::Zero();
    Matrix6d P_ = Matrix6d::Identity();
    Matrix6d Q_ = Matrix6d::Identity();
    Matrix3d R_ = Matrix3d::Identity();
    Matrix3x6d H_ = Matrix3x6d::Zero();
};

static void groundTruth(double time, Eigen::Vector3d &position, Eigen::Vector3d &velocity) {
    if (time < 2.0) {
        velocity << 1.5, 0.6, 0.0;
        position << 3.0 + 1.5 * time, -0.5 + 0.6 * time, 0.35;
    } else if (time < 3.5) {
        double segment_time = time - 2.0;
        velocity << -1.2, 0.8, 0.0;
        position << 6.0 - 1.2 * segment_time, 0.7 + 0.8 * segment_time, 0.35;
    } else {
        double segment_time = time - 3.5;
        velocity << 1.0, -0.9, 0.0;
        position << 4.2 + 1.0 * segment_time, 1.9 - 0.9 * segment_time, 0.35;
    }
}

int main(int argc, char **argv) {
    KalmanFilterParameters parameters = loadParameters("../config/kf_params.yaml");
    std::string output_path = "../output/kf_log.csv";
    double q_scale = 1.0;
    double r_scale = 1.0;

    for (int index = 1; index + 1 < argc; ++index) {
        std::string argument = argv[index];
        if (argument == "--q_scale") q_scale = std::stod(argv[++index]);
        else if (argument == "--r_scale") r_scale = std::stod(argv[++index]);
        else if (argument == "--out") output_path = argv[++index];
    }
    parameters.Q_position *= q_scale;
    parameters.Q_velocity *= q_scale;
    parameters.R_position *= r_scale;

    std::filesystem::create_directories(std::filesystem::path(output_path).parent_path());
    std::ofstream output_file(output_path);
    output_file << "t,true_x,true_y,true_z,true_vx,true_vy,meas_valid,meas_x,meas_y,meas_z,"
                   "raw_vx,est_x,est_y,est_z,est_vx,est_vy,pred_x,pred_y,nis\n";

    std::mt19937 random_number_generator(42);
    std::normal_distribution<double> noise_x(0.0, 0.045);
    std::normal_distribution<double> noise_y(0.0, 0.035);
    std::normal_distribution<double> noise_z(0.0, 0.020);

    const double dt = 0.01;
    const int total_steps = 600;
    ConstantVelocityKalmanFilter kalman_filter;

    Eigen::Vector3d previous_measurement = Eigen::Vector3d::Zero();
    bool has_previous_measurement = false;
    double position_squared_error = 0.0;
    double velocity_squared_error = 0.0;
    double measurement_squared_error = 0.0;
    int valid_count = 0;

    for (int step = 0; step < total_steps; ++step) {
        double time = step * dt;
        Eigen::Vector3d true_position, true_velocity;
        groundTruth(time, true_position, true_velocity);

        bool occluded = (time >= 4.40 && time < 4.75);
        Eigen::Vector3d measurement =
            true_position + Eigen::Vector3d(noise_x(random_number_generator),
                                            noise_y(random_number_generator),
                                            noise_z(random_number_generator));

        double nis = 0.0;
        double raw_vx = 0.0;
        if (step == 0) {
            kalman_filter.init(measurement, parameters);
        } else {
            kalman_filter.predict(dt);
            if (!occluded) {
                nis = kalman_filter.update(measurement);
            }
        }

        if (!occluded) {
            if (has_previous_measurement) raw_vx = (measurement.x() - previous_measurement.x()) / dt;
            previous_measurement = measurement;
            has_previous_measurement = true;
            measurement_squared_error += (measurement - true_position).squaredNorm();
            valid_count++;
        } else {
            has_previous_measurement = false;
        }

        const auto &state = kalman_filter.state();
        Eigen::Vector3d predicted_position = kalman_filter.predictFuturePosition(parameters.predict_horizon);
        position_squared_error += (state.head<3>() - true_position).squaredNorm();
        velocity_squared_error += (state.tail<3>() - true_velocity).squaredNorm();

        output_file << std::fixed << std::setprecision(5)
                    << time << "," << true_position.x() << "," << true_position.y() << "," << true_position.z() << ","
                    << true_velocity.x() << "," << true_velocity.y() << ","
                    << (occluded ? 0 : 1) << "," << measurement.x() << "," << measurement.y() << "," << measurement.z() << ","
                    << raw_vx << "," << state(0) << "," << state(1) << "," << state(2) << ","
                    << state(3) << "," << state(4) << "," << predicted_position.x() << "," << predicted_position.y() << ","
                    << nis << "\n";
    }

    std::cout << "[KF Task] q_scale=" << q_scale << " r_scale=" << r_scale << "\n"
              << "  Raw Meas Pos RMSE : " << std::sqrt(measurement_squared_error / valid_count) << " m\n"
              << "  KF Est   Pos RMSE : " << std::sqrt(position_squared_error / total_steps) << " m\n"
              << "  KF Est   Vel RMSE : " << std::sqrt(velocity_squared_error / total_steps) << " m/s\n"
              << "  Saved log -> " << output_path << "\n";
    return 0;
}
