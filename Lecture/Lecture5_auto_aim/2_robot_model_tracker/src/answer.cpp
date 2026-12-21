// 第 5 章 5.2.4 节 课堂练习参考答案：13 维整车建模与更新（对标 RM2027-RV RobotModel）
// 状态向量 x (13D): [cx, cy, cz, vx, vy, vz, yaw, vyaw, r1, r2, h1, h2, h3]
// 观测向量 z (4D) : [ax, ay, az, armor_yaw]

#include "simple_ekf.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

using namespace rm_tuto;

constexpr int kStateSize = 13;
constexpr int kMeasurementSize = 4;
using StateVector = Eigen::Matrix<double, kStateSize, 1>;
using StateMatrix = Eigen::Matrix<double, kStateSize, kStateSize>;
using MeasurementVector = Eigen::Matrix<double, kMeasurementSize, 1>;
using MeasurementJacobian = Eigen::Matrix<double, kMeasurementSize, kStateSize>;

// 状态转移函数 f(x, dt)：车体匀速平移 + 匀角速自旋，几何参数不变
StateVector robotTransition(const StateVector &x, double dt) {
    StateMatrix F = StateMatrix::Identity();
    F(0, 3) = dt;  // cx += vx * dt
    F(1, 4) = dt;  // cy += vy * dt
    F(2, 5) = dt;  // cz += vz * dt
    F(6, 7) = dt;  // yaw += vyaw * dt
    return F * x;
}

StateMatrix robotTransitionJacobian(const StateVector & /*x*/, double dt) {
    StateMatrix F = StateMatrix::Identity();
    F(0, 3) = dt;
    F(1, 4) = dt;
    F(2, 5) = dt;
    F(6, 7) = dt;
    return F;
}

// Task 01：根据 armor_id (0~3) 生成非线性观测函数 h_id(x)
std::function<MeasurementVector(const StateVector &)> makeMeasurementFunction(int armor_id) {
    return [armor_id](const StateVector &x) -> MeasurementVector {
        double cx = x(0), cy = x(1), cz = x(2);
        double center_yaw = x(6);
        double r_id = (armor_id % 2 == 0) ? x(8) : x(9);
        double z_id = (armor_id == 0) ? cz : cz + x(9 + armor_id);
        double armor_yaw = normalizeAngle(center_yaw + armor_id * M_PI / 2.0);

        MeasurementVector z;
        z << cx - r_id * std::cos(armor_yaw),
             cy - r_id * std::sin(armor_yaw),
             z_id,
             armor_yaw;
        return z;
    };
}

// 观测雅可比 H_id(x)（对照 RM2027-RV ekf_presets.hpp）
std::function<MeasurementJacobian(const StateVector &)> makeMeasurementJacobian(int armor_id) {
    return [armor_id](const StateVector &x) -> MeasurementJacobian {
        MeasurementJacobian H = MeasurementJacobian::Zero();
        double r_id = (armor_id % 2 == 0) ? x(8) : x(9);
        double armor_yaw = normalizeAngle(x(6) + armor_id * M_PI / 2.0);

        H(0, 0) = 1.0;
        H(0, 6) = r_id * std::sin(armor_yaw);
        H(0, (armor_id % 2 == 0) ? 8 : 9) = -std::cos(armor_yaw);

        H(1, 1) = 1.0;
        H(1, 6) = -r_id * std::cos(armor_yaw);
        H(1, (armor_id % 2 == 0) ? 8 : 9) = -std::sin(armor_yaw);

        H(2, 2) = 1.0;
        if (armor_id != 0) H(2, 9 + armor_id) = 1.0;

        H(3, 6) = 1.0;
        return H;
    };
}

class DemoRobotModel {
public:
    DemoRobotModel()
        : ekf_(robotTransition, makeMeasurementFunction(0), robotTransitionJacobian, makeMeasurementJacobian(0)) {
        single_armor_config_.P.setZero();
        single_armor_config_.P.diagonal() << 0.1, 0.1, 0.1, 1.0, 1.0, 1.0, 0.5, 10.0, 0.02, 0.02, 0.01, 0.01, 0.01;
        single_armor_config_.Q.setZero();
        single_armor_config_.Q.diagonal() << 0.05, 0.05, 0.01, 2.0, 2.0, 0.5, 0.2, 5.0, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4;
        single_armor_config_.R.setZero();
        single_armor_config_.R.diagonal() << 0.002, 0.002, 0.001, 0.01;

        double_armor_config_ = single_armor_config_;
        double_armor_config_.Q.diagonal()(8) = 1e-3;  // 双板可见时几何可观性强，适当放开半径 Q 加速收敛
        double_armor_config_.Q.diagonal()(9) = 1e-3;
        double_armor_config_.R.diagonal() << 0.0015, 0.0015, 0.001, 0.01;
    }

    // 预测当前时刻 4 块装甲板的世界坐标与朝向
    std::array<MeasurementVector, 4> getArmorList(double dt) const {
        std::array<MeasurementVector, 4> armor_list;
        StateVector state = ekf_.getState();
        double cx = state(0) + state(3) * dt;
        double cy = state(1) + state(4) * dt;
        double cz = state(2) + state(5) * dt;
        for (int id = 0; id < 4; ++id) {
            double r_id = (id % 2 == 0) ? state(8) : state(9);
            double armor_yaw = normalizeAngle(state(6) + id * M_PI / 2.0 + state(7) * dt);
            double armor_z = (id == 0) ? cz : cz + state(9 + id);
            armor_list[id] << cx - r_id * std::cos(armor_yaw), cy - r_id * std::sin(armor_yaw), armor_z, armor_yaw;
        }
        return armor_list;
    }

    void reinit(const MeasurementVector &z, double time) {
        StateVector initial_state = StateVector::Zero();
        double initial_radius = 0.25;
        initial_state(0) = z(0) + initial_radius * std::cos(z(3));
        initial_state(1) = z(1) + initial_radius * std::sin(z(3));
        initial_state(2) = z(2);
        initial_state(6) = normalizeAngle(z(3));
        initial_state(8) = initial_radius;
        initial_state(9) = initial_radius;
        ekf_.init(initial_state, single_armor_config_);
        initialized_ = true;
        last_time_ = time;
    }

    // 处理同一帧检测到的 1 块或 2 块装甲板观测
    int updateFrame(const std::vector<MeasurementVector> &observations, double time, double &output_nis) {
        output_nis = 0.0;
        if (observations.empty()) return -1;
        if (!initialized_ || (time - last_time_) > 0.5) {
            reinit(observations.front(), time);
            return 0;
        }

        double dt = time - last_time_;
        const int armor_count = static_cast<int>(observations.size());
        bool predicted_this_round = false;
        int last_matched_id = -1;

        for (const auto &raw_observation : observations) {
            // Task 02：通过 getArmorList 匹配最接近的 armor_id，并做角度解缠（防 ±pi 跳变）
            auto predicted_armors = getArmorList(predicted_this_round ? 0.0 : dt);
            int best_id = -1;
            double min_abs_angle_diff = std::numeric_limits<double>::max();
            MeasurementVector aligned_observation = raw_observation;
            for (int id = 0; id < 4; ++id) {
                double angle_diff = normalizeAngle(predicted_armors[id](3) - raw_observation(3));
                if (std::abs(angle_diff) < min_abs_angle_diff) {
                    min_abs_angle_diff = std::abs(angle_diff);
                    best_id = id;
                    aligned_observation(3) = predicted_armors[id](3) - angle_diff;
                }
            }
            last_matched_id = best_id;

            // Task 03：动态绑定 h_id / H_id，单双板切换 Q/R，且同一帧只 predict 一次
            ekf_.setMeasurementFunction(makeMeasurementFunction(best_id));
            ekf_.setMeasurementJacobianFunction(makeMeasurementJacobian(best_id));
            if (armor_count >= 2) {
                ekf_.setProcessNoise(double_armor_config_.Q);
                ekf_.setMeasurementNoise(double_armor_config_.R);
            } else {
                ekf_.setProcessNoise(single_armor_config_.Q);
                ekf_.setMeasurementNoise(single_armor_config_.R);
            }

            if (!predicted_this_round) {
                ekf_.predict(dt);
                predicted_this_round = true;
            }
            output_nis = ekf_.update(aligned_observation);

            // Task 04：状态归一化、几何限幅与发散保护
            StateVector state = ekf_.getState();
            state(6) = normalizeAngle(state(6));
            state(8) = std::clamp(state(8), 0.18, 0.45);
            state(9) = std::clamp(state(9), 0.18, 0.45);
            ekf_.setState(state);

            if (std::abs(state(3)) > 15.0 || std::abs(state(4)) > 15.0 || std::abs(state(7)) > 15.0) {
                reinit(raw_observation, time);
                return best_id;
            }
        }

        last_time_ = time;
        return last_matched_id;
    }

    const StateVector &state() const { return ekf_.getState(); }

private:
    SimpleEKF<kStateSize, kMeasurementSize> ekf_;
    EKFConfig<kStateSize, kMeasurementSize> single_armor_config_;
    EKFConfig<kStateSize, kMeasurementSize> double_armor_config_;
    bool initialized_ = false;
    double last_time_ = 0.0;
};

int main() {
    std::string output_path = "../output/robot_log.csv";
    std::filesystem::create_directories("../output");
    std::ofstream output_file(output_path);
    output_file << "t,true_cx,true_cy,true_yaw,true_vyaw,true_r1,true_r2,"
                   "est_cx,est_cy,est_vx,est_vy,est_yaw,est_vyaw,est_r1,est_r2,"
                   "obs_cnt,matched_id,obs0_x,obs0_y,obs0_yaw,nis\n";

    // 真值：小陀螺移动步兵（非对称半径 r1=0.26, r2=0.20；高差 0.04m）
    const double initial_cx = 3.0, initial_cy = -0.8, initial_cz = 0.35;
    const double true_vx = 0.35, true_vy = 0.45, true_vyaw = 4.0;
    const double true_r1 = 0.26, true_r2 = 0.20;
    const std::array<double, 4> true_heights = {0.0, 0.04, 0.0, 0.04};

    std::mt19937 random_number_generator(2027);
    std::normal_distribution<double> position_noise(0.0, 0.025);
    std::normal_distribution<double> yaw_noise(0.0, 0.04);

    DemoRobotModel model;
    const double dt = 0.01;       // 100 Hz
    const int total_steps = 500;  // 5 s

    double center_squared_error = 0.0;
    int evaluation_count = 0;

    for (int step = 0; step < total_steps; ++step) {
        double time = step * dt;
        double cx = initial_cx + true_vx * time;
        double cy = initial_cy + true_vy * time;
        double cz = initial_cz;
        double center_yaw = normalizeAngle(true_vyaw * time);

        // 相机在原点，计算车体中心相对相机的方位角；面向相机的装甲板（夹角 < 0.72 rad）可见
        double camera_to_center_yaw = std::atan2(cy, cx);
        std::vector<MeasurementVector> visible_observations;
        for (int id = 0; id < 4; ++id) {
            double r_id = (id % 2 == 0) ? true_r1 : true_r2;
            double armor_yaw = normalizeAngle(center_yaw + id * M_PI / 2.0);
            double facing_error = std::abs(normalizeAngle(armor_yaw - camera_to_center_yaw));
            if (facing_error < 0.72) {
                MeasurementVector z;
                z << cx - r_id * std::cos(armor_yaw) + position_noise(random_number_generator),
                     cy - r_id * std::sin(armor_yaw) + position_noise(random_number_generator),
                     cz + true_heights[id] + position_noise(random_number_generator) * 0.5,
                     normalizeAngle(armor_yaw + yaw_noise(random_number_generator));
                visible_observations.push_back(z);
            }
        }

        double nis = 0.0;
        int matched_id = model.updateFrame(visible_observations, time, nis);
        const auto &state = model.state();

        if (step >= 100) {  // 统计收敛后（1s 后）误差
            double error_x = state(0) - cx;
            double error_y = state(1) - cy;
            center_squared_error += error_x * error_x + error_y * error_y;
            evaluation_count++;
        }

        double first_obs_x = visible_observations.empty() ? 0.0 : visible_observations[0](0);
        double first_obs_y = visible_observations.empty() ? 0.0 : visible_observations[0](1);
        double first_obs_yaw = visible_observations.empty() ? 0.0 : visible_observations[0](3);

        output_file << std::fixed << std::setprecision(5)
                    << time << "," << cx << "," << cy << "," << center_yaw << "," << true_vyaw << "," << true_r1 << ","
                    << true_r2 << "," << state(0) << "," << state(1) << "," << state(3) << "," << state(4) << ","
                    << state(6) << "," << state(7) << "," << state(8) << "," << state(9) << ","
                    << visible_observations.size() << "," << matched_id << ","
                    << first_obs_x << "," << first_obs_y << "," << first_obs_yaw << "," << nis << "\n";
    }

    const auto &final_state = model.state();
    std::cout << "[RobotModel Answer] (after 1.0s warmup)\n"
              << "  Center Pos RMSE : " << std::sqrt(center_squared_error / evaluation_count) << " m\n"
              << "  Final vyaw      : " << final_state(7) << " rad/s (GT: " << true_vyaw << ")\n"
              << "  Final r1 / r2   : " << final_state(8) << " / " << final_state(9)
              << " m (GT: " << true_r1 << " / " << true_r2 << ")\n"
              << "  Saved log -> " << output_path << "\n";
    return 0;
}
