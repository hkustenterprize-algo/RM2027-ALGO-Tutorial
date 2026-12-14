// 第 5 章 5.4 节 课堂练习参考答案：13 维整车建模与更新（对标 RM2027-RV RobotModel）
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
constexpr int kMeasSize = 4;
using StateVec = Eigen::Matrix<double, kStateSize, 1>;
using StateMat = Eigen::Matrix<double, kStateSize, kStateSize>;
using MeasVec = Eigen::Matrix<double, kMeasSize, 1>;
using MeasJac = Eigen::Matrix<double, kMeasSize, kStateSize>;

// 状态转移函数 f(x, dt)：车体匀速平移 + 匀角速自旋，几何参数不变
StateVec robotTransition(const StateVec &x, double dt) {
    StateMat F = StateMat::Identity();
    F(0, 3) = dt;  // cx += vx * dt
    F(1, 4) = dt;  // cy += vy * dt
    F(2, 5) = dt;  // cz += vz * dt
    F(6, 7) = dt;  // yaw += vyaw * dt
    return F * x;
}

StateMat robotTransitionJacobian(const StateVec & /*x*/, double dt) {
    StateMat F = StateMat::Identity();
    F(0, 3) = dt;
    F(1, 4) = dt;
    F(2, 5) = dt;
    F(6, 7) = dt;
    return F;
}

// Task 01：根据 armor_id (0~3) 生成非线性观测函数 h_id(x)
std::function<MeasVec(const StateVec &)> makeMeasurementFunc(int armor_id) {
    return [armor_id](const StateVec &x) -> MeasVec {
        double cx = x(0), cy = x(1), cz = x(2);
        double cyaw = x(6);
        double r_id = (armor_id % 2 == 0) ? x(8) : x(9);
        double z_id = (armor_id == 0) ? cz : cz + x(9 + armor_id);
        double armor_yaw = normalizeAngle(cyaw + armor_id * M_PI / 2.0);

        MeasVec z;
        z << cx - r_id * std::cos(armor_yaw),
             cy - r_id * std::sin(armor_yaw),
             z_id,
             armor_yaw;
        return z;
    };
}

// 观测雅可比 H_id(x)（对照 RM2027-RV ekf_presets.hpp）
std::function<MeasJac(const StateVec &)> makeMeasurementJacobian(int armor_id) {
    return [armor_id](const StateVec &x) -> MeasJac {
        MeasJac H = MeasJac::Zero();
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
        : ekf_(robotTransition, makeMeasurementFunc(0), robotTransitionJacobian, makeMeasurementJacobian(0)) {
        cfg_single_.P.setZero();
        cfg_single_.P.diagonal() << 0.1, 0.1, 0.1, 1.0, 1.0, 1.0, 0.5, 10.0, 0.02, 0.02, 0.01, 0.01, 0.01;
        cfg_single_.Q.setZero();
        cfg_single_.Q.diagonal() << 0.05, 0.05, 0.01, 2.0, 2.0, 0.5, 0.2, 5.0, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4;
        cfg_single_.R.setZero();
        cfg_single_.R.diagonal() << 0.002, 0.002, 0.001, 0.01;

        cfg_double_ = cfg_single_;
        cfg_double_.Q.diagonal()(8) = 1e-3;  // 双板可见时几何可观性强，适当放开半径 Q 加速收敛
        cfg_double_.Q.diagonal()(9) = 1e-3;
        cfg_double_.R.diagonal() << 0.0015, 0.0015, 0.001, 0.01;
    }

    // 预测当前时刻 4 块装甲板的世界坐标与朝向
    std::array<MeasVec, 4> getArmorList(double dt) const {
        std::array<MeasVec, 4> list;
        StateVec st = ekf_.getState();
        double cx = st(0) + st(3) * dt;
        double cy = st(1) + st(4) * dt;
        double cz = st(2) + st(5) * dt;
        for (int id = 0; id < 4; ++id) {
            double r_id = (id % 2 == 0) ? st(8) : st(9);
            double ayaw = normalizeAngle(st(6) + id * M_PI / 2.0 + st(7) * dt);
            double az = (id == 0) ? cz : cz + st(9 + id);
            list[id] << cx - r_id * std::cos(ayaw), cy - r_id * std::sin(ayaw), az, ayaw;
        }
        return list;
    }

    void reinit(const MeasVec &z, double t) {
        StateVec x0 = StateVec::Zero();
        double r_init = 0.25;
        x0(0) = z(0) + r_init * std::cos(z(3));
        x0(1) = z(1) + r_init * std::sin(z(3));
        x0(2) = z(2);
        x0(6) = normalizeAngle(z(3));
        x0(8) = r_init;
        x0(9) = r_init;
        ekf_.init(x0, cfg_single_);
        initialized_ = true;
        last_time_ = t;
    }

    // 处理同一帧检测到的 1 块或 2 块装甲板观测
    int updateFrame(const std::vector<MeasVec> &obs_list, double t, double &out_nis) {
        out_nis = 0.0;
        if (obs_list.empty()) return -1;
        if (!initialized_ || (t - last_time_) > 0.5) {
            reinit(obs_list.front(), t);
            return 0;
        }

        double dt = t - last_time_;
        const int armor_cnt = static_cast<int>(obs_list.size());
        bool predicted_this_round = false;
        int last_matched_id = -1;

        for (const auto &raw_obs : obs_list) {
            // Task 02：通过 getArmorList 匹配最接近的 armor_id，并做角度解缠（防 ±pi 跳变）
            auto pred_armors = getArmorList(predicted_this_round ? 0.0 : dt);
            int best_id = -1;
            double min_abs_diff = std::numeric_limits<double>::max();
            MeasVec aligned_obs = raw_obs;
            for (int id = 0; id < 4; ++id) {
                double diff = normalizeAngle(pred_armors[id](3) - raw_obs(3));
                if (std::abs(diff) < min_abs_diff) {
                    min_abs_diff = std::abs(diff);
                    best_id = id;
                    aligned_obs(3) = pred_armors[id](3) - diff;
                }
            }
            last_matched_id = best_id;

            // Task 03：动态绑定 h_id / H_id，单双板切换 Q/R，且同一帧只 predict 一次
            ekf_.setMeasurementFunc(makeMeasurementFunc(best_id));
            ekf_.setMeasurementJacobianFunc(makeMeasurementJacobian(best_id));
            if (armor_cnt >= 2) {
                ekf_.setProcessNoise(cfg_double_.Q);
                ekf_.setMeasurementNoise(cfg_double_.R);
            } else {
                ekf_.setProcessNoise(cfg_single_.Q);
                ekf_.setMeasurementNoise(cfg_single_.R);
            }

            if (!predicted_this_round) {
                ekf_.predict(dt);
                predicted_this_round = true;
            }
            out_nis = ekf_.update(aligned_obs);

            // Task 04：状态归一化、几何限幅与发散保护
            StateVec st = ekf_.getState();
            st(6) = normalizeAngle(st(6));
            st(8) = std::clamp(st(8), 0.18, 0.45);
            st(9) = std::clamp(st(9), 0.18, 0.45);
            ekf_.setState(st);

            if (std::abs(st(3)) > 15.0 || std::abs(st(4)) > 15.0 || std::abs(st(7)) > 15.0) {
                reinit(raw_obs, t);
                return best_id;
            }
        }

        last_time_ = t;
        return last_matched_id;
    }

    const StateVec &state() const { return ekf_.getState(); }

private:
    SimpleEKF<kStateSize, kMeasSize> ekf_;
    EKFConfig<kStateSize, kMeasSize> cfg_single_;
    EKFConfig<kStateSize, kMeasSize> cfg_double_;
    bool initialized_ = false;
    double last_time_ = 0.0;
};

int main() {
    std::string out_path = "../output/robot_log.csv";
    std::filesystem::create_directories("../output");
    std::ofstream ofs(out_path);
    ofs << "t,true_cx,true_cy,true_yaw,true_vyaw,true_r1,true_r2,"
           "est_cx,est_cy,est_vx,est_vy,est_yaw,est_vyaw,est_r1,est_r2,"
           "obs_cnt,matched_id,obs0_x,obs0_y,obs0_yaw,nis\n";

    // 真值：小陀螺移动步兵（非对称半径 r1=0.26, r2=0.20；高差 0.04m）
    const double cx0 = 3.0, cy0 = -0.8, cz0 = 0.35;
    const double vx_gt = 0.35, vy_gt = 0.45, vyaw_gt = 4.0;
    const double r1_gt = 0.26, r2_gt = 0.20;
    const std::array<double, 4> h_gt = {0.0, 0.04, 0.0, 0.04};

    std::mt19937 rng(2027);
    std::normal_distribution<double> n_pos(0.0, 0.025);
    std::normal_distribution<double> n_yaw(0.0, 0.04);

    DemoRobotModel model;
    const double dt = 0.01;  // 100 Hz
    const int steps = 500;   // 5 s

    double center_sq_err = 0.0;
    int eval_cnt = 0;

    for (int k = 0; k < steps; ++k) {
        double t = k * dt;
        double cx = cx0 + vx_gt * t;
        double cy = cy0 + vy_gt * t;
        double cz = cz0;
        double cyaw = normalizeAngle(vyaw_gt * t);

        // 相机在原点，计算车体中心相对相机的方位角；面向相机的装甲板（夹角 < 0.72 rad）可见
        double cam_to_center_yaw = std::atan2(cy, cx);
        std::vector<MeasVec> visible_obs;
        for (int id = 0; id < 4; ++id) {
            double r_id = (id % 2 == 0) ? r1_gt : r2_gt;
            double ayaw = normalizeAngle(cyaw + id * M_PI / 2.0);
            double facing_err = std::abs(normalizeAngle(ayaw - cam_to_center_yaw));
            if (facing_err < 0.72) {
                MeasVec z;
                z << cx - r_id * std::cos(ayaw) + n_pos(rng),
                     cy - r_id * std::sin(ayaw) + n_pos(rng),
                     cz + h_gt[id] + n_pos(rng) * 0.5,
                     normalizeAngle(ayaw + n_yaw(rng));
                visible_obs.push_back(z);
            }
        }

        double nis = 0.0;
        int matched_id = model.updateFrame(visible_obs, t, nis);
        const auto &st = model.state();

        if (k >= 100) {  // 统计收敛后（1s 后）误差
            double ex = st(0) - cx;
            double ey = st(1) - cy;
            center_sq_err += ex * ex + ey * ey;
            eval_cnt++;
        }

        double ox = visible_obs.empty() ? 0.0 : visible_obs[0](0);
        double oy = visible_obs.empty() ? 0.0 : visible_obs[0](1);
        double oyaw = visible_obs.empty() ? 0.0 : visible_obs[0](3);

        ofs << std::fixed << std::setprecision(5)
            << t << "," << cx << "," << cy << "," << cyaw << "," << vyaw_gt << "," << r1_gt << "," << r2_gt << ","
            << st(0) << "," << st(1) << "," << st(3) << "," << st(4) << "," << st(6) << "," << st(7) << ","
            << st(8) << "," << st(9) << "," << visible_obs.size() << "," << matched_id << ","
            << ox << "," << oy << "," << oyaw << "," << nis << "\n";
    }

    const auto &final_st = model.state();
    std::cout << "[RobotModel Answer] (after 1.0s warmup)\n"
              << "  Center Pos RMSE : " << std::sqrt(center_sq_err / eval_cnt) << " m\n"
              << "  Final vyaw      : " << final_st(7) << " rad/s (GT: " << vyaw_gt << ")\n"
              << "  Final r1 / r2   : " << final_st(8) << " / " << final_st(9)
              << " m (GT: " << r1_gt << " / " << r2_gt << ")\n"
              << "  Saved log -> " << out_path << "\n";
    return 0;
}
