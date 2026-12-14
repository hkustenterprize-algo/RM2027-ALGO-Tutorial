// 第 5 章 5.4 节 课堂练习模板：13 维整车建模与更新（对标 RM2027-RV RobotModel）
// 请按下方 Task 01 ~ Task 04 提示补全代码，然后编译运行：
//   mkdir -p build && cd build && cmake .. && make -j
//   ./tracker_task
//   python3 ../scripts/plot_robot.py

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

StateVec robotTransition(const StateVec &x, double dt) {
    StateMat F = StateMat::Identity();
    F(0, 3) = dt;
    F(1, 4) = dt;
    F(2, 5) = dt;
    F(6, 7) = dt;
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

// ==================== Task 01 ====================
// 编写非线性观测函数 h_id(x)：从 13 维车体状态推算第 armor_id 块装甲板的 [ax, ay, az, armor_yaw]
// 提示：
//   r_id      = (armor_id % 2 == 0) ? x(8) : x(9)
//   z_id      = (armor_id == 0) ? x(2) : x(2) + x(9 + armor_id)
//   armor_yaw = normalizeAngle(x(6) + armor_id * M_PI / 2.0)
//   ax = cx - r_id * cos(armor_yaw), ay = cy - r_id * sin(armor_yaw)
std::function<MeasVec(const StateVec &)> makeMeasurementFunc(int armor_id) {
    return [armor_id](const StateVec &x) -> MeasVec {
        (void)armor_id;
        MeasVec z = MeasVec::Zero();
        // TODO: 补全 z << ax, ay, az, armor_yaw;
        (void)x;
        return z;
    };
}

class DemoRobotModel {
public:
    // 注意：这里不传解析 H_jacobian，SimpleEKF 会自动使用中心数值差分求雅可比！
    DemoRobotModel()
        : ekf_(robotTransition, makeMeasurementFunc(0), robotTransitionJacobian, nullptr) {
        cfg_single_.P.setZero();
        cfg_single_.P.diagonal() << 0.1, 0.1, 0.1, 1.0, 1.0, 1.0, 0.5, 10.0, 0.02, 0.02, 0.01, 0.01, 0.01;
        cfg_single_.Q.setZero();
        cfg_single_.Q.diagonal() << 0.05, 0.05, 0.01, 2.0, 2.0, 0.5, 0.2, 5.0, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4;
        cfg_single_.R.setZero();
        cfg_single_.R.diagonal() << 0.002, 0.002, 0.001, 0.01;

        cfg_double_ = cfg_single_;
        cfg_double_.Q.diagonal()(8) = 1e-3;
        cfg_double_.Q.diagonal()(9) = 1e-3;
        cfg_double_.R.diagonal() << 0.0015, 0.0015, 0.001, 0.01;
    }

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
            auto pred_armors = getArmorList(predicted_this_round ? 0.0 : dt);
            int best_id = 0;
            MeasVec aligned_obs = raw_obs;

            // ==================== Task 02 ====================
            // 1) 遍历 pred_armors[0..3]，计算 diff = normalizeAngle(pred_armors[id](3) - raw_obs(3))
            // 2) 找到 |diff| 最小的 best_id
            // 3) 角度解缠：aligned_obs(3) = pred_armors[best_id](3) - best_diff
            // TODO: 补全 ID 匹配与角度解缠
            (void)pred_armors;

            last_matched_id = best_id;

            // ==================== Task 03 ====================
            // 1) 调用 ekf_.setMeasurementFunc(makeMeasurementFunc(best_id))
            // 2) 根据 armor_cnt >= 2 切换 cfg_double_ / cfg_single_ 的 Q 和 R
            // 3) 若 !predicted_this_round，调用 ekf_.predict(dt) 并置为 true
            // 4) 调用 out_nis = ekf_.update(aligned_obs)
            // TODO: 补全预测与更新
            (void)armor_cnt;
            (void)aligned_obs;

            // ==================== Task 04 ====================
            // 1) 取出状态，对 st(6) 调用 normalizeAngle
            // 2) 将半径 st(8), st(9) 限幅在 [0.18, 0.45] 并写回 ekf_.setState(st)
            // 3) 若速度或角速度超过 15.0，调用 reinit(raw_obs, t) 熔断重置
            // TODO: 补全状态归一化与安全护栏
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

    const double cx0 = 3.0, cy0 = -0.8, cz0 = 0.35;
    const double vx_gt = 0.35, vy_gt = 0.45, vyaw_gt = 4.0;
    const double r1_gt = 0.26, r2_gt = 0.20;
    const std::array<double, 4> h_gt = {0.0, 0.04, 0.0, 0.04};

    std::mt19937 rng(2027);
    std::normal_distribution<double> n_pos(0.0, 0.025);
    std::normal_distribution<double> n_yaw(0.0, 0.04);

    DemoRobotModel model;
    const double dt = 0.01;
    const int steps = 500;

    double center_sq_err = 0.0;
    int eval_cnt = 0;

    for (int k = 0; k < steps; ++k) {
        double t = k * dt;
        double cx = cx0 + vx_gt * t;
        double cy = cy0 + vy_gt * t;
        double cz = cz0;
        double cyaw = normalizeAngle(vyaw_gt * t);

        double cam_to_center_yaw = std::atan2(cy, cx);
        std::vector<MeasVec> visible_obs;
        for (int id = 0; id < 4; ++id) {
            double r_id = (id % 2 == 0) ? r1_gt : r2_gt;
            double ayaw = normalizeAngle(cyaw + id * M_PI / 2.0);
            if (std::abs(normalizeAngle(ayaw - cam_to_center_yaw)) < 0.72) {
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

        if (k >= 100) {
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
    std::cout << "[RobotModel Task] (after 1.0s warmup)\n"
              << "  Center Pos RMSE : " << std::sqrt(center_sq_err / eval_cnt) << " m\n"
              << "  Final vyaw      : " << final_st(7) << " rad/s (GT: " << vyaw_gt << ")\n"
              << "  Final r1 / r2   : " << final_st(8) << " / " << final_st(9)
              << " m (GT: " << r1_gt << " / " << r2_gt << ")\n"
              << "  Saved log -> " << out_path << "\n";
    return 0;
}
