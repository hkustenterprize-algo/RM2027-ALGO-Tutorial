// RM2027 自瞄大作业 2（aim_hw2）：TF2 坐标变换 + 13 维整车 EKF 追踪 + 17mm 弹道解算
//
// 本模板已 100% 预置 ROS 2 通信、RViz 2 酷炫 3D 可视化与自动验收逻辑。
// 你无需编写任何 RViz / Marker 代码，只需按顺序补全下方 Task 01 ~ Task 07！
// 每完成一个阶段，RViz 2 中都会立刻点亮对应的视觉效果：
//   - 完成 Task 01      -> 点亮 gimbal_odom 下的红色半透明观测装甲板
//   - 完成 Task 02 ~ 05 -> 点亮青色发光 4 块重建装甲板 + 车体中心球 + 渐变轨迹拖尾
//   - 完成 Task 06      -> 亮绿色高亮最正对装甲板 + 点亮浅蓝色无风阻抛物线参考弹道
//   - 完成 Task 07      -> 点亮亮金黄色 17mm 含风阻弹道曲线与 3D HUD

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <functional>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <iomanip>
#include <limits>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sstream>
#include <string>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

#include "simple_ekf.hpp"

using namespace rm_tuto;

namespace {

constexpr int kStateSize = 13;
constexpr int kMeasurementSize = 4;
using StateVector = Eigen::Matrix<double, kStateSize, 1>;
using StateMatrix = Eigen::Matrix<double, kStateSize, kStateSize>;
using MeasurementVector = Eigen::Matrix<double, kMeasurementSize, 1>;

constexpr double kGravity = 9.81;
constexpr double kBulletSpeed = 20.0;  // 17mm 弹丸初速 (m/s)
// 17mm 弹丸空气阻力系数: k = (Cd * rho * A) / (2 * m)
constexpr double kDragCoeff17mm = (0.47 * 1.169 * M_PI * 0.0085 * 0.0085) / (2.0 * 0.003);

// 状态转移函数 f(x, dt)：车体匀速平移 + 匀角速自旋，几何参数不变
// 状态向量 x (13D): [cx, cy, cz, vx, vy, vz, yaw, vyaw, r1, r2, h1, h2, h3]
StateVector robotTransition(const StateVector &x, double dt) {
    StateMatrix F = StateMatrix::Identity();
    F(0, 3) = dt;
    F(1, 4) = dt;
    F(2, 5) = dt;
    F(6, 7) = dt;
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

// ==================== Task 02 ====================
// 编写整车非线性观测函数 h_id(x)：从 13 维车体状态推算第 armor_id (0~3) 块装甲板的 [ax, ay, az, armor_yaw]
// 提示：
//   r_id      = (armor_id % 2 == 0) ? x(8) : x(9)
//   z_id      = (armor_id == 0) ? x(2) : x(2) + x(9 + armor_id)
//   armor_yaw = normalizeAngle(x(6) + armor_id * M_PI / 2.0)
//   ax = cx - r_id * cos(armor_yaw), ay = cy - r_id * sin(armor_yaw)
std::function<MeasurementVector(const StateVector &)> makeMeasurementFunction(int armor_id) {
    return [armor_id](const StateVector &x) -> MeasurementVector {
        (void)armor_id;
        (void)x;
        MeasurementVector z = MeasurementVector::Zero();
        // TODO: 补全 z << ax, ay, az, armor_yaw;
        return z;
    };
}
// #######################################################################

struct ArmorPose {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double yaw = 0.0;
};

// ==================== Task 06 ====================
// 第一部分：选出最正对枪口（视线）的装甲板下标 (0~3)
// 提示：
//   1) 若 armors 为空，返回 -1；
//   2) 计算视线方向：double center_yaw = std::atan2(cy, cx);
//   3) 遍历 armors，计算每块板朝向与视线方向的夹角绝对值：
//        double diff = std::abs(normalizeAngle(armors[i].yaw - center_yaw));
//   4) 找出 diff 最小的那块装甲板下标并返回（未完成时默认返回 -1，不画弹道曲线）。
int selectMostFacingArmor(const std::vector<ArmorPose> &armors, double cx, double cy) {
    (void)armors;
    (void)cx;
    (void)cy;
    // TODO: 补全选最正对装甲板逻辑
    return -1;
}

// 第二部分：无风阻重力抛物线解析解：给定弹速 v0、水平距离 d、高度差 h = z_target - z_muzzle，
// 求解低伸弹道仰角 pitch (rad) 与飞行时间 t_fly (s)。
// 提示：
//   令 u = tan(pitch), a = g * d^2 / (2 * v0^2)，则一元二次方程为：
//       a * u^2 - d * u + (a + h) = 0
//   1) 若 d <= 1e-6 或 v0 <= 1e-6 返回 false；
//   2) 计算判别式 delta = d * d - 4.0 * a * (a + h)，若 delta < 0（超出射程）返回 false；
//   3) 取低伸弹道根 u = (d - std::sqrt(delta)) / (2.0 * a)，pitch = std::atan(u)；
//   4) 计算 t_fly = d / (v0 * std::cos(pitch)) 并返回 true。
bool solveNoDragBallistic(double v0, double d, double h, double &pitch, double &t_fly) {
    (void)v0;
    (void)d;
    (void)h;
    (void)pitch;
    (void)t_fly;
    // TODO: 补全无风阻抛物线解析解
    return false;
}
// #######################################################################

// ==================== Task 07 ====================
// 17mm 含空气阻力弹道迭代解：给定弹速 v0、水平距离 d、高度差 h = z_target - z_muzzle，
// 使用固定阻力系数 k = kDragCoeff17mm 迭代求解仰角 pitch (rad) 与飞行时间 t_fly (s)。
// 提示：
//   1) 若 d <= 1e-6 或 v0 <= 1e-6 返回 false；
//   2) 初始化虚拟瞄准高度 z_temp = h；
//   3) 迭代最多 20 次：
//      - theta = std::atan2(z_temp, d)
//      - 若 std::cos(theta) <= 1e-6 返回 false
//      - t_fly = (std::exp(kDragCoeff17mm * d) - 1.0) / (kDragCoeff17mm * v0 * std::cos(theta))
//      - z_actual = v0 * std::sin(theta) * t_fly - 0.5 * kGravity * t_fly * t_fly
//      - dz = h - z_actual; z_temp += dz;
//      - 若 std::abs(dz) < 1e-5，令 pitch = theta 并返回 true。
bool solveDragBallistic(double v0, double d, double h, double &pitch, double &t_fly) {
    (void)v0;
    (void)d;
    (void)h;
    (void)pitch;
    (void)t_fly;
    // TODO: 补全 17mm 空气阻力迭代解
    return false;
}
// #######################################################################

class DemoRobotModel {
public:
    // SimpleEKF 在不传解析雅可比时会自动用中心数值差分求 H，无需手推雅可比矩阵
    DemoRobotModel()
        : ekf_(robotTransition, makeMeasurementFunction(0), robotTransitionJacobian, nullptr) {
        single_armor_config_.P.setZero();
        single_armor_config_.P.diagonal() << 0.1, 0.1, 0.1, 1.0, 1.0, 1.0, 0.5, 10.0, 0.02, 0.02, 0.01, 0.01, 0.01;
        single_armor_config_.Q.setZero();
        single_armor_config_.Q.diagonal() << 0.05, 0.05, 0.01, 2.0, 2.0, 0.5, 0.2, 5.0, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4;
        single_armor_config_.R.setZero();
        single_armor_config_.R.diagonal() << 0.002, 0.002, 0.001, 0.01;

        double_armor_config_ = single_armor_config_;
        double_armor_config_.Q.diagonal()(8) = 1e-3;
        double_armor_config_.Q.diagonal()(9) = 1e-3;
        double_armor_config_.R.diagonal() << 0.0015, 0.0015, 0.001, 0.01;
    }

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

    int updateFrame(const std::vector<MeasurementVector> &observations, double time, double &output_nis) {
        output_nis = 0.0;
        if (observations.empty()) return -1;
        if (!initialized_ || (time - last_time_) > 0.5) {
            reinit(observations.front(), time);
            return 0;
        }

        double dt = std::max(1e-4, time - last_time_);
        const int armor_count = static_cast<int>(observations.size());
        bool predicted_this_round = false;
        int last_matched_id = -1;

        for (const auto &raw_observation : observations) {
            // ==================== Task 03 ====================
            // 遍历 getArmorList(predicted_this_round ? 0.0 : dt) 找到与 raw_observation(3) 夹角最小的 best_id，
            // 并做角度解缠：aligned_observation(3) = predicted_armors[best_id](3) - angle_diff
            int best_id = -1;
            MeasurementVector aligned_observation = raw_observation;
            // TODO: 补全最小角度差 ID 匹配与角度解缠
            (void)predicted_this_round;
            // #######################################################################

            if (best_id < 0 || best_id > 3) {
                continue;
            }
            last_matched_id = best_id;

            // ==================== Task 04 ====================
            // 1) 调用 ekf_.setMeasurementFunction(makeMeasurementFunction(best_id)) 动态绑定观测模型
            // 2) 根据 armor_count >= 2 切换 double_armor_config_ / single_armor_config_ 的 Q 与 R
            // 3) 若 !predicted_this_round，调用 ekf_.predict(dt) 并将 predicted_this_round 置为 true
            // 4) 调用 output_nis = ekf_.update(aligned_observation)
            // TODO: 补全动态观测绑定、单双板噪声切换与预测更新
            (void)armor_count;
            (void)aligned_observation;
            // #######################################################################

            // ==================== Task 05 ====================
            // 1) 取出状态 state = ekf_.getState()，对 state(6) 调用 normalizeAngle
            // 2) 将半径 state(8), state(9) 限幅在 [0.18, 0.45] 并写回 ekf_.setState(state)
            // 3) 若 |state(3)| > 15.0 || |state(4)| > 15.0 || |state(7)| > 20.0，
            //    调用 reinit(raw_observation, time) 熔断重置并返回 best_id
            // TODO: 补全状态归一化、半径限幅与速度发散熔断
            // #######################################################################
        }

        last_time_ = time;
        return last_matched_id;
    }

    bool isInitialized() const { return initialized_; }
    const StateVector &state() const { return ekf_.getState(); }

private:
    SimpleEKF<kStateSize, kMeasurementSize> ekf_;
    EKFConfig<kStateSize, kMeasurementSize> single_armor_config_;
    EKFConfig<kStateSize, kMeasurementSize> double_armor_config_;
    bool initialized_ = false;
    double last_time_ = 0.0;
};

}  // namespace

class AutoAimNode : public rclcpp::Node {
public:
    AutoAimNode()
        : Node("auto_aim_node"),
          tf_buffer_(get_clock()),
          tf_listener_(tf_buffer_) {
        armor_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
            "/detector/armors", 10,
            std::bind(&AutoAimNode::onArmors, this, std::placeholders::_1));
        gt_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
            "/sim/gt_state", 10,
            std::bind(&AutoAimNode::onGroundTruth, this, std::placeholders::_1));
        marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/aim_hw2/markers", 10);

        RCLCPP_INFO(get_logger(), "AutoAimNode started. Running ballistic unit tests...");
        runBallisticUnitTests();
    }

private:
    // ==================== Task 01 ====================
    // 利用 tf_buffer_.lookupTransform("gimbal_odom", msg.header.frame_id, tf2::TimePointZero)
    // 将 /detector/armors 中每块装甲板的 Pose 从 camera_optical_frame 变换到 gimbal_odom，
    // 提取 4 维观测向量 [ax, ay, az, armor_yaw] 并存入结果 vector。
    // 提示：
    //   1) 用 try { ... } catch (const tf2::TransformException &ex) { ... return {}; } 捕获启动初期的 TF 异常；
    //   2) 遍历 msg.poses，调用 tf2::doTransform(pose_in_cam, pose_in_odom, transform)；
    //   3) 用 tf2::getYaw(pose_in_odom.orientation) 提取 armor_yaw；
    //   4) 组装 MeasurementVector z; z << x, y, z, yaw; 并 push_back。
    std::vector<MeasurementVector> transformArmorsToOdom(const geometry_msgs::msg::PoseArray &msg) {
        std::vector<MeasurementVector> observations;
        (void)msg;
        // TODO: 补全 TF2 坐标变换与 4 维观测提取
        return observations;
    }
    // #######################################################################

    void runBallisticUnitTests() {
        struct TestCase {
            double d;
            double h;
        };
        const std::array<TestCase, 3> cases = {{{3.0, 0.10}, {5.0, 0.20}, {7.0, -0.15}}};
        int pass_nd = 0;
        int pass_drag = 0;

        for (const auto &tc : cases) {
            double pitch_nd = 0.0, t_nd = 0.0;
            bool ok_nd = solveNoDragBallistic(kBulletSpeed, tc.d, tc.h, pitch_nd, t_nd);
            double res_nd = 999.0;
            if (ok_nd && std::isfinite(pitch_nd) && std::isfinite(t_nd) && t_nd > 0.0) {
                double z_check = kBulletSpeed * std::sin(pitch_nd) * t_nd - 0.5 * kGravity * t_nd * t_nd;
                res_nd = std::abs(z_check - tc.h);
                if (res_nd < 1e-3) pass_nd++;
            }

            double pitch_d = 0.0, t_d = 0.0;
            bool ok_d = solveDragBallistic(kBulletSpeed, tc.d, tc.h, pitch_d, t_d);
            double res_d = 999.0;
            if (ok_d && std::isfinite(pitch_d) && std::isfinite(t_d) && t_d > 0.0) {
                double z_check = kBulletSpeed * std::sin(pitch_d) * t_d - 0.5 * kGravity * t_d * t_d;
                res_d = std::abs(z_check - tc.h);
                if (res_d < 1e-3 && (!ok_nd || t_d > t_nd)) pass_drag++;
            }

            if (ok_nd || ok_d) {
                RCLCPP_INFO(get_logger(),
                            "  [Ballistic Test d=%.1fm, h=%+.2fm] NoDrag: %s (pitch=%.2f deg, t=%.1f ms, err=%.1e m) | "
                            "17mm Drag: %s (pitch=%.2f deg, t=%.1f ms, err=%.1e m)",
                            tc.d, tc.h,
                            (res_nd < 1e-3 ? "OK" : "FAIL"), pitch_nd * 180.0 / M_PI, t_nd * 1000.0, res_nd,
                            (res_d < 1e-3 ? "OK" : "FAIL"), pitch_d * 180.0 / M_PI, t_d * 1000.0, res_d);
            }
        }

        if (pass_nd == 3 && pass_drag == 3) {
            RCLCPP_INFO(get_logger(),
                        "[PASS] Ballistic Unit Tests (3m / 5m / 7m): No-Drag & 17mm Drag residuals < 1e-3 m!");
        } else if (pass_nd == 3) {
            RCLCPP_INFO(get_logger(), "[PASS] Task 06 No-Drag Ballistic Unit Tests passed! (Task 07 Drag pending)");
        } else if (pass_drag == 3) {
            RCLCPP_INFO(get_logger(), "[PASS] Task 07 17mm Drag Ballistic Unit Tests passed! (Task 06 No-Drag pending)");
        } else {
            RCLCPP_INFO(get_logger(),
                        "[PENDING] Ballistic Unit Tests waiting for Task 06 / Task 07 implementation.");
        }
    }

    void onGroundTruth(const geometry_msgs::msg::PoseArray::SharedPtr msg) {
        if (msg->poses.size() < 3) return;
        gt_valid_ = true;
        gt_cx_ = msg->poses[0].position.x;
        gt_cy_ = msg->poses[0].position.y;
        gt_cz_ = msg->poses[0].position.z;
        gt_vyaw_ = msg->poses[2].position.x;
        gt_r1_ = msg->poses[2].position.y;
        gt_r2_ = msg->poses[2].position.z;
    }

    Eigen::Vector3d lookupMuzzlePosition() {
        try {
            auto tf = tf_buffer_.lookupTransform("gimbal_odom", "gimbal_pitch_link", tf2::TimePointZero);
            geometry_msgs::msg::PointStamped muzzle_local, muzzle_odom;
            muzzle_local.point.x = 0.36;
            muzzle_local.point.y = 0.0;
            muzzle_local.point.z = 0.0;
            tf2::doTransform(muzzle_local, muzzle_odom, tf);
            return Eigen::Vector3d(muzzle_odom.point.x, muzzle_odom.point.y, muzzle_odom.point.z);
        } catch (const tf2::TransformException &) {
            return Eigen::Vector3d(0.36, 0.0, 0.37);
        }
    }

    void onArmors(const geometry_msgs::msg::PoseArray::SharedPtr msg) {
        const double now_sec = rclcpp::Time(msg->header.stamp).seconds();
        if (start_time_ < 0.0) {
            start_time_ = now_sec;
            last_log_time_ = now_sec;
        }
        const double elapsed = now_sec - start_time_;

        // Step 1: Task 01 — TF2 transform camera_optical_frame -> gimbal_odom
        auto observations = transformArmorsToOdom(*msg);

        // Step 2: Tasks 02~05 — 13D Whole-Robot EKF update
        double nis = 0.0;
        int matched_id = -1;
        if (!observations.empty()) {
            matched_id = model_.updateFrame(observations, now_sec, nis);
        }

        const bool ekf_ready = model_.isInitialized() && matched_id >= 0 && model_.state().allFinite();
        if (ekf_ready) {
            const auto &st = model_.state();
            geometry_msgs::msg::Point pt;
            pt.x = st(0);
            pt.y = st(1);
            pt.z = st(2);
            center_trail_.push_back(pt);
            if (center_trail_.size() > 140) {
                center_trail_.pop_front();
            }

            // Evaluate EKF convergence against ground truth after 1.0s warmup
            if (gt_valid_ && elapsed >= 1.0) {
                const double ex = st(0) - gt_cx_;
                const double ey = st(1) - gt_cy_;
                center_sq_err_sum_ += ex * ex + ey * ey;
                eval_count_++;
            }
        }

        // Step 3: Tasks 06~07 — Select most-facing armor & solve ballistic curves
        Eigen::Vector3d muzzle = lookupMuzzlePosition();
        int selected_armor_id = -1;
        bool nodrag_ok = false;
        bool drag_ok = false;
        double pitch_nd = 0.0, t_nd = 0.0;
        double pitch_d = 0.0, t_d = 0.0;
        double aim_yaw = 0.0;

        if (ekf_ready) {
            const auto &st = model_.state();
            auto raw_armors = model_.getArmorList(0.0);
            std::vector<ArmorPose> armors;
            armors.reserve(4);
            for (int id = 0; id < 4; ++id) {
                armors.push_back(ArmorPose{raw_armors[id](0), raw_armors[id](1), raw_armors[id](2), raw_armors[id](3)});
            }

            selected_armor_id = selectMostFacingArmor(armors, st(0), st(1));
            if (selected_armor_id >= 0 && selected_armor_id < 4) {
                const auto &target = armors[selected_armor_id];
                const double d = std::hypot(target.x - muzzle.x(), target.y - muzzle.y());
                const double h = target.z - muzzle.z();
                aim_yaw = std::atan2(target.y - muzzle.y(), target.x - muzzle.x());

                nodrag_ok = solveNoDragBallistic(kBulletSpeed, d, h, pitch_nd, t_nd);
                drag_ok = solveDragBallistic(kBulletSpeed, d, h, pitch_d, t_d);
            }
        }

        // Step 4: Publish clean, flicker-free RViz 2 visualization markers
        publishMarkers(msg->header.stamp, observations, ekf_ready, selected_armor_id,
                       muzzle, aim_yaw, nodrag_ok, pitch_nd, t_nd,
                       drag_ok, pitch_d, t_d);

        // Step 6: Periodic terminal summary & EKF [PASS] verification
        if (now_sec - last_log_time_ >= 1.0) {
            last_log_time_ = now_sec;
            if (observations.empty()) {
                RCLCPP_INFO(get_logger(),
                            "[t=%.1fs] Waiting for Task 01 (TF2 transform camera_optical_frame -> gimbal_odom)...",
                            elapsed);
            } else if (!ekf_ready) {
                RCLCPP_INFO(get_logger(),
                            "[t=%.1fs] Task 01 OK (%zu armors in gimbal_odom). Waiting for Task 02~05 (EKF)...",
                            elapsed, observations.size());
            } else {
                const auto &st = model_.state();
                const double rmse = (eval_count_ > 0) ? std::sqrt(center_sq_err_sum_ / eval_count_) : 0.0;
                RCLCPP_INFO(get_logger(),
                            "[t=%.1fs] EKF | RMSE=%.4fm | vyaw=%.2f (GT %.2f) | r1/r2=%.3f/%.3f (GT %.2f/%.2f) | "
                            "Ballistic: pitch=%.2f deg, t_fly=%.1f ms",
                            elapsed, rmse, st(7), gt_vyaw_, st(8), st(9), gt_r1_, gt_r2_,
                            (drag_ok ? pitch_d : pitch_nd) * 180.0 / M_PI,
                            (drag_ok ? t_d : t_nd) * 1000.0);

                if (!ekf_passed_ && elapsed >= 3.5 && eval_count_ >= 80 &&
                    rmse < 0.08 &&
                    std::abs(st(7) - gt_vyaw_) < 0.35 &&
                    ((std::abs(st(8) - gt_r1_) < 0.03 && std::abs(st(9) - gt_r2_) < 0.03) ||
                     (std::abs(st(8) - gt_r2_) < 0.03 && std::abs(st(9) - gt_r1_) < 0.03))) {
                    ekf_passed_ = true;
                    RCLCPP_INFO(get_logger(),
                                "[PASS] EKF Convergence Verified! Center RMSE=%.4fm (<0.08), vyaw=%.2f rad/s, r1=%.3fm, r2=%.3fm",
                                rmse, st(7), st(8), st(9));
                }
            }
        }
    }

    static visualization_msgs::msg::Marker makeBaseMarker(const builtin_interfaces::msg::Time &stamp,
                                                          const std::string &ns, int id, int type) {
        visualization_msgs::msg::Marker m;
        m.header.stamp = stamp;
        m.header.frame_id = "gimbal_odom";
        m.ns = ns;
        m.id = id;
        m.type = type;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose.orientation.w = 1.0;
        m.lifetime = rclcpp::Duration(0, 0);  // Persist until overwritten in-place (prevents flicker)
        return m;
    }

    static visualization_msgs::msg::Marker makeDeleteMarker(const builtin_interfaces::msg::Time &stamp,
                                                            const std::string &ns, int id) {
        visualization_msgs::msg::Marker m;
        m.header.stamp = stamp;
        m.header.frame_id = "gimbal_odom";
        m.ns = ns;
        m.id = id;
        m.action = visualization_msgs::msg::Marker::DELETE;
        return m;
    }

    void publishMarkers(const builtin_interfaces::msg::Time &stamp,
                        const std::vector<MeasurementVector> &observations, bool ekf_ready,
                        int selected_armor_id,
                        const Eigen::Vector3d &muzzle, double aim_yaw,
                        bool nodrag_ok, double pitch_nd, double t_nd,
                        bool drag_ok, double pitch_d, double t_d) {
        visualization_msgs::msg::MarkerArray arr;

        // 1. Observed armors in gimbal_odom (Task 01) — Red semi-transparent cubes (fixed IDs 0, 1)
        for (int i = 0; i < 2; ++i) {
            if (i < static_cast<int>(observations.size())) {
                const auto &z = observations[i];
                auto plate = makeBaseMarker(stamp, "obs_armors", i, visualization_msgs::msg::Marker::CUBE);
                plate.pose.position.x = z(0);
                plate.pose.position.y = z(1);
                plate.pose.position.z = z(2);
                Eigen::Quaterniond q(Eigen::AngleAxisd(z(3), Eigen::Vector3d::UnitZ()));
                plate.pose.orientation.x = q.x();
                plate.pose.orientation.y = q.y();
                plate.pose.orientation.z = q.z();
                plate.pose.orientation.w = q.w();
                plate.scale.x = 0.024;
                plate.scale.y = 0.145;
                plate.scale.z = 0.135;
                plate.color.r = 1.0f;
                plate.color.g = 0.22f;
                plate.color.b = 0.28f;
                plate.color.a = 0.58f;
                arr.markers.push_back(plate);
            } else {
                arr.markers.push_back(makeDeleteMarker(stamp, "obs_armors", i));
            }
        }

        // 2. EKF reconstructed 4 armors (IDs 10..13) + center sphere (ID 14) + trail (ID 15)
        if (ekf_ready) {
            const auto &st = model_.state();
            auto armors = model_.getArmorList(0.0);

            for (int id = 0; id < 4; ++id) {
                Eigen::Quaterniond q(Eigen::AngleAxisd(armors[id](3), Eigen::Vector3d::UnitZ()));
                auto plate = makeBaseMarker(stamp, "ekf_armors", 10 + id, visualization_msgs::msg::Marker::CUBE);
                plate.pose.position.x = armors[id](0);
                plate.pose.position.y = armors[id](1);
                plate.pose.position.z = armors[id](2);
                plate.pose.orientation.x = q.x();
                plate.pose.orientation.y = q.y();
                plate.pose.orientation.z = q.z();
                plate.pose.orientation.w = q.w();
                if (id == selected_armor_id) {
                    // Highlight most-facing armor (Task 06) in bright green
                    plate.scale.x = 0.024;
                    plate.scale.y = 0.145;
                    plate.scale.z = 0.135;
                    plate.color.r = 0.15f;
                    plate.color.g = 1.0f;
                    plate.color.b = 0.25f;
                    plate.color.a = 0.96f;
                } else {
                    plate.scale.x = 0.020;
                    plate.scale.y = 0.135;
                    plate.scale.z = 0.125;
                    plate.color.r = 0.0f;
                    plate.color.g = 0.85f;
                    plate.color.b = 1.0f;
                    plate.color.a = 0.85f;
                }
                arr.markers.push_back(plate);
            }

            // Robot center sphere (fixed ID 14)
            auto center = makeBaseMarker(stamp, "ekf_center", 14, visualization_msgs::msg::Marker::SPHERE);
            center.pose.position.x = st(0);
            center.pose.position.y = st(1);
            center.pose.position.z = st(2);
            center.scale.x = 0.10;
            center.scale.y = 0.10;
            center.scale.z = 0.10;
            center.color.r = 0.0f;
            center.color.g = 0.92f;
            center.color.b = 1.0f;
            center.color.a = 0.95f;
            arr.markers.push_back(center);

            // Center trajectory trail (fixed ID 15)
            if (center_trail_.size() >= 2) {
                auto trail = makeBaseMarker(stamp, "ekf_center", 15, visualization_msgs::msg::Marker::LINE_STRIP);
                trail.scale.x = 0.020;
                const size_t n = center_trail_.size();
                for (size_t i = 0; i < n; ++i) {
                    trail.points.push_back(center_trail_[i]);
                    float frac = static_cast<float>(i + 1) / static_cast<float>(n);
                    std_msgs::msg::ColorRGBA c;
                    c.r = 0.05f * frac;
                    c.g = 0.78f + 0.22f * frac;
                    c.b = 1.0f;
                    c.a = 0.15f + 0.75f * frac;
                    trail.colors.push_back(c);
                }
                arr.markers.push_back(trail);
            }
        }

        // 3. 17mm air-drag ballistic trajectory (Task 07) — Bright yellow LINE_STRIP (fixed ID 20)
        const bool has_drag = drag_ok && std::isfinite(t_d) && t_d > 0.0;
        const bool has_nodrag = nodrag_ok && std::isfinite(t_nd) && t_nd > 0.0;

        if (has_drag) {
            auto curve = makeBaseMarker(stamp, "ballistic_drag", 20, visualization_msgs::msg::Marker::LINE_STRIP);
            curve.scale.x = 0.022;
            curve.color.r = 1.0f;
            curve.color.g = 0.85f;
            curve.color.b = 0.12f;
            curve.color.a = 0.95f;
            const int samples = 40;
            for (int i = 0; i <= samples; ++i) {
                double t = t_d * static_cast<double>(i) / samples;
                double s = std::log(1.0 + kDragCoeff17mm * kBulletSpeed * std::cos(pitch_d) * t) / kDragCoeff17mm;
                double z = kBulletSpeed * std::sin(pitch_d) * t - 0.5 * kGravity * t * t;
                geometry_msgs::msg::Point p;
                p.x = muzzle.x() + s * std::cos(aim_yaw);
                p.y = muzzle.y() + s * std::sin(aim_yaw);
                p.z = muzzle.z() + z;
                curve.points.push_back(p);
            }
            arr.markers.push_back(curve);
        } else {
            arr.markers.push_back(makeDeleteMarker(stamp, "ballistic_drag", 20));
        }

        // 4. No-drag ballistic reference trajectory (Task 06) — Light blue LINE_STRIP (fixed ID 21)
        if (has_nodrag) {
            auto curve = makeBaseMarker(stamp, "ballistic_nodrag", 21, visualization_msgs::msg::Marker::LINE_STRIP);
            curve.scale.x = 0.015;
            curve.color.r = 0.42f;
            curve.color.g = 0.82f;
            curve.color.b = 1.0f;
            curve.color.a = 0.72f;
            const int samples = 36;
            for (int i = 0; i <= samples; ++i) {
                double t = t_nd * static_cast<double>(i) / samples;
                double s = kBulletSpeed * std::cos(pitch_nd) * t;
                double z = kBulletSpeed * std::sin(pitch_nd) * t - 0.5 * kGravity * t * t;
                geometry_msgs::msg::Point p;
                p.x = muzzle.x() + s * std::cos(aim_yaw);
                p.y = muzzle.y() + s * std::sin(aim_yaw);
                p.z = muzzle.z() + z;
                curve.points.push_back(p);
            }
            arr.markers.push_back(curve);
        } else {
            arr.markers.push_back(makeDeleteMarker(stamp, "ballistic_nodrag", 21));
        }

        // 5. Clean 3D HUD text marker with smooth position following (fixed ID 30)
        auto hud = makeBaseMarker(stamp, "hud", 30, visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
        std::ostringstream oss;
        oss << std::fixed;
        if (ekf_ready) {
            const auto &st = model_.state();
            const Eigen::Vector3d target_pos(st(0), st(1), st(2) + 0.55);
            if (!hud_pos_init_) {
                hud_pos_ = target_pos;
                hud_pos_init_ = true;
            } else {
                hud_pos_ = 0.88 * hud_pos_ + 0.12 * target_pos;
            }
            hud.pose.position.x = hud_pos_.x();
            hud.pose.position.y = hud_pos_.y();
            hud.pose.position.z = hud_pos_.z();

            oss << std::setprecision(2) << "vyaw: " << st(7) << " rad/s  |  r1/r2: "
                << st(8) << "/" << st(9) << " m";
            if (has_drag || has_nodrag) {
                const double show_pitch = has_drag ? pitch_d : pitch_nd;
                const double show_t = has_drag ? t_d : t_nd;
                oss << "\npitch: " << std::setprecision(2) << (show_pitch * 180.0 / M_PI)
                    << " deg  |  t_fly: " << std::setprecision(1) << (show_t * 1000.0) << " ms";
            }
            hud.color.r = 0.92f;
            hud.color.g = 0.98f;
            hud.color.b = 1.0f;
            hud.color.a = 1.0f;
        } else if (!hud_pos_init_) {
            hud.pose.position.x = 2.0;
            hud.pose.position.y = 0.0;
            hud.pose.position.z = 1.0;
            hud.color.r = 1.0f;
            hud.color.g = 0.85f;
            hud.color.b = 0.35f;
            hud.color.a = 0.95f;
            if (observations.empty()) {
                oss << "[AIM_HW2] Waiting for Task 01 (TF2 Transform)";
            } else {
                oss << "[AIM_HW2] Task 01 Active | Waiting for Task 02~05 (EKF)";
            }
        }
        if (ekf_ready || !hud_pos_init_) {
            hud.scale.z = 0.12;
            hud.text = oss.str();
            arr.markers.push_back(hud);
        }

        marker_pub_->publish(arr);
    }

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr armor_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr gt_sub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

    DemoRobotModel model_;
    std::deque<geometry_msgs::msg::Point> center_trail_;
    Eigen::Vector3d hud_pos_{2.0, 0.0, 1.0};
    bool hud_pos_init_ = false;

    double start_time_ = -1.0;
    double last_log_time_ = -1.0;
    bool gt_valid_ = false;
    double gt_cx_ = 0.0, gt_cy_ = 0.0, gt_cz_ = 0.0;
    double gt_vyaw_ = 4.0, gt_r1_ = 0.26, gt_r2_ = 0.20;
    double center_sq_err_sum_ = 0.0;
    int eval_count_ = 0;
    bool ekf_passed_ = false;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<AutoAimNode>());
    rclcpp::shutdown();
    return 0;
}
