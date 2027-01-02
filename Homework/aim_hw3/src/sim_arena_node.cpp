// RM2027 自瞄大作业 3（aim_hw3）：50 Hz 物理打靶仿真器节点（已完整提供，无需修改）
// 功能：
//   1. 模拟平移 + 小陀螺 4 装甲板敌方靶车，发布 /sim/robot_state（承接 Aim T2 整车 EKF 输出）
//   2. 订阅学生节点的 /gimbal/cmd，叠加 control_delay (20ms) 与角速度/角加速度约束，驱动 /joint_states
//   3. 收到开火指令后叠加 shoot_delay (60ms)，从真实非同轴枪口 barrel_link 发射 17mm 含风阻弹丸
//   4. 实时判定 3D 弹丸碰撞命中、发布 RViz 2 靶车/弹丸/命中特效/HUD，并在 15s 自动打印 [PASS] 验收结果

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <iomanip>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sstream>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

#include "aim_common.hpp"

using namespace std::chrono_literals;
using namespace aim_hw3;

namespace {

struct CmdPacket {
    double exec_time = 0.0;
    double yaw = 0.0;
    double pitch = 0.0;
    double yaw_vel = 0.0;
    double pitch_vel = 0.0;
    double yaw_acc = 0.0;
    double pitch_acc = 0.0;
    bool fire = false;
};

struct Bullet {
    Eigen::Vector3d origin;
    double yaw = 0.0;
    double pitch = 0.0;
    double age = 0.0;
    bool active = true;
    std::vector<Eigen::Vector3d> trail;
};

struct ImpactEffect {
    Eigen::Vector3d pos;
    bool hit = false;
    double ttl = 0.45;
};

}  // namespace

class SimArenaNode : public rclcpp::Node {
public:
    SimArenaNode() : Node("sim_arena_node") {
        joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
        state_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/sim/robot_state", 10);
        marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/aim_hw3/arena_markers", 10);

        cmd_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
            "/gimbal/cmd", 10,
            std::bind(&SimArenaNode::onCmd, this, std::placeholders::_1));

        // 初始指向靶车大致方向，减少冷启动时间
        gimbal_yaw_ = std::atan2(init_cy_, init_cx_);
        gimbal_pitch_ = 0.05;

        timer_ = create_wall_timer(20ms, std::bind(&SimArenaNode::onTimer, this));  // 50 Hz
        RCLCPP_INFO(get_logger(),
                    "SimArenaNode started (50 Hz): control_delay=%.0fms, shoot_delay=%.0fms, "
                    "non-coaxial offset=(y=0.10m, x=0.36m, z=0.05m)",
                    kControlDelay * 1000.0, kShootDelay * 1000.0);
    }

private:
    // 与 urdf/offset_gimbal.urdf 严格一致的真实枪口世界坐标
    Eigen::Vector3d trueMuzzlePosition(double yaw, double pitch) const {
        // gimbal_odom -> gimbal_yaw_link: (0, 0, 0.25)
        // gimbal_yaw_link -> gimbal_pitch_link: (0, 0.10, 0.12)
        // gimbal_pitch_link -> barrel_link: (0.36, 0.0, 0.05)
        // 抬头角 pitch > 0 对应绕 +Y 轴旋转 -pitch
        const double ct = std::cos(pitch), st = std::sin(pitch);
        const double cp = std::cos(yaw), sp = std::sin(yaw);
        const double px_yaw = 0.36 * ct - 0.05 * st;
        const double py_yaw = 0.10;
        const double pz_yaw = 0.12 + 0.36 * st + 0.05 * ct;
        return {px_yaw * cp - py_yaw * sp,
                px_yaw * sp + py_yaw * cp,
                0.25 + pz_yaw};
    }

    // 靶车真值（匀速巡航，每 8s 柔和掉头保持在 3~4m 有效射程内）
    void getTargetState(double t,
                        Eigen::Vector3d &c,
                        Eigen::Vector3d &v,
                        double &yaw) const {
        // 恒速往返（每段 6s 内严格匀速，便于学生匀速外推模型验证）
        const double period = 12.0;
        const double phase = std::fmod(t, period);
        const double dir = (phase < 6.0) ? 1.0 : -1.0;
        const double local_t = (phase < 6.0) ? phase : (phase - 6.0);
        const double y_start = (dir > 0) ? -0.95 : 0.95;
        const double vy = dir * (1.90 / 6.0);
        c = Eigen::Vector3d(init_cx_ + 0.06 * std::sin(0.35 * t), y_start + vy * local_t, init_cz_);
        v = Eigen::Vector3d(0.06 * 0.35 * std::cos(0.35 * t), vy, 0.0);
        yaw = normalizeAngle(true_vyaw_ * t);
    }

    void onCmd(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (msg->data.size() < 7) return;
        CmdPacket pkt;
        pkt.exec_time = sim_time_ + kControlDelay;
        pkt.yaw = msg->data[0];
        pkt.pitch = msg->data[1];
        pkt.yaw_vel = msg->data[2];
        pkt.pitch_vel = msg->data[3];
        pkt.yaw_acc = msg->data[4];
        pkt.pitch_acc = msg->data[5];
        pkt.fire = (msg->data[6] > 0.5);
        cmd_queue_.push_back(pkt);

        if (pkt.fire && (sim_time_ - last_trigger_time_) >= fire_cooldown_) {
            last_trigger_time_ = sim_time_;
            pending_shots_.push_back(sim_time_ + kShootDelay);
        }
    }

    void onTimer() {
        const auto stamp = now();

        // 1. 取出到达 control_delay 的最新云台控制指令
        while (!cmd_queue_.empty() && cmd_queue_.front().exec_time <= sim_time_ + 1e-6) {
            active_cmd_ = cmd_queue_.front();
            has_cmd_ = true;
            cmd_queue_.pop_front();
        }

        // 2. 更新物理云台姿态（带角速度/角加速度硬约束 + 三量前馈跟踪）
        if (has_cmd_) {
            const double ey = normalizeAngle(active_cmd_.yaw - gimbal_yaw_);
            const double ep = active_cmd_.pitch - gimbal_pitch_;
            const double ay = std::clamp(active_cmd_.yaw_acc + 180.0 * ey + 24.0 * (active_cmd_.yaw_vel - gimbal_yaw_vel_),
                                         -kMaxGimbalAcc, kMaxGimbalAcc);
            const double ap = std::clamp(active_cmd_.pitch_acc + 180.0 * ep + 24.0 * (active_cmd_.pitch_vel - gimbal_pitch_vel_),
                                         -kMaxGimbalAcc, kMaxGimbalAcc);
            gimbal_yaw_vel_ = std::clamp(gimbal_yaw_vel_ + ay * dt_, -kMaxGimbalVel, kMaxGimbalVel);
            gimbal_pitch_vel_ = std::clamp(gimbal_pitch_vel_ + ap * dt_, -kMaxGimbalVel, kMaxGimbalVel);
            gimbal_yaw_ = normalizeAngle(gimbal_yaw_ + gimbal_yaw_vel_ * dt_);
            gimbal_pitch_ = std::clamp(gimbal_pitch_ + gimbal_pitch_vel_ * dt_, -0.65, 0.65);
        }

        // 3. 处理到达 shoot_delay 的待发射子弹（按此刻真实枪口位置与姿态出膛！）
        while (!pending_shots_.empty() && pending_shots_.front() <= sim_time_ + 1e-6) {
            pending_shots_.pop_front();
            Bullet b;
            b.origin = trueMuzzlePosition(gimbal_yaw_, gimbal_pitch_);
            b.yaw = gimbal_yaw_;
            b.pitch = gimbal_pitch_;
            b.age = 0.0;
            b.trail.push_back(b.origin);
            bullets_.push_back(b);
            ++total_shots_;
        }

        // 4. 步进空中所有 17mm 弹丸并判定 3D 装甲板碰撞
        stepBullets();

        // 5. 更新特效寿命
        for (auto &eff : effects_) eff.ttl -= dt_;
        effects_.erase(std::remove_if(effects_.begin(), effects_.end(),
                                      [](const ImpactEffect &e) { return e.ttl <= 0.0; }),
                       effects_.end());
        for (double &fl : armor_hit_flash_) fl = std::max(0.0, fl - dt_);

        // 6. 发布 /joint_states 驱动 URDF 3D 云台模型
        sensor_msgs::msg::JointState js;
        js.header.stamp = stamp;
        js.name = {"gimbal_yaw_joint", "gimbal_pitch_joint"};
        js.position = {gimbal_yaw_, -gimbal_pitch_};  // URDF 绕 +Y，抬头取负
        js.velocity = {gimbal_yaw_vel_, -gimbal_pitch_vel_};
        joint_pub_->publish(js);

        // 7. 发布当前敌方整车状态 /sim/robot_state
        Eigen::Vector3d c, v;
        double cyaw = 0.0;
        getTargetState(sim_time_, c, v, cyaw);

        std_msgs::msg::Float64MultiArray st_msg;
        st_msg.data = {sim_time_, c.x(), c.y(), c.z(), v.x(), v.y(), v.z(),
                       cyaw, true_vyaw_, true_r1_, true_r2_,
                       true_heights_[1], true_heights_[2], true_heights_[3]};
        state_pub_->publish(st_msg);

        // 8. 发布 RViz 2 可视化 Marker
        publishMarkers(stamp, c, cyaw);

        // 9. 定期日志 & 15s 自动验收评估
        if (sim_time_ - last_log_time_ >= 2.0) {
            last_log_time_ = sim_time_;
            const double rate = total_shots_ > 0 ? (100.0 * total_hits_ / total_shots_) : 0.0;
            RCLCPP_INFO(get_logger(),
                        "[t=%.1fs] Shots=%d | Hits=%d | HitRate=%.1f%% | ActiveBullets=%zu",
                        sim_time_, total_shots_, total_hits_, rate, bullets_.size());
        }
        if (!evaluated_ && sim_time_ >= 15.0) {
            evaluated_ = true;
            const double rate = total_shots_ > 0 ? (100.0 * total_hits_ / total_shots_) : 0.0;
            if (total_shots_ >= 20 && rate >= 75.0) {
                RCLCPP_INFO(get_logger(),
                            "============================================================\n"
                            "  [PASS] Aim HW3 验收通过！15s 射击统计: %d/%d 命中 (%.1f%% >= 75%%)\n"
                            "============================================================",
                            total_hits_, total_shots_, rate);
            } else {
                RCLCPP_WARN(get_logger(),
                            "============================================================\n"
                            "  [TODO] 15s 射击统计: %d/%d 命中 (%.1f%%) — 需满足 shots>=20 且 hit_rate>=75%%\n"
                            "============================================================",
                            total_hits_, total_shots_, rate);
            }
        }

        sim_time_ += dt_;
    }

    Eigen::Vector3d bulletPosAt(const Bullet &b, double t) const {
        const double vx0 = kBulletSpeed * std::cos(b.pitch);
        const double vz0 = kBulletSpeed * std::sin(b.pitch);
        const double d = std::log(1.0 + kDragCoeff17mm * vx0 * t) / kDragCoeff17mm;
        const double z = vz0 * t - 0.5 * kGravity * t * t;
        return b.origin + Eigen::Vector3d(d * std::cos(b.yaw), d * std::sin(b.yaw), z);
    }

    void stepBullets() {
        constexpr int kSubSteps = 10;
        const double sub_dt = dt_ / kSubSteps;

        for (auto &b : bullets_) {
            if (!b.active) continue;
            for (int s = 0; s < kSubSteps; ++s) {
                const double t_prev = b.age;
                b.age += sub_dt;
                const double t_world = sim_time_ - dt_ + (s + 1) * sub_dt;
                const Eigen::Vector3d p_prev = bulletPosAt(b, t_prev);
                const Eigen::Vector3d p_cur = bulletPosAt(b, b.age);

                Eigen::Vector3d c, v;
                double cyaw = 0.0;
                getTargetState(t_world, c, v, cyaw);

                // 检查与 4 块装甲板平面的碰撞
                for (int id = 0; id < 4; ++id) {
                    const double r_id = (id % 2 == 0) ? true_r1_ : true_r2_;
                    const double a_yaw = normalizeAngle(cyaw + id * 0.5 * M_PI);
                    const Eigen::Vector3d a_center(c.x() - r_id * std::cos(a_yaw),
                                                   c.y() - r_id * std::sin(a_yaw),
                                                   c.z() + true_heights_[id]);
                    // 装甲板外法向指向 (-cos(a_yaw), -sin(a_yaw), 0)
                    const Eigen::Vector3d normal(-std::cos(a_yaw), -std::sin(a_yaw), 0.0);
                    const Eigen::Vector3d tangent(-std::sin(a_yaw), std::cos(a_yaw), 0.0);

                    const double d_prev = (p_prev - a_center).dot(normal);
                    const double d_cur = (p_cur - a_center).dot(normal);

                    // 弹丸从外侧穿过装甲板平面（或落入厚度 4cm 碰撞盒内）
                    if ((d_prev >= -0.02 && d_cur <= 0.02) || std::abs(d_cur) <= 0.025) {
                        const double frac = (std::abs(d_prev - d_cur) > 1e-6)
                                                ? std::clamp(d_prev / (d_prev - d_cur), 0.0, 1.0)
                                                : 1.0;
                        const Eigen::Vector3d hit_pt = p_prev + frac * (p_cur - p_prev);
                        const Eigen::Vector3d local = hit_pt - a_center;
                        const double lat = std::abs(local.dot(tangent));
                        const double vert = std::abs(local.z());
                        const double inc_angle = std::abs(normalizeAngle(a_yaw - b.yaw));

                        // 0.16m x 0.16m 装甲板 + 17mm 弹丸半径容差，入射角 < 62 deg 才不跳弹
                        if (lat <= 0.5 * kArmorSize + 0.015 &&
                            vert <= 0.5 * kArmorSize + 0.015 &&
                            inc_angle < 1.08) {
                            b.active = false;
                            ++total_hits_;
                            armor_hit_flash_[id] = 0.28;
                            effects_.push_back({hit_pt, true, 0.45});
                            break;
                        }
                    }
                }
                if (!b.active) break;

                // 飞过目标或落地判为脱靶
                if (b.age > 0.55 || p_cur.z() < 0.0 || p_cur.head<2>().norm() > 5.0) {
                    b.active = false;
                    effects_.push_back({p_cur, false, 0.30});
                    break;
                }
            }
            if (b.active) {
                b.trail.push_back(bulletPosAt(b, b.age));
            }
        }

        bullets_.erase(std::remove_if(bullets_.begin(), bullets_.end(),
                                      [](const Bullet &b) { return !b.active; }),
                       bullets_.end());
    }

    void publishMarkers(const rclcpp::Time &stamp, const Eigen::Vector3d &c, double cyaw) {
        visualization_msgs::msg::MarkerArray arr;

        // 1. 靶车底盘
        visualization_msgs::msg::Marker body;
        body.header.stamp = stamp;
        body.header.frame_id = "gimbal_odom";
        body.ns = "target_robot";
        body.id = 0;
        body.type = visualization_msgs::msg::Marker::CYLINDER;
        body.action = visualization_msgs::msg::Marker::ADD;
        body.pose.position.x = c.x();
        body.pose.position.y = c.y();
        body.pose.position.z = c.z() - 0.06;
        body.pose.orientation.w = 1.0;
        body.scale.x = 0.38;
        body.scale.y = 0.38;
        body.scale.z = 0.14;
        body.color.r = 0.25f;
        body.color.g = 0.30f;
        body.color.b = 0.38f;
        body.color.a = 0.85f;
        arr.markers.push_back(body);

        // 2. 四块旋转装甲板（被击中时闪亮绿！）
        for (int id = 0; id < 4; ++id) {
            const double r_id = (id % 2 == 0) ? true_r1_ : true_r2_;
            const double a_yaw = normalizeAngle(cyaw + id * 0.5 * M_PI);
            visualization_msgs::msg::Marker plate;
            plate.header.stamp = stamp;
            plate.header.frame_id = "gimbal_odom";
            plate.ns = "target_armors";
            plate.id = id;
            plate.type = visualization_msgs::msg::Marker::CUBE;
            plate.action = visualization_msgs::msg::Marker::ADD;
            plate.pose.position.x = c.x() - r_id * std::cos(a_yaw);
            plate.pose.position.y = c.y() - r_id * std::sin(a_yaw);
            plate.pose.position.z = c.z() + true_heights_[id];
            Eigen::Quaterniond q(Eigen::AngleAxisd(a_yaw, Eigen::Vector3d::UnitZ()));
            plate.pose.orientation.x = q.x();
            plate.pose.orientation.y = q.y();
            plate.pose.orientation.z = q.z();
            plate.pose.orientation.w = q.w();
            plate.scale.x = 0.022;
            plate.scale.y = kArmorSize;
            plate.scale.z = kArmorSize;
            if (armor_hit_flash_[id] > 0.0) {
                plate.color.r = 0.15f;
                plate.color.g = 1.0f;
                plate.color.b = 0.35f;
                plate.color.a = 1.0f;
            } else {
                plate.color.r = 0.92f;
                plate.color.g = 0.25f;
                plate.color.b = 0.25f;
                plate.color.a = 0.90f;
            }
            arr.markers.push_back(plate);
        }

        // 3. 飞行中的 17mm 弹丸
        visualization_msgs::msg::Marker b_pts;
        b_pts.header.stamp = stamp;
        b_pts.header.frame_id = "gimbal_odom";
        b_pts.ns = "bullets";
        b_pts.id = 0;
        b_pts.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        b_pts.action = visualization_msgs::msg::Marker::ADD;
        b_pts.scale.x = 0.045;
        b_pts.scale.y = 0.045;
        b_pts.scale.z = 0.045;
        b_pts.color.r = 1.0f;
        b_pts.color.g = 0.85f;
        b_pts.color.b = 0.15f;
        b_pts.color.a = 1.0f;
        for (const auto &b : bullets_) {
            const Eigen::Vector3d p = bulletPosAt(b, b.age);
            geometry_msgs::msg::Point gp;
            gp.x = p.x();
            gp.y = p.y();
            gp.z = p.z();
            b_pts.points.push_back(gp);
        }
        arr.markers.push_back(b_pts);

        // 4. 命中/脱靶火花
        visualization_msgs::msg::Marker sparks;
        sparks.header.stamp = stamp;
        sparks.header.frame_id = "gimbal_odom";
        sparks.ns = "impacts";
        sparks.id = 0;
        sparks.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        sparks.action = visualization_msgs::msg::Marker::ADD;
        sparks.scale.x = 0.08;
        sparks.scale.y = 0.08;
        sparks.scale.z = 0.08;
        for (const auto &e : effects_) {
            geometry_msgs::msg::Point gp;
            gp.x = e.pos.x();
            gp.y = e.pos.y();
            gp.z = e.pos.z();
            sparks.points.push_back(gp);
            std_msgs::msg::ColorRGBA col;
            col.r = e.hit ? 0.1f : 1.0f;
            col.g = e.hit ? 1.0f : 0.25f;
            col.b = e.hit ? 0.3f : 0.2f;
            col.a = static_cast<float>(std::clamp(e.ttl / 0.45, 0.2, 1.0));
            sparks.colors.push_back(col);
        }
        arr.markers.push_back(sparks);

        // 5. 3D HUD 面板
        visualization_msgs::msg::Marker hud;
        hud.header.stamp = stamp;
        hud.header.frame_id = "gimbal_odom";
        hud.ns = "hud";
        hud.id = 0;
        hud.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        hud.action = visualization_msgs::msg::Marker::ADD;
        hud.pose.position.x = c.x();
        hud.pose.position.y = c.y();
        hud.pose.position.z = c.z() + 0.62;
        hud.scale.z = 0.11;
        const double rate = total_shots_ > 0 ? (100.0 * total_hits_ / total_shots_) : 0.0;
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(1)
            << "AIM HW3 | t=" << sim_time_ << "s\n"
            << "Hits: " << total_hits_ << "/" << total_shots_ << " (" << rate << "%)";
        hud.text = oss.str();
        hud.color.r = (rate >= 75.0 && total_shots_ >= 5) ? 0.3f : 1.0f;
        hud.color.g = 0.98f;
        hud.color.b = (rate >= 75.0 && total_shots_ >= 5) ? 0.45f : 0.35f;
        hud.color.a = 1.0f;
        arr.markers.push_back(hud);

        marker_pub_->publish(arr);
    }

    const double dt_ = 0.02;
    double sim_time_ = 0.0;
    double last_log_time_ = -2.0;
    double last_trigger_time_ = -1.0;
    const double fire_cooldown_ = 0.14;  // ~7 Hz 连发射频

    // 靶车参数
    const double init_cx_ = 3.25;
    const double init_cy_ = -0.95;
    const double init_cz_ = 0.42;
    const double true_vyaw_ = 3.6;
    const double true_r1_ = 0.26;
    const double true_r2_ = 0.21;
    const std::array<double, 4> true_heights_ = {0.0, 0.04, 0.0, 0.04};

    // 云台真实状态
    double gimbal_yaw_ = 0.0;
    double gimbal_pitch_ = 0.0;
    double gimbal_yaw_vel_ = 0.0;
    double gimbal_pitch_vel_ = 0.0;
    CmdPacket active_cmd_;
    bool has_cmd_ = false;
    std::deque<CmdPacket> cmd_queue_;
    std::deque<double> pending_shots_;

    std::vector<Bullet> bullets_;
    std::vector<ImpactEffect> effects_;
    std::array<double, 4> armor_hit_flash_{0.0, 0.0, 0.0, 0.0};

    int total_shots_ = 0;
    int total_hits_ = 0;
    bool evaluated_ = false;

    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr state_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr cmd_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SimArenaNode>());
    rclcpp::shutdown();
    return 0;
}
