#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <array>
#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/pose_array.hpp>
#include <limits>
#include <random>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "simple_ekf.hpp"

using namespace std::chrono_literals;

class SimPublisherNode : public rclcpp::Node {
public:
    SimPublisherNode()
        : Node("sim_publisher_node"),
          rng_(2027),
          pos_noise_(0.0, 0.02),
          yaw_noise_(0.0, 0.035) {
        joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
        armor_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("/detector/armors", 10);
        gt_state_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("/sim/gt_state", 10);
        gt_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/aim_hw2/gt_markers", 10);

        timer_ = create_wall_timer(20ms, std::bind(&SimPublisherNode::onTimer, this));  // 50 Hz
        RCLCPP_INFO(get_logger(),
                    "SimPublisherNode started (50 Hz): publishing /joint_states, /detector/armors, /sim/gt_state, /aim_hw2/gt_markers");
    }

private:
    void onTimer() {
        const auto stamp = now();
        const double t = sim_time_;
        sim_time_ += dt_;

        // 1. Update spinning infantry ground truth (matches hw5 kinematics for first 8s, then patrols smoothly)
        const double patrol_half_period = 8.0;
        const double phase = std::fmod(t, 2.0 * patrol_half_period);
        double cx = 0.0, cy = 0.0, vx = 0.0, vy = 0.0;
        if (phase < patrol_half_period) {
            vx = base_vx_;
            vy = base_vy_;
            cx = init_cx_ + vx * phase;
            cy = init_cy_ + vy * phase;
        } else {
            const double back_t = phase - patrol_half_period;
            vx = -base_vx_;
            vy = -base_vy_;
            cx = (init_cx_ + base_vx_ * patrol_half_period) + vx * back_t;
            cy = (init_cy_ + base_vy_ * patrol_half_period) + vy * back_t;
        }
        const double cz = init_cz_;
        const double center_yaw = rm_tuto::normalizeAngle(true_vyaw_ * t);

        // 2. Smooth moving gimbal joint angles (tracks robot with realistic slight sway)
        const double gimbal_yaw = std::atan2(cy, cx) + 0.06 * std::sin(1.8 * t);
        const double horiz_dist = std::hypot(cx, cy);
        const double gimbal_pitch = -std::atan2(cz - 0.37, horiz_dist) + 0.04 * std::cos(2.2 * t);

        sensor_msgs::msg::JointState js;
        js.header.stamp = stamp;
        js.name = {"gimbal_yaw_joint", "gimbal_pitch_joint"};
        js.position = {gimbal_yaw, gimbal_pitch};
        joint_pub_->publish(js);

        // 3. Exact forward kinematics: gimbal_odom -> camera_optical_frame (matches urdf/gimbal.urdf)
        Eigen::Isometry3d T_odom_yaw = Eigen::Isometry3d::Identity();
        T_odom_yaw.translate(Eigen::Vector3d(0.0, 0.0, 0.25));
        T_odom_yaw.rotate(Eigen::AngleAxisd(gimbal_yaw, Eigen::Vector3d::UnitZ()));

        Eigen::Isometry3d T_yaw_pitch = Eigen::Isometry3d::Identity();
        T_yaw_pitch.translate(Eigen::Vector3d(0.0, 0.0, 0.12));
        T_yaw_pitch.rotate(Eigen::AngleAxisd(gimbal_pitch, Eigen::Vector3d::UnitY()));

        Eigen::Isometry3d T_pitch_cam = Eigen::Isometry3d::Identity();
        T_pitch_cam.translate(Eigen::Vector3d(0.12, 0.0, 0.06));

        Eigen::Isometry3d T_cam_opt = Eigen::Isometry3d::Identity();
        T_cam_opt.rotate(Eigen::AngleAxisd(-M_PI / 2.0, Eigen::Vector3d::UnitZ()) *
                         Eigen::AngleAxisd(-M_PI / 2.0, Eigen::Vector3d::UnitX()));

        const Eigen::Isometry3d T_odom_opt = T_odom_yaw * T_yaw_pitch * T_pitch_cam * T_cam_opt;
        const Eigen::Isometry3d T_opt_odom = T_odom_opt.inverse();

        // 4. Generate single most-facing visible noisy armor in gimbal_odom, inverse-transform into camera_optical_frame
        geometry_msgs::msg::PoseArray armor_msg;
        armor_msg.header.stamp = stamp;
        armor_msg.header.frame_id = "camera_optical_frame";

        const double camera_to_center_yaw = std::atan2(cy, cx);
        int best_id = -1;
        double min_facing_err = std::numeric_limits<double>::max();
        double best_armor_yaw = 0.0;
        for (int id = 0; id < 4; ++id) {
            const double armor_yaw = rm_tuto::normalizeAngle(center_yaw + id * M_PI / 2.0);
            const double facing_err = std::abs(rm_tuto::normalizeAngle(armor_yaw - camera_to_center_yaw));
            if (facing_err < 0.85 && facing_err < min_facing_err) {
                min_facing_err = facing_err;
                best_id = id;
                best_armor_yaw = armor_yaw;
            }
        }

        if (best_id >= 0) {
            const double r_id = (best_id % 2 == 0) ? true_r1_ : true_r2_;
            const double ax = cx - r_id * std::cos(best_armor_yaw) + pos_noise_(rng_);
            const double ay = cy - r_id * std::sin(best_armor_yaw) + pos_noise_(rng_);
            const double az = cz + true_heights_[best_id] + pos_noise_(rng_) * 0.5;
            const double noisy_yaw = rm_tuto::normalizeAngle(best_armor_yaw + yaw_noise_(rng_));

            Eigen::Isometry3d T_odom_armor = Eigen::Isometry3d::Identity();
            T_odom_armor.translate(Eigen::Vector3d(ax, ay, az));
            T_odom_armor.rotate(Eigen::AngleAxisd(noisy_yaw, Eigen::Vector3d::UnitZ()));

            const Eigen::Isometry3d T_opt_armor = T_opt_odom * T_odom_armor;
            const Eigen::Vector3d p_opt = T_opt_armor.translation();
            const Eigen::Quaterniond q_opt(T_opt_armor.rotation());

            geometry_msgs::msg::Pose pose;
            pose.position.x = p_opt.x();
            pose.position.y = p_opt.y();
            pose.position.z = p_opt.z();
            pose.orientation.x = q_opt.x();
            pose.orientation.y = q_opt.y();
            pose.orientation.z = q_opt.z();
            pose.orientation.w = q_opt.w();
            armor_msg.poses.push_back(pose);
        }
        armor_pub_->publish(armor_msg);

        // 5. Publish ground truth state (standard PoseArray, no custom msg)
        geometry_msgs::msg::PoseArray gt_msg;
        gt_msg.header.stamp = stamp;
        gt_msg.header.frame_id = "gimbal_odom";

        geometry_msgs::msg::Pose p0, p1, p2;
        p0.position.x = cx;
        p0.position.y = cy;
        p0.position.z = cz;
        Eigen::Quaterniond q_yaw(Eigen::AngleAxisd(center_yaw, Eigen::Vector3d::UnitZ()));
        p0.orientation.x = q_yaw.x();
        p0.orientation.y = q_yaw.y();
        p0.orientation.z = q_yaw.z();
        p0.orientation.w = q_yaw.w();

        p1.position.x = vx;
        p1.position.y = vy;
        p1.position.z = 0.0;
        p1.orientation.w = 1.0;

        p2.position.x = true_vyaw_;
        p2.position.y = true_r1_;
        p2.position.z = true_r2_;
        p2.orientation.w = 1.0;

        gt_msg.poses = {p0, p1, p2};
        gt_state_pub_->publish(gt_msg);

        // 6. Publish faint translucent gray ground-truth reference markers for RViz comparison
        publishGtMarkers(stamp, cx, cy, cz, center_yaw);
    }

    void publishGtMarkers(const rclcpp::Time &stamp, double cx, double cy, double cz, double center_yaw) {
        visualization_msgs::msg::MarkerArray arr;

        // Translucent gray chassis cylinder
        visualization_msgs::msg::Marker body;
        body.header.stamp = stamp;
        body.header.frame_id = "gimbal_odom";
        body.ns = "gt_robot";
        body.id = 0;
        body.type = visualization_msgs::msg::Marker::CYLINDER;
        body.action = visualization_msgs::msg::Marker::ADD;
        body.pose.position.x = cx;
        body.pose.position.y = cy;
        body.pose.position.z = cz - 0.06;
        body.pose.orientation.w = 1.0;
        body.scale.x = 0.36;
        body.scale.y = 0.36;
        body.scale.z = 0.14;
        body.color.r = 0.65f;
        body.color.g = 0.68f;
        body.color.b = 0.72f;
        body.color.a = 0.22f;
        arr.markers.push_back(body);

        // 4 faint gray reference armor plates
        for (int id = 0; id < 4; ++id) {
            const double r_id = (id % 2 == 0) ? true_r1_ : true_r2_;
            const double armor_yaw = rm_tuto::normalizeAngle(center_yaw + id * M_PI / 2.0);
            const double ax = cx - r_id * std::cos(armor_yaw);
            const double ay = cy - r_id * std::sin(armor_yaw);
            const double az = cz + true_heights_[id];

            visualization_msgs::msg::Marker plate;
            plate.header.stamp = stamp;
            plate.header.frame_id = "gimbal_odom";
            plate.ns = "gt_robot";
            plate.id = 10 + id;
            plate.type = visualization_msgs::msg::Marker::CUBE;
            plate.action = visualization_msgs::msg::Marker::ADD;
            plate.pose.position.x = ax;
            plate.pose.position.y = ay;
            plate.pose.position.z = az;
            Eigen::Quaterniond q(Eigen::AngleAxisd(armor_yaw, Eigen::Vector3d::UnitZ()));
            plate.pose.orientation.x = q.x();
            plate.pose.orientation.y = q.y();
            plate.pose.orientation.z = q.z();
            plate.pose.orientation.w = q.w();
            plate.scale.x = 0.015;
            plate.scale.y = 0.135;
            plate.scale.z = 0.125;
            plate.color.r = 0.75f;
            plate.color.g = 0.78f;
            plate.color.b = 0.82f;
            plate.color.a = 0.25f;
            arr.markers.push_back(plate);
        }

        gt_marker_pub_->publish(arr);
    }

    const double dt_ = 0.02;
    double sim_time_ = 0.0;

    // Ground truth kinematics (identical to hw5)
    const double init_cx_ = 3.0;
    const double init_cy_ = -0.8;
    const double init_cz_ = 0.35;
    const double base_vx_ = 0.35;
    const double base_vy_ = 0.45;
    const double true_vyaw_ = 4.0;
    const double true_r1_ = 0.26;
    const double true_r2_ = 0.20;
    const std::array<double, 4> true_heights_ = {0.0, 0.04, 0.0, 0.04};

    std::mt19937 rng_;
    std::normal_distribution<double> pos_noise_;
    std::normal_distribution<double> yaw_noise_;

    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr armor_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr gt_state_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr gt_marker_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SimPublisherNode>());
    rclcpp::shutdown();
    return 0;
}
