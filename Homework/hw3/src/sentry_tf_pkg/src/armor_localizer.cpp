#include "sentry_tf_pkg/armor_localizer.hpp"

#include <chrono>
#include <cmath>
#include <memory>

#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

namespace RM2027
{
    ArmorLocalizer::ArmorLocalizer()
        : Node("armor_localizer"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_, this, false)
    {
        // 收到相机观测就定位。
        armor_sub_ = create_subscription<PointStamped>(
            "/armor/in_camera", 10, [this](const PointStamped &msg) { armorCallback(msg); });
        world_pub_ = create_publisher<PointStamped>("/armor/in_world", 10);
        marker_pub_ = create_publisher<Marker>("/armor/marker", 10);

        // 收到关节角就保存，每秒用它们校验一次 TF。
        joint_sub_ = create_subscription<JointState>(
            "/joint_states", 10, [this](const JointState &msg) { jointCallback(msg); });
        fk_timer_ = create_wall_timer(
            std::chrono::seconds(1), [this]() { checkForwardKinematics(); });
    }

    void ArmorLocalizer::armorCallback(const PointStamped &msg)
    {
        try
        {
            // 模拟相机把世界坐标转到相机系，这里反过来查相机到世界的变换。
            auto tf = tf_buffer_.lookupTransform(
                "world", msg.header.frame_id, tf2::TimePointZero);
            // 如果相机位姿已经更新，就用生成这次观测时的位姿。
            if (tf.header.stamp != msg.header.stamp)
            {
                tf = tf_buffer_.lookupTransform(
                    "world", msg.header.frame_id, rclcpp::Time(msg.header.stamp));
            }
            const Eigen::Isometry3d T_world_cam = tf2::transformToEigen(tf);
            const Eigen::Vector3d p_cam(msg.point.x, msg.point.y, msg.point.z);
            const Eigen::Vector3d p_world = T_world_cam * p_cam;

            PointStamped world_point;
            world_point.header.stamp = msg.header.stamp;
            world_point.header.frame_id = "world";
            world_point.point = tf2::toMsg(p_world);
            world_pub_->publish(world_point);
            publishMarker(world_point);

            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "p_cam (%.3f, %.3f, %.3f) -> p_world (%.3f, %.3f, %.3f)",
                p_cam.x(), p_cam.y(), p_cam.z(), p_world.x(), p_world.y(), p_world.z());
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                                 "Waiting for %s -> world: %s", msg.header.frame_id.c_str(), ex.what());
        }
    }

    void ArmorLocalizer::publishMarker(const PointStamped &world_point)
    {
        Marker marker;
        marker.header = world_point.header;
        marker.ns = "armor_estimate";
        marker.id = 0;
        marker.type = Marker::SPHERE;
        marker.action = Marker::ADD;
        marker.pose.position = world_point.point;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = marker.scale.y = marker.scale.z = 0.18;
        marker.color.r = 1.0f;
        marker.color.a = 1.0f;
        marker_pub_->publish(marker);
    }

    bool ArmorLocalizer::readAngle(const JointState &msg, const std::string &name, double &angle)
    {
        // name[i] 和 position[i] 描述同一个关节。
        for (std::size_t i = 0; i < msg.name.size(); ++i)
        {
            if (msg.name[i] == name)
            {
                angle = msg.position[i];
                return std::isfinite(angle);
            }
        }
        return false;
    }

    void ArmorLocalizer::jointCallback(const JointState &msg)
    {
        JointAngles angles;
        if (msg.name.size() != msg.position.size() ||
            !readAngle(msg, "main_gimbal_joint", angles.main_yaw) ||
            !readAngle(msg, "small_yaw_joint", angles.small_yaw) ||
            !readAngle(msg, "small_pitch_joint", angles.small_pitch))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Invalid or incomplete joint states");
            return;
        }

        // 以采样时间为索引，保留最近 20 帧（约一秒）。
        angles_by_time_[msg.header.stamp] = angles;
        if (angles_by_time_.size() > 20)
            angles_by_time_.erase(angles_by_time_.begin());
    }

    Eigen::Isometry3d ArmorLocalizer::forwardKinematics(const JointAngles &angles)
    {
        using Eigen::AngleAxisd;
        using Eigen::Isometry3d;
        using Eigen::Vector3d;

        // 和 eigen_example 一样，translation 是平移，linear 是旋转矩阵。
        Isometry3d T_base_main = Isometry3d::Identity();
        T_base_main.linear() = AngleAxisd(angles.main_yaw, Vector3d::UnitZ()).toRotationMatrix();

        Isometry3d T_main_yaw = Isometry3d::Identity();
        T_main_yaw.translation() = Vector3d(0.5, 0.0, 0.0);
        T_main_yaw.linear() = AngleAxisd(angles.small_yaw, Vector3d::UnitZ()).toRotationMatrix();

        Isometry3d T_yaw_pitch = Isometry3d::Identity();
        T_yaw_pitch.translation() = Vector3d(-0.1, 0.0, 0.1);
        T_yaw_pitch.linear() = AngleAxisd(angles.small_pitch, Vector3d::UnitY()).toRotationMatrix();

        Isometry3d T_pitch_cam = Isometry3d::Identity();
        T_pitch_cam.translation() = Vector3d(0.12, 0.0, 0.05);

        return T_base_main * T_main_yaw * T_yaw_pitch * T_pitch_cam;
    }

    void ArmorLocalizer::checkForwardKinematics()
    {
        if (angles_by_time_.empty())
            return;

        try
        {
            // TF 可能跳过某帧。用最近一次实际发布的云台时间，取同一时刻的关节角和相机位姿。
            const auto latest = tf_buffer_.lookupTransform(
                "base_link", "small_pitch_link", tf2::TimePointZero);
            const rclcpp::Time stamp(latest.header.stamp);
            if (angles_by_time_.count(stamp) == 0)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                                     "[FK Check] Waiting for joint states matching the TF timestamp");
                return;
            }

            const Eigen::Isometry3d T_fk = forwardKinematics(angles_by_time_.at(stamp));
            const auto tf = tf_buffer_.lookupTransform("base_link", "camera_link", stamp);
            const Eigen::Isometry3d T_tf = tf2::transformToEigen(tf);

            const double position_error = (T_fk.translation() - T_tf.translation()).norm();
            const Eigen::Matrix3d relative_rotation = T_fk.linear().transpose() * T_tf.linear();
            const double angle_error = Eigen::AngleAxisd(relative_rotation).angle();
            const bool pass = position_error < 1e-3 && angle_error < 1e-3;
            RCLCPP_INFO(get_logger(), "[FK Check] position=%.6e m, rotation=%.6e rad, %s",
                        position_error, angle_error, pass ? "PASS" : "FAIL");
            angles_by_time_.erase(stamp);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                                 "[FK Check] Waiting for camera transform: %s", ex.what());
        }
    }
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RM2027::ArmorLocalizer>());
    rclcpp::shutdown();
    return 0;
}
