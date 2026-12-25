#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace RM2027
{
    class GimbalTracker : public rclcpp::Node
    {
        using PointStamped = geometry_msgs::msg::PointStamped;
        using JointState = sensor_msgs::msg::JointState;

    public:
        GimbalTracker()
            : Node("gimbal_tracker"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_, this, false)
        {
            // 先发布零角度，建立相机 TF，模拟视觉才能给出第一个目标。
            state_.name = {"main_gimbal_joint", "small_yaw_joint", "small_pitch_joint"};
            state_.position = {0.0, 0.0, 0.0};
            joint_pub_ = create_publisher<JointState>("/joint_states", 10);
            target_sub_ = create_subscription<PointStamped>(
                "/armor/in_world", 10, [this](const PointStamped &msg) {
                    target_world_ = Eigen::Vector3d(msg.point.x, msg.point.y, msg.point.z);
                });
            timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { timerCallback(); });
        }

    private:
        void updateAngles(const Eigen::Vector3d &p_base)
        {
            // 小 yaw 保持为 0，俯仰轴相对底盘中心向前 0.5 - 0.1 m，向上 0.1 m。
            const double forward = std::hypot(p_base.x(), p_base.y()) - 0.4;
            const double height = p_base.z() - 0.1;
            const double distance = std::hypot(forward, height);
            if (!p_base.allFinite() || forward <= 0.0 || distance <= 0.05)
                return;

            // 主云台可连续旋转，跨过 ±π 时沿最短方向转动。
            const double yaw = std::atan2(p_base.y(), p_base.x());
            state_.position[0] += std::remainder(yaw - state_.position[0], 2.0 * std::acos(-1.0));

            // 绕 +Y 抬头为负。相机比俯仰轴高 0.05 m，沿视线的 0.12 m 不影响角度。
            const double pitch = -std::atan2(height, forward) + std::asin(0.05 / distance);
            state_.position[2] = std::clamp(pitch, -0.523599, 0.523599);
        }

        void timerCallback()
        {
            try
            {
                const auto tf = tf_buffer_.lookupTransform("world", "base_link", tf2::TimePointZero);
                if (tf.header.stamp == state_.header.stamp)
                    return;

                if (target_world_)
                {
                    const Eigen::Isometry3d T_world_base = tf2::transformToEigen(tf);
                    const Eigen::Vector3d p_base = T_world_base.inverse() * (*target_world_);
                    updateAngles(p_base);
                }

                state_.header.stamp = tf.header.stamp;
                joint_pub_->publish(state_);
            }
            catch (const tf2::TransformException &ex)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                                     "Waiting for world -> base_link: %s", ex.what());
            }
        }

        tf2_ros::Buffer tf_buffer_;
        tf2_ros::TransformListener tf_listener_;
        std::optional<Eigen::Vector3d> target_world_;
        JointState state_;
        rclcpp::Publisher<JointState>::SharedPtr joint_pub_;
        rclcpp::Subscription<PointStamped>::SharedPtr target_sub_;
        rclcpp::TimerBase::SharedPtr timer_;
    };
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RM2027::GimbalTracker>());
    rclcpp::shutdown();
    return 0;
}
