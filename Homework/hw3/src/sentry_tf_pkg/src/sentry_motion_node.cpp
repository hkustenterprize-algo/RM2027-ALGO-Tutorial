#include "sentry_tf_pkg/sentry_motion_node.hpp"

#include <chrono>
#include <cmath>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

namespace RM2027
{
    SentryMotionNode::SentryMotionNode()
        : Node("sentry_motion_node"), start_time_(this->now())
    {
        broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        publisher_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
        timer_ = this->create_wall_timer(std::chrono::milliseconds(50), [this]()
                                         { timerCallback(); });
    }
    void SentryMotionNode::timerCallback()
    {
        // 计算从节点启动到当前的时间差，用于生成动态的变换
        const auto now = this->now();
        const double elapsed = (now - start_time_).seconds();
        const double yaw = 0.2 * elapsed;

        // 构建变换消息（类型 geometry_msgs::msg::TransformStamped）
        geometry_msgs::msg::TransformStamped transform;
        // 设置时间辍
        transform.header.stamp = now;
        // 设置父坐标系、子坐标系名称
        transform.header.frame_id = "world";
        transform.child_frame_id = "base_link";
        // 设置平移：固定x和z，y随时间变化
        transform.transform.translation.x = 0.8 * std::cos(0.3 * elapsed);
        transform.transform.translation.y = 0.8 * std::sin(0.3 * elapsed);
        transform.transform.translation.z = 0.2;

        // 1. 用轴角构造：绕 z 轴转 90 度的旋转
        Eigen::AngleAxisd angle_axis(yaw, Eigen::Vector3d::UnitZ());
        Eigen::Matrix3d rotation_matrix = angle_axis.toRotationMatrix();

        // 2. 转成四元数
        Eigen::Quaterniond quaternion(rotation_matrix);

        transform.transform.rotation = tf2::toMsg(quaternion);
        // 发送变换消息给tf2系统
        broadcaster_->sendTransform(transform);

        // 构造关节状态消息(更新URDF中的动态关节角度)
        sensor_msgs::msg::JointState state;
        state.header.stamp = now;
        // 关节名称列表
        state.name = {"main_gimbal_joint", "small_yaw_joint", "small_pitch_joint"};
        // 关节角度列表
        state.position = {0.5 * elapsed, 0.35 * std::sin(1.5 * elapsed), 0.25 * std::sin(2.0 * elapsed)};
        publisher_->publish(state);
    }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RM2027::SentryMotionNode>());
  rclcpp::shutdown();
  return 0;
}