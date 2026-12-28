#include "sentry_tf_pkg/sentry_motion_node.hpp"

#include <chrono>
#include <cmath>
#include <memory>

namespace RM2027
{
SentryMotionNode::SentryMotionNode() : Node("sentry_motion_node")
{
    start_time_ = this->now();

    //创建broadcaster
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    //创建joint_states publisher
    joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);

    //创建定时器
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50), std::bind(&SentryMotionNode::timerCallback, this));
        
}

void SentryMotionNode::timerCallback()
{
    //计算当前时间
    rclcpp::Time now = this->now();
    double t = (now - start_time_).seconds();

    //广播
    geometry_msgs::msg::TransformStamped transform_stamped;
    transform_stamped.header.stamp = now;
    transform_stamped.header.frame_id = "world";
    transform_stamped.child_frame_id = "base_link";

    //平移
    transform_stamped.transform.translation.x = 0.8 * std::cos(0.3 * t);
    transform_stamped.transform.translation.y = 0.8 * std::sin(0.3 * t);
    transform_stamped.transform.translation.z = 0.2;

    //旋转
    const double psi = 0.2 * t;
    Eigen::Quaterniond q_eigen(Eigen::AngleAxisd(psi, Eigen::Vector3d::UnitZ()));

    //写入四元数
    transform_stamped.transform.rotation = tf2::toMsg(q_eigen);

    //广播
    tf_broadcaster_->sendTransform(transform_stamped);

    // 发布 joint_states
    sensor_msgs::msg::JointState joint_state;
    joint_state.header.stamp = now;
    joint_state.name = {
        "main_gimbal_joint",
        "small_yaw_joint",
        "small_pitch_joint"
    };
    joint_state.position = {
        0.5 * t,
        0.35 * std::sin(1.5 * t),
        0.25 * std::sin(2.0 * t)
    };
    joint_pub_->publish(joint_state);

}
} //namespace RM2027

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RM2027::SentryMotionNode>();
  rclcpp::spin(node);
  return 0;
}