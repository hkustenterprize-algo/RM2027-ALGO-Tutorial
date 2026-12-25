#include "sentry_tf_pkg/sentry_motion_node.hpp"


namespace RM2027
{

SentryMotionNode::SentryMotionNode()
: Node("sentry_motion_node"), motion_start_time_(this->now())
{
    motion_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    joint_publisher_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

    motion_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50), 
    [this]() {
        const auto now = this->now();
        const double t = (now - motion_start_time_).seconds();

        chassisTF(now, t); 
        publishJoint(now, t);
     }
    );
}

void SentryMotionNode::chassisTF(const rclcpp::Time &now, double t){

    // 构建变换消息（类型 geometry_msgs::msg::TransformStamped）
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = now;
    transform.header.frame_id = "world";
    transform.child_frame_id = "base_link";

    transform.transform.translation.x = 0.8 * std::cos(0.3 * t);
    transform.transform.translation.y = 0.8 * std::sin(0.3 * t);
    transform.transform.translation.z = 0.2;

    Eigen::AngleAxisd rotation_z(0.2 * t, Eigen::Vector3d::UnitZ());

    Eigen::Quaterniond q(rotation_z);

    transform.transform.rotation = tf2::toMsg(q);

    motion_broadcaster_->sendTransform(transform);

}

void SentryMotionNode::publishJoint(const rclcpp::Time &now, double t){

    auto msg = sensor_msgs::msg::JointState();
    msg.header.stamp = now;
    msg.name = {"main_gimbal_joint", "small_yaw_joint", "small_pitch_joint"};
    msg.position = {0.5 * t, 0.35 * std::sin(1.5 * t), 0.25 * std::sin(2.0 * t)};

    joint_publisher_->publish(msg);
    // RCLCPP_INFO(get_logger(), "Published: joint_state!")
}

}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RM2027::SentryMotionNode>());
    rclcpp::shutdown();
    return 0;
}