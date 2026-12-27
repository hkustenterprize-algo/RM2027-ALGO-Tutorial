#include<sentry_tf_pkg/sentry_motion_node.hpp>
namespace RM2027
{
    sentry_motion_node::sentry_motion_node():
    Node("sentry_motion_node"),start_time_(this->now())
    {
        broadcaster_=std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        joint_publisher_=create_publisher<sensor_msgs::msg::JointState>("/joint_states",10);
        timer_=create_wall_timer(std::chrono::milliseconds(50),
        std::bind(&sentry_motion_node::publish_callback,this));
    }
    void sentry_motion_node::tf_publish(const rclcpp::Time now,const double duration)
    {
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp=now;
        transform.header.frame_id="world";
        transform.child_frame_id="base_link";
        transform.transform.translation.x=0.8*std::cos(0.3*duration);
        transform.transform.translation.y=0.8*std::sin(0.3*duration);
        transform.transform.translation.z=0.2;

        const Eigen::AngleAxisd yaw(0.2*duration,Eigen::Vector3d::UnitZ());
        const Eigen::Quaterniond q(yaw);
        transform.transform.rotation=tf2::toMsg(q);
        broadcaster_->sendTransform(transform);
    }
    void sentry_motion_node::joint_sta_publish(const rclcpp::Time now,const double t)
    {
        sensor_msgs::msg::JointState sta;
        sta.header.stamp=now;
        sta.name={"main_gimbal_joint", "small_yaw_joint", "small_pitch_joint"};
        sta.position={0.5 * t, 0.35 * std::sin(1.5 * t), 0.25 * std::sin(2.0 * t)};
        joint_publisher_->publish(sta);
    }
    void sentry_motion_node::publish_callback()
    {
        const auto now=this->now();
        const double duration=(now-start_time_).seconds();
        tf_publish(now,duration); joint_sta_publish(now,duration);
    }
}
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RM2027::sentry_motion_node>());
  rclcpp::shutdown();
  return 0;
}