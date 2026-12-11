#include <chrono>
#include <cmath>
#include <memory>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

class Tf2Broadcaster : public rclcpp::Node
{
public:
  Tf2Broadcaster()
  : Node("hello_tf2_broadcaster"), start_time_(this->now())
  {
    // 创建tf2广播器
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    // 创建定时器，每100ms发布一次变换
    timer_ = this->create_wall_timer(std::chrono::milliseconds(100), [this]() { publishTransform(); });
  }

private:
  void publishTransform()
  {
    // 计算从节点启动到当前的时间差，用于生成动态的变换
    const auto now = this->now();
    const double elapsed = (now - start_time_).seconds();
    const double yaw = 0.5 * elapsed;

    // 构建变换消息（类型 geometry_msgs::msg::TransformStamped）
    geometry_msgs::msg::TransformStamped transform;
    // 设置时间辍
    transform.header.stamp = now;
    // 设置父坐标系、子坐标系名称
    transform.header.frame_id = "world";
    transform.child_frame_id = "moving_frame";
    // 设置平移：固定x和z，y随时间变化
    transform.transform.translation.x = 1.0;
    transform.transform.translation.y = std::sin(elapsed);
    transform.transform.translation.z = 0.5;
    // 设置旋转：绕z轴旋转，角度随时间变化
    transform.transform.rotation.z = std::sin(yaw / 2.0);
    transform.transform.rotation.w = std::cos(yaw / 2.0);

    // 发送变换消息给tf2系统
    broadcaster_->sendTransform(transform);
  }

  rclcpp::Time start_time_; // 节点启动时间
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Tf2Broadcaster>());
  rclcpp::shutdown();
  return 0;
}
