#include <chrono>
#include <cmath>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

class JointStatePublisher : public rclcpp::Node
{
public:
  JointStatePublisher() : Node("hello_urdf_joint_publisher"), start_(now())
  {
    publisher_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);

    publish_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { publishState(); });
    tf_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() { lookupHeadTransform(); });
  }

private:
  void publishState()
  {
    const auto stamp = now();
    const double t = (stamp - start_).seconds();

    // 构造关节状态消息(更新URDF中的动态关节角度)
    sensor_msgs::msg::JointState state;
    state.header.stamp = stamp;
    // 关节名称列表
    state.name = {"main_gimbal_joint", "small_yaw_joint", "small_pitch_joint"};
    // 关节角度列表
    state.position = {0.5 * t, 0.3 * std::sin(3.0 * t), 0.2 * std::sin(5.0 * t)};
    publisher_->publish(state);
  }

  void lookupHeadTransform()
  {
    try {
      // 查询末端(pitch)坐标系相对于底盘的最新位姿。
      const auto transform = tf_buffer_->lookupTransform(
        "base_link", "small_pitch_link", tf2::TimePointZero);
      const auto & position = transform.transform.translation;
      const auto & rotation = transform.transform.rotation;
      RCLCPP_INFO(
        get_logger(), "small_pitch_link in base_link: position=(%.3f, %.3f, %.3f), "
        "quaternion=(x=%.3f, y=%.3f, z=%.3f, w=%.3f)",
        position.x, position.y, position.z, rotation.x, rotation.y, rotation.z, rotation.w);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "等待机器人 TF: %s", ex.what());
    }
  }

  rclcpp::Time start_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<JointStatePublisher>());
  rclcpp::shutdown();
  return 0;
}
