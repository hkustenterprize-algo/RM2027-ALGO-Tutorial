#include <chrono>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

class Tf2Listener : public rclcpp::Node
{
public:
  Tf2Listener()
  : Node("hello_tf2_listener")
  {
    // 创建tf2缓冲区和监听器，用于接收和缓存变换信息
    buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_, this, false);
    // 创建定时器，每隔500毫秒，通过节点内的回调函数查找变换
    timer_ = this->create_wall_timer(std::chrono::milliseconds(500), [this]() { lookupTransform(); });
  }

private:
  void lookupTransform()
  {
    try {
      // 尝试查找从 moving_frame 相对于 world 的变换
      const auto transform =
        buffer_->lookupTransform("world", "moving_frame", tf2::TimePointZero);
      const auto & position = transform.transform.translation;
      // 打印出变换的平移部分
      RCLCPP_INFO(
        this->get_logger(), "moving_frame -> world: x=%.2f, y=%.2f, z=%.2f",
        position.x, position.y, position.z);
    } catch (const tf2::TransformException & ex) {
      // 如果查找变换失败，捕获异常并打印警告信息
      RCLCPP_WARN(
        this->get_logger(), "Waiting for transform moving_frame -> world: %s", ex.what());
    }
  }

  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Tf2Listener>());
  rclcpp::shutdown();
  return 0;
}
