#include <chrono>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

using namespace std::chrono_literals;

class Tf2Listener : public rclcpp::Node
{
public:
  Tf2Listener()
  : Node("tf2_listener")
  {
    buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_, this, false);
    timer_ = this->create_wall_timer(500ms, [this]() { lookupTransform(); });
  }

private:
  void lookupTransform()
  {
    try {
      const auto transform =
        buffer_->lookupTransform("world", "moving_frame", tf2::TimePointZero);
      const auto & position = transform.transform.translation;
      RCLCPP_INFO(
        this->get_logger(), "world -> moving_frame: x=%.2f, y=%.2f, z=%.2f",
        position.x, position.y, position.z);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(
        this->get_logger(), "Waiting for transform world -> moving_frame: %s", ex.what());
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
