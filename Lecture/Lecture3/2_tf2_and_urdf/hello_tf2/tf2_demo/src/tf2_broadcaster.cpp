#include <chrono>
#include <cmath>
#include <memory>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

using namespace std::chrono_literals;

class Tf2Broadcaster : public rclcpp::Node
{
public:
  Tf2Broadcaster()
  : Node("tf2_broadcaster"), start_time_(this->now())
  {
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    timer_ = this->create_wall_timer(100ms, [this]() { publishTransform(); });
  }

private:
  void publishTransform()
  {
    const auto now = this->now();
    const double elapsed = (now - start_time_).seconds();
    const double yaw = 0.5 * elapsed;

    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = now;
    transform.header.frame_id = "world";
    transform.child_frame_id = "moving_frame";
    transform.transform.translation.x = 1.0;
    transform.transform.translation.y = std::sin(elapsed);
    transform.transform.translation.z = 0.5;
    transform.transform.rotation.z = std::sin(yaw / 2.0);
    transform.transform.rotation.w = std::cos(yaw / 2.0);

    broadcaster_->sendTransform(transform);
  }

  rclcpp::Time start_time_;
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
