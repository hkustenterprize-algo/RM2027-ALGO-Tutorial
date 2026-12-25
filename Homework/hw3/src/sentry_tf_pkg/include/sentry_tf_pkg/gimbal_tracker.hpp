#include "Eigen/Dense"
#include "Eigen/Geometry"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include <geometry_msgs/msg/point_stamped.hpp>
#include <memory>
#include <rclcpp/time.hpp>
#include <rclcpp/timer.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>

namespace RM2027 {
class GimbleTracker : public rclcpp::Node {
public:
  GimbleTracker();

private:
  void publish_joint_state();
  void lookup_transform_head();

  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr
      in_world_subscription_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr tf_timer_;

  rclcpp::Time start_;
  std::queue<std::pair<const sensor_msgs::msg::JointState, const rclcpp::Time>>
      cache;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;

  rclcpp::TimerBase::SharedPtr publish_timer_;

  std::vector<double> position = {0.0, 0.0, 0.0};
};
} // namespace RM2027