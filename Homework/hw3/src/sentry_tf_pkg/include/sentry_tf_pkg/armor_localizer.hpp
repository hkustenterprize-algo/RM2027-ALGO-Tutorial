#include "geometry_msgs/msg/point_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <memory>
#include <queue>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace RM2027 {
class ArmorLocalizer : public rclcpp::Node {
public:
  ArmorLocalizer();

private:
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr
      incamera_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr
      joint_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr
      in_world_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
      marker_publisher_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr tf_timer_;

  rclcpp::Time start_;
  std::queue<std::pair<const sensor_msgs::msg::JointState, const rclcpp::Time>>
      cache;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace RM2027