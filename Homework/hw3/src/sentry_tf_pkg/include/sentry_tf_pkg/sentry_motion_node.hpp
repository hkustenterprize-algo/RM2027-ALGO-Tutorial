#ifndef SENTRY_TF_PKG__SENTRY_MOTION_NODE_HPP_
#define SENTRY_TF_PKG__SENTRY_MOTION_NODE_HPP_

#include <cstdint>
#include <memory>
#include <Eigen/Geometry>
#include <functional>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include "tf2/convert.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_eigen/tf2_eigen.hpp"

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace RM2027
{
class SentryMotionNode : public rclcpp::Node
{
public:
    SentryMotionNode();

private:
    void timerCallback();
    rclcpp::TimerBase::SharedPtr timer_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
    rclcpp::Time start_time_;

};
} //namespace RM2027

#endif  // SENTRY_TF_PKG__SENTRY_MOTION_NODE_HPP_