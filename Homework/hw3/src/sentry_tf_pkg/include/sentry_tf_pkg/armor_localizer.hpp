#ifndef SENTRY_TF_PKG__ARMOR_LOCALIZER_HPP_
#define SENTRY_TF_PKG__ARMOR_LOCALIZER_HPP_

#include <memory>
#include <string>
#include <vector>
#include <Eigen/Geometry>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "visualization_msgs/msg/marker.hpp"

#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2_eigen/tf2_eigen.hpp"

namespace RM2027
{
class ArmorLocalizer : public rclcpp::Node
{
public:
    ArmorLocalizer();
private:
    //订阅in_camera回调，并定位和发红球
    void armorCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg);

    //订阅joint_states回调，并缓存关节状态
    void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

    //正运动学校验
    void fkCheckCallback();

    //URDF转换Eigen
    static Eigen::Isometry3d makeOrigin(
        double x, double y, double z,
        double roll, double pitch, double yaw);
    
    //TF2 相关
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    //订阅与发布
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr armor_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr world_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;

    //校验定时器
    rclcpp::TimerBase::SharedPtr fk_timer_;
    
    //关节状态缓存相关量
    bool has_joint_state_ = false;
    rclcpp::Time joint_stamp_;
    double q_main_ = 0.0;
    double q_yaw_ = 0.0;
    double q_pitch_ = 0.0;

};
} //namespace RM2027

#endif  // SENTRY_TF_PKG__ARMOR_LOCALIZER_HPP_