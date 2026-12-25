#pragma once

#include <map>
#include <string>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace RM2027
{
    class ArmorLocalizer : public rclcpp::Node
    {
    public:
        ArmorLocalizer();

    private:
        using PointStamped = geometry_msgs::msg::PointStamped;
        using JointState = sensor_msgs::msg::JointState;
        using Marker = visualization_msgs::msg::Marker;

        struct JointAngles
        {
            double main_yaw;
            double small_yaw;
            double small_pitch;
        };

        void armorCallback(const PointStamped &msg);
        void publishMarker(const PointStamped &world_point);
        void jointCallback(const JointState &msg);
        static bool readAngle(const JointState &msg, const std::string &name, double &angle);
        static Eigen::Isometry3d forwardKinematics(const JointAngles &angles);
        void checkForwardKinematics();

        tf2_ros::Buffer tf_buffer_;
        tf2_ros::TransformListener tf_listener_;
        rclcpp::Subscription<PointStamped>::SharedPtr armor_sub_;
        rclcpp::Publisher<PointStamped>::SharedPtr world_pub_;
        rclcpp::Publisher<Marker>::SharedPtr marker_pub_;
        rclcpp::Subscription<JointState>::SharedPtr joint_sub_;
        rclcpp::TimerBase::SharedPtr fk_timer_;
        std::map<rclcpp::Time, JointAngles> angles_by_time_;
    };
}
