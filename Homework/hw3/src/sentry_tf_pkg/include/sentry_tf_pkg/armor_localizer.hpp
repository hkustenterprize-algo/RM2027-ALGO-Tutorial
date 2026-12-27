#pragma once

#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <visualization_msgs/msg/marker.hpp>
namespace RM2027
{
    class armor_localizer: public rclcpp::Node
    {
        public:
            explicit armor_localizer();
        private:
            void trans_pt_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
            std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
            std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

            rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr pt_sub_;
            rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_world_pt_;
            rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_;
    };
}