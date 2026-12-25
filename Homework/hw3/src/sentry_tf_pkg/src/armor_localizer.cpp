#include "sentry_tf_pkg/armor_localizer.hpp"

namespace RM2027
{

class ArmorLocalizer::ArmorLocalizer()
: Node("armor_localizer")
{
    buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_, this, false);

    // timer_ = this->create_wall_timer(std::chrono::milliseconds(500), [this]() {lookupTransform(); });

    armor_subscription_ = create_subscription<geometry_msgs::msg::PointStamped>(
        "/armor/in_camera",
        10,
        [this](std_msgs::msg::PointStamped::SharedPtr msg){
            lookupTransform(msg);
            RCLCPP_INFO(get_logger(), "Received: %s", msg->data.c_str());
        }
    )

    in_world_publisher_ = create_publisher<std_msgs::msg::PointStamped>("/armor/in_world")
    marker_publisher_ = create_publisher<visualization_msgs::msg::Marker>("/armor/marker")

}


void ArmorLocalizer::lookupTransform(std_msgs::msg::PointStamped::SharedPtr msg){

    const auto now = this->now();

    try {
        
        const auto transform = buffer_->lookupTransform("world", msg->header.frame_id, tf2::TimePointZero)  //(target_frame, source_frame, time)
        const auto & position = transform.transform.translation;
        
        Eigen::Vector3d p_cam = tf2::transformToEigen(position);
        Eigen::Isometry3d transform_cam2world = tf2::transformToEigen(transform);

        Eigen::Vector3d p_world = transform_cam2world * p_cam;
        

        auto in_world_msg = std_msgs::msg::PointStamped();
        in_world_msg.stamp = now;
        in_world_msg.frame_id = "world";
        in_world_msg.x = p_world.x();
        in_world_msg.y = p_world.y();
        in_world_msg.z = p_world.z();

        auto marker_msg = visualization_msgs::msg::Marker();
        marker_msg.;

        in_world_publisher_->publish(in_world_msg);
        marker_publisher_->publish(marker_msg);

        RCLCPP_INFO(get_logger);
    }catch (const tf2::TransformException & ex) {
        RCLCPP_WARN(get_logger(), "Waiting for transform moving_frame -> world: %s", ex.what());
    }
}


}