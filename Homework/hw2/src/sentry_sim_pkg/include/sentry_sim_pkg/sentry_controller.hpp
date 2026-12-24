#pragma once
#include "sentry_sim_pkg/RM2027.hpp"

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

#include <memory>
namespace RM2027
{


class SentryController: public rclcpp::Node{

public: 
    explicit SentryController(
        const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
    rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr request_subscription_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr result_publisher_; 

    std::int32_t cooldown_sec_ = 5;

    RM2027::Posture current_pos_ = RM2027::Posture::MOVE;
    
    std::int32_t last_switch_time_ = 0;
    std::int32_t last_request_time_ = 0;

    std::int32_t switch_count_ = 0;

    void request_timer_callback(std_msgs::msg::Int32MultiArray::ConstSharedPtr msg);
};

}
