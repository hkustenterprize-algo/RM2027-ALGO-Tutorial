#pragma once
#include "sentry_sim_pkg/RM2027.hpp"

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include <memory>
namespace RM2027
{

class SentryMonitor : public rclcpp::Node{

public:
    SentryMonitor();

private:
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr result_subscription_;
    void request_timer_callback(std_msgs::msg::String::ConstSharedPtr msg);

    std::int16_t msg_count_ = 0;
    std::int16_t success_count_ = 0;
};

}