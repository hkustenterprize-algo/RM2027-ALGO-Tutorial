#pragma once
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace RM2027
{
    class SentryMonitor : public rclcpp::Node
    {
    public:
        SentryMonitor();
    private:
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
        int accepted_count = 0;
        int rejected_count = 0;
    };
}