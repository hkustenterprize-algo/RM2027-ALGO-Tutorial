#pragma once
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

namespace RM2027
{
    enum class Posture : int32_t
    {
        MOVE = 0,
        ATTACK = 1,
        DEFENSE = 2
    };
    class SentryControllerComponent : public rclcpp::Node
    {
    public:
        SentryControllerComponent(const rclcpp::NodeOptions & options);

    private:
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
        rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr subscription_;
        int k_cooldown_sec;
        int last_switch_sec = -1;
        int last_request_sec = -1;
        Posture current_posture = Posture::MOVE;

    };
}