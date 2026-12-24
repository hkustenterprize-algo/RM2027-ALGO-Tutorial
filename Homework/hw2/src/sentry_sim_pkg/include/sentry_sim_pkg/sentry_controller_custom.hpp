#pragma once
#include "rclcpp/rclcpp.hpp"
#include "sentry_sim_interfaces/msg/posture_request.hpp"
#include "std_msgs/msg/string.hpp"

namespace RM2027
{
    class SentryControllerCustom : public rclcpp::Node
    {
    public:
        SentryControllerCustom();

    private:
        enum class Posture : int32_t
        {
            MOVE = 0,
            ATTACK = 1,
            DEFENSE = 2
        };

        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
        rclcpp::Subscription<sentry_sim_interfaces::msg::PostureRequest>::SharedPtr subscription_;
        int k_cooldown_sec;
        int last_switch_sec = -1;
        int last_request_sec = -1;
        Posture current_posture = Posture::MOVE;
    };
}
