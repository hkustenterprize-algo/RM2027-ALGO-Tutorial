#pragma once
#include "rclcpp/rclcpp.hpp"
#include "sentry_sim_interfaces/msg/posture_request.hpp"

namespace RM2027
{
    class CommandSimulatorCustom : public rclcpp::Node
    {
    public:
        CommandSimulatorCustom();

    private:
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::Publisher<sentry_sim_interfaces::msg::PostureRequest>::SharedPtr publisher_;
        int period_ms_;
        int index_ = 0;
        int round_offset_sec_ = 0;
    };
}