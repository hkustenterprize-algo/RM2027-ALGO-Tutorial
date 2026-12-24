#pragma once
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"

namespace RM2027
{
    class CommandSimulatorComponent : public rclcpp::Node
    {
    public:
        CommandSimulatorComponent(const rclcpp::NodeOptions & options);

    private:
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr publisher_;
        int period_ms_;
        int index_ = 0;
        int round_offset_sec_ = 0;
    };
}