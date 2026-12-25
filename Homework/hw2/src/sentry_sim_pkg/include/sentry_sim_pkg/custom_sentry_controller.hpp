#pragma once

#include<sentry_sim_pkg/types.hpp>
#include<chrono>
#include<memory>
#include<functional>
#include<rclcpp/rclcpp.hpp>
#include "std_msgs/msg/string.hpp"
#include<std_msgs/msg/int32_multi_array.hpp>  
#include "sentry_sim_interface/msg/posture_request.hpp"
namespace RM2027
{
    class sentry_controller: public rclcpp::Node
    {
        public:
            sentry_controller(const rclcpp::NodeOptions& option=rclcpp::NodeOptions());
            void subscription_callback(sentry_sim_interface::msg::PostureRequest::SharedPtr message);
            // SwitchResult switchPosture(int time_ms, Posture target);
    
        private:
            Posture current_posture_;
            int last_switch_time_ms_,last_valid_time_ms_,cooldown_sec_;
            rclcpp::Subscription<sentry_sim_interface::msg::PostureRequest>::SharedPtr subscription_;
            rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
        };
}