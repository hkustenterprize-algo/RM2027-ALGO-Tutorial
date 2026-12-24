#pragma once

#include<sentry_sim_pkg/types.hpp>
#include<chrono>
#include<memory>
#include<functional>
#include<rclcpp/rclcpp.hpp>
#include "std_msgs/msg/string.hpp"
#include<std_msgs/msg/int32_multi_array.hpp>  
namespace RM2027
{
    class sentry_monitor: public rclcpp::Node
    {
        public:
            sentry_monitor();
            void subscription_callback(std_msgs::msg::String::SharedPtr msg);
            // SwitchResult switchPosture(int time_ms, Posture target);
    
        private:
            int valid_cnt_,acc_cnt_,rej_cnt_;
            rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
            rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
        };
}