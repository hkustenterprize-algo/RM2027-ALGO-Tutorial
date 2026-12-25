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
    class command_simulator: public rclcpp::Node
    {
        public:
            command_simulator(const rclcpp::NodeOptions& option=rclcpp::NodeOptions());
            void publish_callback();
    
        private:
            rclcpp::TimerBase::SharedPtr timer_;
            rclcpp::Publisher<sentry_sim_interface::msg::PostureRequest>::SharedPtr publisher_;
            int msg_cnt,round_offset_sec;
            int sim_tim_[6]={0,3,5,9,10,15};
            int sim_pos_[6]={1,2,2,0,0,2};
            int publish_period_ms_;
    };
}