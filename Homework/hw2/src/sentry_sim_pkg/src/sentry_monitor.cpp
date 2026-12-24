#include "sentry_sim_pkg/sentry_monitor.hpp"

#include <functional>
#include <sstream>
#include <string>

namespace RM2027
{

SentryMonitor::SentryMonitor()
: Node("sentry_monitor")
{
    result_subscription_ = create_subscription<std_msgs::msg::String>(
        "/sentry/result", 10,
        std::bind(&SentryMonitor::request_timer_callback, this, std::placeholders::_1));    //占位符留位置给参数传入
}


void SentryMonitor::request_timer_callback(std_msgs::msg::String::ConstSharedPtr msg){
    std::istringstream iss(msg->data);
    std::string result_str, posture_str, extra;

    // 必须恰好有两个字段。
    if (!(iss >> result_str >> posture_str) || (iss >> extra)) {
        RCLCPP_WARN(get_logger(), "Invalid result format: %s", msg->data.c_str());
        return;
    }

    const bool valid_result = result_str == "ACCEPTED" ||
                              result_str == "REJECTED_COOLDOWN" ||
                              result_str == "REJECTED_SAME_MODE";
    const bool valid_posture = posture_str == "MOVE" ||
                               posture_str == "ATTACK" ||
                               posture_str == "DEFENSE";
    if (!valid_result || !valid_posture) {
        RCLCPP_WARN(get_logger(), "Unknown result or posture: %s", msg->data.c_str());
        return;
    }

    RCLCPP_INFO(get_logger(), "%s", msg->data.c_str());
    ++msg_count_;
    if (result_str == "ACCEPTED") {
        ++success_count_;
    }

    if (msg_count_ == 6) {
        RCLCPP_INFO(get_logger(), "success_num=%d, failure_num=%d",
                    success_count_, msg_count_ - success_count_);
        msg_count_ = 0;
        success_count_ = 0;
    }
}

}


int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RM2027::SentryMonitor>());
    rclcpp::shutdown();
    return 0;
}