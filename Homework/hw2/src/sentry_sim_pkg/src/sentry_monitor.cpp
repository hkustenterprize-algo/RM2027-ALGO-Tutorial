#include "sentry_sim_pkg/sentry_monitor.hpp"
#include <sstream>
#include <string>

namespace RM2027
{
    SentryMonitor::SentryMonitor()
        : Node("sentry_monitor") // 传入节点名称
    {
        // 创建订阅者，订阅 "hello_topic" 主题，队列长度为 1, 并定义回调函数，将接收到的消息打印到终端
        subscription_ = create_subscription<std_msgs::msg::String>(
            "/sentry/result", 10,
            [this](std_msgs::msg::String::SharedPtr msg)
            {
                std::istringstream iss(msg->data);
                std::string result, posture, extra;
                if (!(iss >> result >> posture) || (iss >> extra))
                {
                    RCLCPP_WARN(get_logger(), "Expected a result and a posture: %s", msg->data.c_str());
                    return;
                }

                const bool valid_result = result == "ACCEPTED" || result == "REJECTED_COOLDOWN" || result == "REJECTED_SAME_MODE";
                const bool valid_posture = posture == "MOVE" || posture == "ATTACK" || posture == "DEFENSE";
                if (!valid_result || !valid_posture)
                {
                    RCLCPP_WARN(get_logger(), "Unknown result or posture: %s", msg->data.c_str());
                    return;
                }

                RCLCPP_INFO(get_logger(), "Received: %s", msg->data.c_str());
                if (result == "ACCEPTED")
                    accepted_count++;
                else
                    rejected_count++;
                if (accepted_count + rejected_count == 6)
                {
                    RCLCPP_INFO(get_logger(), "Accepted Count: %d, Rejected Count: %d", accepted_count, rejected_count);
                    accepted_count = rejected_count = 0;
                }
            });
    }
}
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RM2027::SentryMonitor>();
    rclcpp::spin(node);
    return 0;
}