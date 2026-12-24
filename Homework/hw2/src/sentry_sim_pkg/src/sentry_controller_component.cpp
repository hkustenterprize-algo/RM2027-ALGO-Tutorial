#include <chrono> // 提供定时器需要的时间间隔类型
#include <memory> // 提供 std::make_shared
#include "sentry_sim_pkg/sentry_controller_component.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "rclcpp_components/register_node_macro.hpp"


namespace RM2027
{
    SentryControllerComponent::SentryControllerComponent(const rclcpp::NodeOptions & options)
        : Node("sentry_controller", options) // 传入节点名称
    {
        // 创建订阅者，订阅 "hello_topic" 主题，队列长度为 1, 并定义回调函数，将接收到的消息打印到终端
        publisher_ = create_publisher<std_msgs::msg::String>("/sentry/result", 10); // 创建发布者，发布到 "hello_topic" 主题，队列长度为 1
        k_cooldown_sec = declare_parameter<int>("cooldown_sec", 5);
        subscription_ = create_subscription<std_msgs::msg::Int32MultiArray>(
            "/sentry/request", 10,
            [this](std_msgs::msg::Int32MultiArray::SharedPtr msg)
            {
                if (msg->data.size() != 2)
                {
                    RCLCPP_WARN(get_logger(), "¿¿¿¿¿¿¿¿¿¿¿¿¿¿ size =  %zu", msg->data.size());
                    return;
                }
                int time_sec = msg->data[0];
                int target = msg->data[1];
                if (time_sec < 0 || time_sec < last_request_sec || target < 0 || target > 2)
                {
                    RCLCPP_WARN(get_logger(), "¿¿¿¿¿¿¿¿¿¿¿¿¿¿");
                    return;
                }
                last_request_sec = time_sec;
                std::string r;
                if (static_cast<Posture>(target) == current_posture)
                    r = "REJECTED_SAME_MODE";
                else if (time_sec - last_switch_sec < k_cooldown_sec && last_switch_sec != -1)
                    r = "REJECTED_COOLDOWN";
                else
                {
                    current_posture = static_cast<Posture>(target);
                    r = "ACCEPTED";
                    last_switch_sec = time_sec;
                }
                switch (current_posture)
                {
                case Posture::MOVE:
                    r += " MOVE";
                    break;
                case Posture::ATTACK:
                    r += " ATTACK";
                    break;
                case Posture::DEFENSE:
                    r += " DEFENSE";
                    break;
                default:
                    r += " GUNMU";
                    break;
                }

                std_msgs::msg::String message;
                message.data = r;
                publisher_->publish(message);
                RCLCPP_INFO(get_logger(), "Time: %d, Target: %d, Result: %s", time_sec, target, r.c_str());
            });
    }
}

RCLCPP_COMPONENTS_REGISTER_NODE(RM2027::SentryControllerComponent);