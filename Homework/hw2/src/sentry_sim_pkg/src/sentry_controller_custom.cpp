#include <memory>
#include <string>
#include "sentry_sim_pkg/sentry_controller_custom.hpp"

namespace RM2027
{
    SentryControllerCustom::SentryControllerCustom()
        : Node("custom_sentry_controller")
    {
        publisher_ = create_publisher<std_msgs::msg::String>("/sentry/result", 10);
        k_cooldown_sec = declare_parameter<int>("cooldown_sec", 5);
        subscription_ = create_subscription<sentry_sim_interfaces::msg::PostureRequest>(
            "/sentry/custom_request", 10,
            [this](sentry_sim_interfaces::msg::PostureRequest::SharedPtr msg)
            {
                int time_sec = msg->time_sec;
                int target = msg->posture;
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

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RM2027::SentryControllerCustom>();
    rclcpp::spin(node);
    return 0;
}
