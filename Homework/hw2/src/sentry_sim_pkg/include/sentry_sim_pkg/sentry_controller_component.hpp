#pragma once
#include<sentry_sim_pkg/custom_sentry_controller.hpp>

namespace RM2027
{
    class SentryControllerComponent:public sentry_controller
    {
        public:
            explicit SentryControllerComponent(const rclcpp::NodeOptions& option=rclcpp::NodeOptions());
    };
}