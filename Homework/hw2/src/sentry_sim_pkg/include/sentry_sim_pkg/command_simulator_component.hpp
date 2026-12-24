#pragma once
#include<sentry_sim_pkg/command_simulator.hpp>

namespace RM2027
{
    class CommandSimulatorComponent:public command_simulator
    {
        public:
            explicit CommandSimulatorComponent(const rclcpp::NodeOptions& option=rclcpp::NodeOptions());
    };
}