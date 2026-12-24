#include "sentry_sim_pkg/command_simulator.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<RM2027::CommandSimulator>();

    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}