#include <memory>  
#include "sentry_sim_pkg/sentry_controller.hpp"


int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<RM2027::SentryControllerComponent>(
        rclcpp::NodeOptions());

    rclcpp::spin(node);
    return 0;
}