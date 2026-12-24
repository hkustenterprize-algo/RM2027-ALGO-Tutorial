#include "sentry_sim_pkg/sentry_controller.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RM2027::SentryController>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
