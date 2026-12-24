#include "sentry_sim_pkg/sentry_controller_component.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace RM2027 {

SentryControllerComponent::SentryControllerComponent(
    const rclcpp::NodeOptions & options)
: SentryController(options)
{
}

}

RCLCPP_COMPONENTS_REGISTER_NODE(RM2027::SentryControllerComponent)
