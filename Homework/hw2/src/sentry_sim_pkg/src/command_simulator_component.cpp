#include "sentry_sim_pkg/command_simulator_component.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace RM2027 {

CommandSimulatorComponent::CommandSimulatorComponent(
    const rclcpp::NodeOptions & options)
: CommandSimulator(options)
{
}

}

RCLCPP_COMPONENTS_REGISTER_NODE(RM2027::CommandSimulatorComponent)