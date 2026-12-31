#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sentry_sim_pkg/commands.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"

namespace RM2027 {

class CommandSimulatorComponent : public rclcpp::Node {
 public:
  explicit CommandSimulatorComponent(const rclcpp::NodeOptions& options) : Node("command_simulator", options) {
    int period = declare_parameter<int>("publish_period_ms", 2000);
    pub_ = create_publisher<std_msgs::msg::Int32MultiArray>("/sentry/request", 10);
    timer_ = create_wall_timer(std::chrono::milliseconds(period), [this]() { sendNext(); });
  }

 private:
  void sendNext() {
    Cmd c = cmds_.next();
    std_msgs::msg::Int32MultiArray msg;
    msg.data = {c.t, static_cast<int32_t>(c.p)};
    pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "send t=%d %s", c.t, postureName(c.p).c_str());
  }

  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  CmdList cmds_;
};

}  // namespace RM2027

RCLCPP_COMPONENTS_REGISTER_NODE(RM2027::CommandSimulatorComponent)
