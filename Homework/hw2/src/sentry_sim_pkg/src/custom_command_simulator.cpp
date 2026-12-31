#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "sentry_sim_interfaces/msg/posture_request.hpp"
#include "sentry_sim_pkg/commands.hpp"

namespace RM2027 {

using sentry_sim_interfaces::msg::PostureRequest;

class CustomCommandSimulator : public rclcpp::Node {
 public:
  CustomCommandSimulator() : Node("custom_command_simulator") {
    int period = declare_parameter<int>("publish_period_ms", 2000);
    pub_ = create_publisher<PostureRequest>("/sentry/custom_request", 10);
    timer_ = create_wall_timer(std::chrono::milliseconds(period), [this]() { sendNext(); });
  }

 private:
  void sendNext() {
    Cmd c = cmds_.next();
    PostureRequest msg;
    msg.time_sec = c.t;
    msg.posture = static_cast<int32_t>(c.p);
    pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "send t=%d %s", c.t, postureName(c.p).c_str());
  }

  rclcpp::Publisher<PostureRequest>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  CmdList cmds_;
};

}  // namespace RM2027

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RM2027::CustomCommandSimulator>());
  rclcpp::shutdown();
  return 0;
}
