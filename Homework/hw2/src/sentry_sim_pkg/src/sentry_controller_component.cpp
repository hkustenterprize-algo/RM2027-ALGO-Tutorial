#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sentry_sim_pkg/sentry.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

namespace RM2027 {

class SentryControllerComponent : public rclcpp::Node {
 public:
  explicit SentryControllerComponent(const rclcpp::NodeOptions& options) : Node("sentry_controller", options) {
    sentry_.cooldown = declare_parameter<int>("cooldown_sec", 5);
    pub_ = create_publisher<std_msgs::msg::String>("/sentry/result", 10);
    sub_ = create_subscription<std_msgs::msg::Int32MultiArray>(
        "/sentry/request", 10, [this](const std_msgs::msg::Int32MultiArray& msg) { onRequest(msg); });
  }

 private:
  void onRequest(const std_msgs::msg::Int32MultiArray& msg) {
    if (msg.data.size() != 2) {
      RCLCPP_WARN(get_logger(), "need 2 numbers, got %zu", msg.data.size());
      return;
    }
    int t = msg.data[0];
    int p = msg.data[1];
    if (!sentry_.valid(t, p)) {
      RCLCPP_WARN(get_logger(), "bad request t=%d posture=%d, last t=%d", t, p, sentry_.last_req);
      return;
    }

    Posture target = static_cast<Posture>(p);
    SwitchResult res = sentry_.trySwitch(t, target);

    std_msgs::msg::String out;
    out.data = resultName(res) + " " + postureName(sentry_.cur);
    pub_->publish(out);
    RCLCPP_INFO(get_logger(), "t=%d want %s: %s", t, postureName(target).c_str(), out.data.c_str());
  }

  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  Sentry sentry_;
};

}  // namespace RM2027

RCLCPP_COMPONENTS_REGISTER_NODE(RM2027::SentryControllerComponent)
