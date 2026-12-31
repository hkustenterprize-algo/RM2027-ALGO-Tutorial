#include "rclcpp/rclcpp.hpp"
#include "sentry_sim_interfaces/msg/posture_request.hpp"
#include "sentry_sim_pkg/sentry.hpp"
#include "std_msgs/msg/string.hpp"

namespace RM2027 {

using sentry_sim_interfaces::msg::PostureRequest;

class CustomSentryController : public rclcpp::Node {
 public:
  CustomSentryController() : Node("custom_sentry_controller") {
    sentry_.cooldown = declare_parameter<int>("cooldown_sec", 5);
    pub_ = create_publisher<std_msgs::msg::String>("/sentry/result", 10);
    sub_ = create_subscription<PostureRequest>(
        "/sentry/custom_request", 10, [this](const PostureRequest& msg) { onRequest(msg); });
  }

 private:
  void onRequest(const PostureRequest& msg) {
    int t = msg.time_sec;
    int p = msg.posture;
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

  rclcpp::Subscription<PostureRequest>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  Sentry sentry_;
};

}  // namespace RM2027

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RM2027::CustomSentryController>());
  rclcpp::shutdown();
  return 0;
}
