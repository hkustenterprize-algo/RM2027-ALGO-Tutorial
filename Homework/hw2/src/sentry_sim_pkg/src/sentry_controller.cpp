#include "sentry_sim_pkg/sentry_controller.hpp"

#include <functional>


SentryController::SentryController()
: Node("sentry_controller")
{
    cooldown_sec_ = declare_parameter<int>("cooldown_sec", 5);

    request_subscription_ = create_subscription<std_msgs::msg::Int32MultiArray>(
        "/sentry/request", 1,
        std::bind(&SentryController::request_timer_callback, this, std::placeholders::_1));

    result_publisher_ = create_publisher<std_msgs::msg::String>("/sentry/result", 1);
}

void SentryController::request_timer_callback(std_msgs::msg::Int32MultiArray::ConstSharedPtr msg)
{
    using RM2027::Posture;
    using RM2027::SwitchResult;

    SwitchResult result;

    if (msg->data.size() != 2 || msg->data[0] < 0 ||
        msg->data[0] < last_request_time_ ||
        msg->data[1] < 0 || msg->data[1] > 2) {
        RCLCPP_WARN(get_logger(), "Invalid posture request");
        return;
    }

    int sim_time = msg->data[0];
    Posture target_posture = static_cast<Posture>(msg->data[1]);
    last_request_time_ = sim_time;

    if (target_posture == current_pos_)
        result = SwitchResult::REJECTED_SAME_MODE;
        
    else if (switch_count_>0 && sim_time - last_switch_time_ < cooldown_sec_){
        result = SwitchResult::REJECTED_COOLDOWN;
    }

    else{
        current_pos_ = target_posture;
        result = SwitchResult::ACCEPTED;
        last_switch_time_ = sim_time;
        switch_count_++;

    }

    static constexpr const char * posture_names[] = {"MOVE", "ATTACK", "DEFENSE"};
    std_msgs::msg::String result_msg;
    switch (result) {
        case SwitchResult::ACCEPTED:
            result_msg.data = "ACCEPTED ";
            break;
        case SwitchResult::REJECTED_COOLDOWN:
            result_msg.data = "REJECTED_COOLDOWN ";
            break;
        case SwitchResult::REJECTED_SAME_MODE:
            result_msg.data = "REJECTED_SAME_MODE ";
            break;
    }
    result_msg.data += posture_names[static_cast<int>(current_pos_)];
    result_publisher_->publish(result_msg);
    RCLCPP_INFO(get_logger(), "sim_time=%d, target=%s, result=%s",
                sim_time, posture_names[msg->data[1]], result_msg.data.c_str());
}


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SentryController>();
  rclcpp::spin(node);
  return 0;
}