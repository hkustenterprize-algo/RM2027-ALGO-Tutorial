#include "sentry_sim_pkg/sentry_controller.hpp"

#include <memory>
#include <sstream>
#include <string>

namespace RM2027
{
SentryController::SentryController()
: Node("sentry_controller"),
  cooldown_sec_(5),
  current_posture_(Posture::MOVE),
  has_switched_(false),
  last_switch_time_(0),
  has_valid_request_(false),
  last_request_time_(0)
{
  // 1) 读取参数
  cooldown_sec_ = this->declare_parameter<int>("cooldown_sec", 5);
  if (cooldown_sec_ < 0) {
    RCLCPP_WARN(
      this->get_logger(),
      "cooldown_sec = %d 非法，回退为默认值 5 s",
      cooldown_sec_);
    cooldown_sec_ = 5;
  }

  // 2) 发布者与订阅者，队列长度均为 10
  publisher_ = this->create_publisher<std_msgs::msg::String>("/sentry/result", 10);

  subscription_ = this->create_subscription<std_msgs::msg::Int32MultiArray>(
    "/sentry/request",
    10,
    std::bind(&SentryController::request_callback, this, std::placeholders::_1));
}

const char * SentryController::posture_to_string(Posture posture)
{
  switch (posture) {
    case Posture::MOVE: return "MOVE";
    case Posture::ATTACK: return "ATTACK";
    case Posture::DEFENSE: return "DEFENSE";
  }
  return "UNKNOWN";
}

const char * SentryController::result_to_string(SwitchResult result)
{
  switch (result) {
    case SwitchResult::ACCEPTED: return "ACCEPTED";
    case SwitchResult::REJECTED_COOLDOWN: return "REJECTED_COOLDOWN";
    case SwitchResult::REJECTED_SAME_MODE: return "REJECTED_SAME_MODE";
  }
  return "UNKNOWN";
}

void SentryController::request_callback(const std_msgs::msg::Int32MultiArray::SharedPtr msg)
{
  //1. 输入合法性校验
  if (msg->data.size() != 2) {
    RCLCPP_WARN(
      this->get_logger(),
      "收到无效请求: data 长度应为 2，实际为 %zu",
      msg->data.size());
    return;
  }

  const int32_t sim_time = msg->data[0];
  const int32_t posture_id = msg->data[1];

  if (sim_time < 0) {
    RCLCPP_WARN(
      this->get_logger(),
      "收到无效请求: 模拟时间 %d 不能为负",
      sim_time);
    return;
  }

  if (posture_id < 0 || posture_id > 2) {
    RCLCPP_WARN(
      this->get_logger(),
      "收到无效请求: 目标姿态编号 %d 非法（应为 0/1/2）",
      posture_id);
    return;
  }

  if (has_valid_request_ && sim_time < last_request_time_) {
    RCLCPP_WARN(
      this->get_logger(),
      "收到无效请求: 模拟时间 %d 早于上一条有效请求时间 %d",
      sim_time, last_request_time_);
    return;
  }

  has_valid_request_ = true;
  last_request_time_ = sim_time;

  const Posture target_posture = static_cast<Posture>(posture_id);

  //2. 判断是否同姿态
  SwitchResult result;
  if (target_posture == current_posture_) {
    result = SwitchResult::REJECTED_SAME_MODE;
  } else if (has_switched_ && (sim_time - last_switch_time_ < cooldown_sec_)) {
    //3. 判断是否在冷却中
    result = SwitchResult::REJECTED_COOLDOWN;
  } else {
    //4. 接受切换
    current_posture_ = target_posture;
    last_switch_time_ = sim_time;
    has_switched_ = true;
    result = SwitchResult::ACCEPTED;
  }

  //5. 发布结果并打印日志
  std_msgs::msg::String out_msg;
  out_msg.data = std::string(result_to_string(result)) + " " + posture_to_string(current_posture_);
  publisher_->publish(out_msg);

  RCLCPP_INFO(
    this->get_logger(),
    "处理请求: 模拟时间 = %d s, 目标姿态 = %s(%d), 结果 = %s, 当前姿态 = %s",
    sim_time,
    posture_to_string(target_posture), posture_id,
    result_to_string(result),
    posture_to_string(current_posture_));
}
}  // namespace RM2027

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RM2027::SentryController>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}