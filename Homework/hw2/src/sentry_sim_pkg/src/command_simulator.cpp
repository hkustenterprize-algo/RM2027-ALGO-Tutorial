#include "sentry_sim_pkg/command_simulator.hpp"

#include <chrono>
#include <functional>
#include <memory>

namespace RM2027
{
CommandSimulator::CommandSimulator()
: Node("command_simulator"), index_(0), round_offset_sec_(0)
{
  // 1) 声明并读取参数
  publish_period_ms_ = this->declare_parameter<int>("publish_period_ms", 2000);
  if (publish_period_ms_ <= 0) {
    RCLCPP_WARN(
      this->get_logger(),
      "publish_period_ms = %d 非法，回退为默认值 2000 ms",
      publish_period_ms_);
    publish_period_ms_ = 2000;
  }

  // 2) 创建发布者（队列长度 10）与定时器
  publisher_ = this->create_publisher<std_msgs::msg::Int32MultiArray>(
    "/sentry/request", 10);

  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(publish_period_ms_),
    std::bind(&CommandSimulator::timer_callback, this));
}

const char * CommandSimulator::posture_to_string(int32_t posture)
{
  switch (posture) {
    case 0: return "MOVE";
    case 1: return "ATTACK";
    case 2: return "DEFENSE";
    default: return "UNKNOWN";
  }
}

void CommandSimulator::timer_callback()
{
  // 模拟时间 = 本轮基准时间 + 时间偏移
  const int32_t sim_time = kTimeTable[index_] + round_offset_sec_;
  const int32_t posture = kPostureTable[index_];

  std_msgs::msg::Int32MultiArray msg;
  msg.data = {sim_time, posture};
  publisher_->publish(msg);

  RCLCPP_INFO(
    this->get_logger(),
    "发布请求: 模拟时间 = %d s, 目标姿态 = %s(%d)",
    sim_time, posture_to_string(posture), posture);

  // 推进索引；一轮发满 6 条后回到开头，并把时间偏移 +20 秒
  ++index_;
  if (index_ >= kTableSize) {
    index_ = 0;
    round_offset_sec_ += 20;
  }
}
}  // namespace RM2027

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RM2027::CommandSimulator>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}