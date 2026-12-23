#include "sentry_sim_pkg/command_simulator.hpp"
#include "sentry_sim_pkg/RM2027.hpp"

#include <chrono>
#include <functional>
#include <iterator>
#include <memory>
#include <stdexcept>

CommandSimulator::CommandSimulator()
: Node("command_simulator")
{
  const auto period_ms = declare_parameter<int>("publish_period_ms", 2000);
  if (period_ms <= 0) {
    throw std::invalid_argument("publish_period_ms must be positive");
  }

  request_publisher_ = create_publisher<Int32MultiArray>("/sentry/request", 10);
  timer_ = create_wall_timer(
    std::chrono::milliseconds(period_ms),
    std::bind(&CommandSimulator::request_timer_callback, this));
}

void CommandSimulator::request_timer_callback()
{
  using RM2027::Posture;
  // 每次回调取本轮的下一个时间点，第二轮从 20 秒开始。
  static constexpr std::int32_t request_times[] = {0, 3, 5, 9, 10, 15};
  const auto clock_time = request_times[request_index_];
  const auto sim_time = round_offset_sec_ + clock_time;

  Posture request_pos;
  switch (clock_time) {
    case 0:
      request_pos = Posture::ATTACK;
      break;
    case 3:
    case 5:
    case 15:
      request_pos = Posture::DEFENSE;
      break;
    case 9:
    case 10:
      request_pos = Posture::MOVE;
      break;
    default:
      RCLCPP_ERROR(get_logger(), "Unexpected request time: %d", clock_time);
      return;
  }

  const auto posture = static_cast<std::int32_t>(request_pos);
  Int32MultiArray message;
  message.data = {sim_time, posture};
  request_publisher_->publish(message);
  RCLCPP_INFO(get_logger(), "sim_time=%d, posture=%d", sim_time, posture);

  ++request_index_;
  if (request_index_ == std::size(request_times)) {
    request_index_ = 0;
    round_offset_sec_ += 20;
  }
}

int main(int argc, char ** argv)  // 定义程序入口并接收命令行参数
{
  rclcpp::init(argc, argv);  // 初始化 ROS 2
  auto node = std::make_shared<CommandSimulator>();  // 创建自定义 OOP 节点对象
  rclcpp::spin(node);  // 运行节点并处理定时器回调，直到 ROS 2 关闭
  return 0;  // 正常结束程序
}
