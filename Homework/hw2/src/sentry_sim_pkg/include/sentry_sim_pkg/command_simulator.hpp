#ifndef SENTRY_SIM_PKG__COMMAND_SIMULATOR_HPP_
#define SENTRY_SIM_PKG__COMMAND_SIMULATOR_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "posture.hpp"

namespace RM2027
{
class CommandSimulator : public rclcpp::Node
{
public:
  CommandSimulator();

private:
  void timer_callback();

  // 把姿态编号转成可读字符串，仅用于日志
  static const char * posture_to_string(int32_t posture);

  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;

  int publish_period_ms_;
  std::size_t index_;            // 当前发到 6 条里的第几条 (0~5)
  int32_t round_offset_sec_;     // 每轮累计的时间偏移（+20 秒）

  // 一轮 6 条的基准数据（第一轮）
  static constexpr std::size_t kTableSize = 6;
  static constexpr std::array<int32_t, kTableSize> kTimeTable{0, 3, 5, 9, 10, 15};
  static constexpr std::array<int32_t, kTableSize> kPostureTable{1, 2, 2, 0, 0, 2};
};
}  // namespace RM2027

#endif  // SENTRY_SIM_PKG__COMMAND_SIMULATOR_HPP_