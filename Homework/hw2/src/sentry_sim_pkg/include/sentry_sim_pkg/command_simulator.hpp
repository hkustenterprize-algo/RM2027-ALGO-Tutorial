#pragma once
#include <cstddef>
#include <cstdint>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"

namespace RM2027
{

class CommandSimulator : public rclcpp::Node
{
public:
    explicit CommandSimulator(
        const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using Int32MultiArray = std_msgs::msg::Int32MultiArray;
  rclcpp::TimerBase::SharedPtr timer_;

  // 一个模版类，<>内代表这个Publisher发布的是这个类型的消息
  rclcpp::Publisher<Int32MultiArray>::SharedPtr request_publisher_; 

  std::size_t request_index_ = 0;
  std::int32_t round_offset_sec_ = 0;

  void request_timer_callback();
};

}