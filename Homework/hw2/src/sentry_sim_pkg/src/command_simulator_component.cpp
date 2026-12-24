#include <chrono> // 提供定时器需要的时间间隔类型
#include <memory> // 提供 std::make_shared
#include "sentry_sim_pkg/command_simulator_component.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace RM2027
{
    // 构造函数定义，初始化节点
    CommandSimulatorComponent::CommandSimulatorComponent(const rclcpp::NodeOptions & options)
        : Node("command_simulator", options) // 传入节点名称
    {
        publisher_ = create_publisher<std_msgs::msg::Int32MultiArray>("/sentry/request", 10); // 创建发布者，发布到 "hello_topic" 主题，队列长度为 1
        period_ms_ = declare_parameter<int>("publish_period_ms", 2000);                       // 声明参数 period_ms，默认值为 1000 毫秒

        timer_ = create_wall_timer(
            std::chrono::milliseconds(period_ms_), // 设置定时器每 period_ms_ 毫秒触发一次
            [this]()
            {
                const int request[6][2] = {{0, 1}, {3, 2}, {5, 2}, {9, 0}, {10, 0}, {15, 2}};
                auto message = std_msgs::msg::Int32MultiArray(); // 创建一个 std_msgs::msg::String 类型的消息对象
                message.data = {round_offset_sec_ + request[index_][0], request[index_][1]};
                index_++;
                if (index_ == 6)
                {
                    index_ = 0;
                    round_offset_sec_ += 20;
                }// 设置消息内容
                publisher_->publish(message);                                                         // 发布消息
                RCLCPP_INFO(get_logger(), "Time: %d, Posture: %d", message.data[0], message.data[1]); // 调用节点类的 get_logger() 方法获取logger并使用logger输出日志信息(效果为打印在终端)
            });
    }
}
RCLCPP_COMPONENTS_REGISTER_NODE(RM2027::CommandSimulatorComponent);