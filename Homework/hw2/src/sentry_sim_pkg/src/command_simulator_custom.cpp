#include <chrono> // 提供定时器需要的时间间隔类型
#include <memory> // 提供 std::make_shared
#include "sentry_sim_pkg/command_simulator_custom.hpp"

namespace RM2027
{
    // 构造函数定义，初始化节点
    CommandSimulatorCustom::CommandSimulatorCustom()
        : Node("custom_command_simulator") // 传入节点名称
    {
        publisher_ = create_publisher<sentry_sim_interfaces::msg::PostureRequest>("/sentry/custom_request", 10); // 创建发布者，发布到 "hello_topic" 主题，队列长度为 1
        period_ms_ = declare_parameter<int>("publish_period_ms", 2000);                       // 声明参数 period_ms，默认值为 1000 毫秒

        timer_ = create_wall_timer(
            std::chrono::milliseconds(period_ms_), // 设置定时器每 period_ms_ 毫秒触发一次
            [this]()
            {
                const int request[6][2] = {{0, 1}, {3, 2}, {5, 2}, {9, 0}, {10, 0}, {15, 2}};
                auto message = sentry_sim_interfaces::msg::PostureRequest();
                message.time_sec = round_offset_sec_ + request[index_][0];
                message.posture = request[index_][1];
                index_++;
                if (index_ == 6)
                {
                    index_ = 0;
                    round_offset_sec_ += 20;
                }// 设置消息内容
                publisher_->publish(message);                                                         // 发布消息
                RCLCPP_INFO(get_logger(), "Time: %d, Posture: %d", message.time_sec, message.posture); // 调用节点类的 get_logger() 方法获取logger并使用logger输出日志信息(效果为打印在终端)
            });
    }
}
int main(int argc, char **argv) // 定义程序入口并接收命令行参数
{
    rclcpp::init(argc, argv);                                 // 初始化 ROS 2
    auto node = std::make_shared<RM2027::CommandSimulatorCustom>(); // 创建自定义 OOP 节点对象
    rclcpp::spin(node);                                       // 运行节点并处理定时器回调，直到 ROS 2 关闭
    return 0;                                                 // 正常结束程序
}
