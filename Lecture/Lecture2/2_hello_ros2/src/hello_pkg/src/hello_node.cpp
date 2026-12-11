#include <chrono>  // 提供定时器需要的时间间隔类型
#include <memory>  // 提供 std::make_shared

#include "hello_pkg/hello_node.hpp"

// 构造函数定义，初始化节点
HelloNode::HelloNode()
: Node("hello_node") // 传入节点名称
{
  publisher_ = create_publisher<std_msgs::msg::String>("hello_topic", 1); // 创建发布者，发布到 "hello_topic" 主题，队列长度为 1
  period_ms_ = declare_parameter<int>("period_ms", 1000); // 声明参数 period_ms，默认值为 1000 毫秒

  timer_ = create_wall_timer(
    std::chrono::milliseconds(period_ms_),  // 设置定时器每 period_ms_ 毫秒触发一次
    [this]() {
      auto message = std_msgs::msg::String(); // 创建一个 std_msgs::msg::String 类型的消息对象
      message.data = "Hello from hello_node!"; // 设置消息内容
      publisher_->publish(message); // 发布消息
      RCLCPP_INFO(get_logger(), "Published: Hello from hello_node!"); // 调用节点类的 get_logger() 方法获取logger并使用logger输出日志信息(效果为打印在终端)
    });
}

int main(int argc, char ** argv)  // 定义程序入口并接收命令行参数
{
  rclcpp::init(argc, argv);  // 初始化 ROS 2
  auto node = std::make_shared<HelloNode>();  // 创建自定义 OOP 节点对象
  rclcpp::spin(node);  // 运行节点并处理定时器回调，直到 ROS 2 关闭
  return 0;  // 正常结束程序
}
