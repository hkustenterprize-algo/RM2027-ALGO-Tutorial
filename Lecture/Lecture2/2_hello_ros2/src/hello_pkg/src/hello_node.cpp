#include "rclcpp/rclcpp.hpp"  // 引入 ROS 2 的 C++ 库
#include <chrono>  // 提供定时器使用的时间间隔类型

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);  // 使用命令行参数初始化 ROS 2
  auto node = std::make_shared<rclcpp::Node>("hello_node");  // 创建名为 hello_node 的 Node 对象实例

  const auto logger = node->get_logger();  // 调用节点类的 get_logger() 方法获取logger并使用logger输出日志信息(效果为打印在终端)
  auto timer = node->create_wall_timer(
    std::chrono::seconds(1),  // 设置每秒触发一次
    [logger]() {  // 创建定时触发的日志回调
      RCLCPP_INFO(logger, "Hello from hello_node!");  // 每次触发时输出"Hello from hello_node!"
    });

  rclcpp::spin(node);  // 运行节点并处理定时回调，直到被外部中断（如 Ctrl+C）停止

  return 0; 
}