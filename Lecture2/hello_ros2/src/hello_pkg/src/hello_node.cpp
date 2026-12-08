#include <chrono>  // 提供定时器需要的时间间隔类型
#include <memory>  // 提供 std::make_shared

#include "hello_pkg/hello_node.hpp"

// 构造函数定义，初始化节点并创建定时器
HelloNode::HelloNode()
: Node("hello_node") // 传入节点名称
{
  timer_ = create_wall_timer(
    std::chrono::seconds(1),  // 设置定时器每秒触发一次
    [this]() {
      RCLCPP_INFO(get_logger(), "Hello from hello_node!"); // 调用节点类的 get_logger() 方法获取logger并使用logger输出日志信息(效果为打印在终端)
    });
}

int main(int argc, char ** argv)  // 定义程序入口并接收命令行参数
{
  rclcpp::init(argc, argv);  // 初始化 ROS 2
  auto node = std::make_shared<HelloNode>();  // 创建自定义 OOP 节点对象
  rclcpp::spin(node);  // 运行节点并处理定时器回调，直到 ROS 2 关闭
  return 0;  // 正常结束程序
}
