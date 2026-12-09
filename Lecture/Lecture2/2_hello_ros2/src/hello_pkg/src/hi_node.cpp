#include "hello_pkg/hi_node.hpp"

HiNode::HiNode()
: Node("hi_node") // 传入节点名称
{
    // 创建订阅者，订阅 "hello_topic" 主题，队列长度为 1, 并定义回调函数，将接收到的消息打印到终端
    subscription_ = create_subscription<std_msgs::msg::String>(
    "hello_topic", 1,
    [this](std_msgs::msg::String::SharedPtr msg) {
        RCLCPP_INFO(get_logger(), "Received: %s", msg->data.c_str());
    });
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<HiNode>();
  rclcpp::spin(node);
  return 0;
}