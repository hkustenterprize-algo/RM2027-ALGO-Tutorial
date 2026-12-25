#include "rclcpp/rclcpp.hpp"

class HelloNode : public rclcpp::Node
{
private:
    rclcpp::TimerBase::SharedPtr timer_;

public:
    HelloNode();
};