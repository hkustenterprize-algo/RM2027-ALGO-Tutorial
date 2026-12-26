#ifndef HW8_MPC_CONTROLLER__HW8_MPC_CONTROLLER_HPP_
#define HW8_MPC_CONTROLLER__HW8_MPC_CONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

#include "nav_hw3_mpc_controller/mpc_solver.hpp"

namespace nav_hw3_mpc_controller
{

// 使用线性 MPC 跟踪 setPlan() 给定路径的 Nav2 控制器插件。
// 机器人是平面上的全向底盘。
class MpcController : public nav2_core::Controller
{
public:
  MpcController() = default;
  ~MpcController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void setPlan(const nav_msgs::msg::Path & path) override;
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

private:
  // 采样机器人前方的路径。reference_states 有 horizon + 1 个元素
  // （k = 0..horizon），reference_controls 有 horizon 个元素。
  bool buildReference(
    const nav_msgs::msg::Path & path,
    const StateVector & current_state,
    std::vector<StateVector> & reference_states,
    std::vector<ControlVector> & reference_controls) const;

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::string plugin_name_;
  rclcpp::Logger logger_{rclcpp::get_logger("nav_hw3_mpc_controller")};
  rclcpp::Clock::SharedPtr clock_;

  nav_msgs::msg::Path path_;
  MpcConfig config_;
  double base_desired_linear_vel_ = 0.6;
  std::unique_ptr<MpcSolver> solver_;
};

}  // 命名空间 nav_hw3_mpc_controller

#endif  // HW8_MPC_CONTROLLER__HW8_MPC_CONTROLLER_HPP_
