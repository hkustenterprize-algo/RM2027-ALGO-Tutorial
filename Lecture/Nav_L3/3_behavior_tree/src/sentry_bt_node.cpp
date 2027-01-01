// =============================================================================
// Nav L3 上层哨兵战术决策节点（sentry_bt_node）：
//   - 上层（本文件）：以 10 Hz tick 运行 sentry_bt.xml（残血回补给 > 目标点 > 巡逻）
//   - 下层（Nav2）  ：通过 /navigate_to_pose Action 调用 bt_navigator（官方内置树），
//                     由 Nav2 负责全局规划、RPP 闭环控制与速度平滑
// =============================================================================

#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using ActionClient = rclcpp_action::Client<NavigateToPose>;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

// 节点内部共享状态（单线程 spin_some + tickOnce，天然无数据竞争，无需加锁）
struct SentryState {
  bool low_hp{false};     // 是否残血（来自 /low_hp 话题）
  bool has_goal{false};   // 是否存在未完成的手动目标点（来自 RViz2 /goal_pose）
  bool at_supply{false};  // 残血后是否已回到补给点，避免重复下发同一坐标
  double goal_x{0.0};     // 手动目标点 X 坐标 (m)
  double goal_y{0.0};     // 手动目标点 Y 坐标 (m)
  int patrol_idx{0};      // 当前巡逻点索引（0 / 1 之间交替翻转）
};

// =============================================================================
// 自定义异步动作节点 GoToPose：
//   为什么要继承 BT::StatefulActionNode 而不是 SyncActionNode？
//   因为一次导航通常耗时数秒，如果在节点里阻塞等待到达，整个行为树会卡死、
//   无法响应 /low_hp 抢占！StatefulActionNode 把长耗时任务拆成 3 个非阻塞阶段：
//     1) onStart()  ：向 Nav2 下单，记录句柄，立刻返回 RUNNING
//     2) onRunning()：每次 10 Hz tick 非阻塞查询导航是否完成，未完成继续返回 RUNNING
//     3) onHalted() ：被高优先级分支抢占时自动触发，立刻向 Nav2 退单取消旧导航
// =============================================================================
class GoToPose : public BT::StatefulActionNode {
public:
  GoToPose(
    const std::string & name,
    const BT::NodeConfig & config,
    rclcpp::Node::SharedPtr node,
    ActionClient::SharedPtr client,
    SentryState * state)
  : BT::StatefulActionNode(name, config),
    node_(std::move(node)),
    client_(std::move(client)),
    state_(state) {}

  // 声明 XML 输入端口：对应 sentry_bt.xml 中的 <GoToPose x="..." y="..." label="..."/>
  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<double>("x", "目标点 X 坐标 (map 坐标系, m)"),
      BT::InputPort<double>("y", "目标点 Y 坐标 (map 坐标系, m)"),
      BT::InputPort<std::string>("label", "任务名称（补给点 / 目标点 / 巡逻点）"),
    };
  }

  // 阶段 1：节点首次被 tick 时执行一次 —— 异步下单给 bt_navigator 并立刻返回 RUNNING
  BT::NodeStatus onStart() override {
    const double x = getInput<double>("x").value();
    const double y = getInput<double>("y").value();
    const auto label = getInput<std::string>("label").value();

    // 若已经处于残血且到达过补给点，直接原地待命，不再反复给 Nav2 下单
    if (label == "补给点" && state_->at_supply) {
      return BT::NodeStatus::SUCCESS;
    }
    return sendGoal(x, y, label) ? BT::NodeStatus::RUNNING : BT::NodeStatus::FAILURE;
  }

  // 阶段 2：节点处于 RUNNING 时，每次 10 Hz tick 都会进来非阻塞检查进度
  BT::NodeStatus onRunning() override {
    const double x = getInput<double>("x").value();
    const double y = getInput<double>("y").value();
    const auto label = getInput<std::string>("label").value();

    // 如果运行途中黑板里的目标坐标变了（例如在 RViz2 又点了新目标），立刻退旧单、派新单
    if (std::hypot(x - cur_x_, y - cur_y_) > 1e-3) {
      cancelActiveGoal();
      return sendGoal(x, y, label) ? BT::NodeStatus::RUNNING : BT::NodeStatus::FAILURE;
    }

    // Action 还没返回结果：继续保持 RUNNING，把 CPU 让给下次 tick
    if (!result_ready_) {
      return BT::NodeStatus::RUNNING;
    }

    // 导航失败（如目标在障碍物内或被外部中止）
    if (!succeeded_) {
      RCLCPP_WARN(node_->get_logger(), "[失败 onRunning] 导航未完成 -> %s", cur_label_.c_str());
      return BT::NodeStatus::FAILURE;
    }

    // 导航成功：按任务类型更新状态（到目标点后清除标志；到巡逻点后切换到下一个巡逻点）
    RCLCPP_INFO(
      node_->get_logger(), "[完成 onRunning] 已到达 %s (%.2f, %.2f)",
      cur_label_.c_str(), cur_x_, cur_y_);
    if (cur_label_ == "目标点") {
      state_->has_goal = false;
    } else if (cur_label_ == "补给点") {
      state_->at_supply = true;
    } else if (cur_label_ == "巡逻点") {
      state_->patrol_idx ^= 1;  // 0 <-> 1 切换巡逻点
    }
    return BT::NodeStatus::SUCCESS;
  }

  // 阶段 3：被更高优先级分支抢占时由 ReactiveFallback 自动调用 —— 紧急退单
  void onHalted() override {
    RCLCPP_INFO(
      node_->get_logger(), "[中止 onHalted] 收到抢占信号，向 BT Navigator 取消 %s 导航",
      cur_label_.c_str());
    cancelActiveGoal();
  }

private:
  // 向 /navigate_to_pose 异步发送目标，并用单调递增的 req_id_ 隔离历史回调
  bool sendGoal(double x, double y, const std::string & label) {
    if (!client_->wait_for_action_server(std::chrono::milliseconds(200))) {
      return false;
    }
    cur_x_ = x;
    cur_y_ = y;
    cur_label_ = label;
    result_ready_ = false;
    succeeded_ = false;
    goal_handle_.reset();
    if (label != "补给点") {
      state_->at_supply = false;
    }
    const uint64_t id = ++req_id_;  // 为本次下单分配唯一请求序号，防止旧回调串台

    // 组装 Nav2 NavigateToPose 目标位姿（map 坐标系）
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = node_->now();
    goal.pose.pose.position.x = x;
    goal.pose.pose.position.y = y;
    goal.pose.pose.orientation.w = 1.0;

    ActionClient::SendGoalOptions opts;
    // 回调 A：bt_navigator 确认接单时记录自己的 goal_handle_
    opts.goal_response_callback = [this, id](const GoalHandle::SharedPtr & h) {
      // 如果接单回包迟到（此单已被 cancelActiveGoal 废弃），立刻补发取消，防止幽灵目标
      if (id != req_id_) {
        if (h && rclcpp::ok()) {
          client_->async_cancel_goal(h);
        }
        return;
      }
      goal_handle_ = h;
      if (!h) {
        result_ready_ = true;
        succeeded_ = false;
      }
    };
    // 回调 B：bt_navigator 跑完导航（到达/失败/取消）后写入结果标志，供 onRunning() 读取
    opts.result_callback = [this, id](const GoalHandle::WrappedResult & r) {
      if (id != req_id_) {
        return;  // 忽略已被抢占废弃的旧目标回包
      }
      goal_handle_.reset();
      result_ready_ = true;
      succeeded_ = (r.code == rclcpp_action::ResultCode::SUCCEEDED);
    };

    client_->async_send_goal(goal, opts);
    RCLCPP_INFO(
      node_->get_logger(), "[开始 onStart] 派发导航目标 -> %s (%.2f, %.2f)",
      label.c_str(), x, y);
    return true;
  }

  // 只取消当前节点自己持有的 goal_handle_（绝不用 async_cancel_all_goals，避免误伤新分支）
  void cancelActiveGoal() {
    ++req_id_;
    if (goal_handle_ && rclcpp::ok()) {
      client_->async_cancel_goal(goal_handle_);
    }
    goal_handle_.reset();
  }

  rclcpp::Node::SharedPtr node_;
  ActionClient::SharedPtr client_;
  SentryState * state_;
  GoalHandle::SharedPtr goal_handle_;
  uint64_t req_id_{0};
  double cur_x_{0.0};
  double cur_y_{0.0};
  std::string cur_label_;
  bool result_ready_{false};
  bool succeeded_{false};
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("sentry_bt_node");
  auto client = rclcpp_action::create_client<NavigateToPose>(node, "navigate_to_pose");
  SentryState state;

  // 1. 订阅外部状态话题：/low_hp（模拟裁判系统残血）与 /goal_pose（RViz2 2D Goal Pose）
  auto low_hp_sub = node->create_subscription<std_msgs::msg::Bool>(
    "/low_hp", 10, [&](const std_msgs::msg::Bool::SharedPtr msg) {
      state.low_hp = msg->data;
      RCLCPP_INFO(
        node->get_logger(), "收到 /low_hp = %s",
        msg->data ? "true (残血)" : "false (满血)");
    });
  auto goal_sub = node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/goal_pose", 10, [&](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
      state.goal_x = msg->pose.position.x;
      state.goal_y = msg->pose.position.y;
      state.has_goal = true;
      RCLCPP_INFO(
        node->get_logger(), "收到 /goal_pose = (%.2f, %.2f)", state.goal_x, state.goal_y);
    });

  // 2. 向行为树工厂注册 XML 中用到的 3 个叶节点
  BT::BehaviorTreeFactory factory;

  // 2a. 条件节点 LowHP：直接用 Lambda 注册，从输入端口 "low"（绑定黑板 {low_hp}）读取布尔值
  factory.registerSimpleCondition(
    "LowHP",
    [](BT::TreeNode & self) {
      return self.getInput<bool>("low").value_or(false)
               ? BT::NodeStatus::SUCCESS
               : BT::NodeStatus::FAILURE;
    },
    {BT::InputPort<bool>("low")});

  // 2b. 条件节点 HasGoal：有手动目标时返回 SUCCESS，并把坐标写入输出端口（同步到黑板 {goal_x}/{goal_y}）
  factory.registerSimpleCondition(
    "HasGoal",
    [&](BT::TreeNode & self) {
      if (!state.has_goal) {
        return BT::NodeStatus::FAILURE;
      }
      self.setOutput("goal_x", state.goal_x);
      self.setOutput("goal_y", state.goal_y);
      return BT::NodeStatus::SUCCESS;
    },
    {BT::OutputPort<double>("goal_x"), BT::OutputPort<double>("goal_y")});

  // 2c. 异步动作节点 GoToPose：注册 C++ 类，并把 ROS 节点、ActionClient、状态指针注入构造函数
  factory.registerNodeType<GoToPose>("GoToPose", node, client, &state);

  // 3. 创建共享黑板（Blackboard）并初始化键，然后加载 sentry_bt.xml 构建行为树实例
  constexpr double kPatrol[2][2] = {{2.0, 0.0}, {0.0, 2.0}};
  auto board = BT::Blackboard::create();
  board->set("low_hp", false);
  board->set("patrol_x", kPatrol[0][0]);
  board->set("patrol_y", kPatrol[0][1]);

  const auto bt_xml = node->declare_parameter<std::string>("bt_xml", "sentry_bt.xml");
  auto tree = factory.createTreeFromFile(bt_xml, board);

  // 4. 等待下层 Nav2 bt_navigator 就绪，确保 /navigate_to_pose Action 可用
  RCLCPP_INFO(node->get_logger(), "等待下层 BT Navigator (/navigate_to_pose) 就绪...");
  while (rclcpp::ok() && !client->wait_for_action_server(std::chrono::seconds(1))) {
    rclcpp::spin_some(node);
  }
  rclcpp::sleep_for(std::chrono::milliseconds(1500));  // 等待 lifecycle_manager 完成全部节点激活
  if (!rclcpp::ok()) {
    rclcpp::shutdown();
    return 0;
  }
  RCLCPP_INFO(node->get_logger(), "BT Navigator 已就绪，启动 10 Hz 上层哨兵决策树");

  // 5. 单线程 10 Hz 主循环：处理 ROS 回调 -> 刷新黑板键值 -> 驱动行为树 tickOnce()
  rclcpp::WallRate rate(10.0);
  while (rclcpp::ok()) {
    rclcpp::spin_some(node);
    board->set("low_hp", state.low_hp);
    board->set("patrol_x", kPatrol[state.patrol_idx][0]);
    board->set("patrol_y", kPatrol[state.patrol_idx][1]);
    tree.tickOnce();
    rate.sleep();
  }

  tree.haltTree();
  rclcpp::shutdown();
  return 0;
}
