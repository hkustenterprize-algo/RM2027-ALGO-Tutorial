#include <behaviortree_cpp/bt_factory.h>
#include <iostream>
#include <string>
#include <utility>

namespace nav3_bt_demo
{

// 条件节点：继承 BT::ConditionNode，在 tick() 中检查输入并立即返回
// SUCCESS 或 FAILURE，不执行耗时动作。
class LowHP : public BT::ConditionNode
{
public:
    // 复用基类的构造函数，BT.CPP 创建节点时会调用它。
    using BT::ConditionNode::ConditionNode;

    // providedPorts() 声明节点对外的端口；这里的 low 由 XML 中的
    // low="{low_hp}" 绑定到黑板键 low_hp。
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<bool>("low")};
    }

    // 每轮 tick 读取端口，血量低返回成功，否则失败。
    BT::NodeStatus tick() override
    {
        bool low = false;
        if (!getInput("low", low)) {
            return BT::NodeStatus::FAILURE;
        }
        return low ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
};

// 另一个条件节点：goal 非空表示有目标。
class HasGoal : public BT::ConditionNode
{
public:
    using BT::ConditionNode::ConditionNode;

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<std::string>("goal")};
    }

    BT::NodeStatus tick() override
    {
        std::string goal;
        if (!getInput("goal", goal)) {
            return BT::NodeStatus::FAILURE;
        }
        return goal.empty() ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
    }
};

// 动作节点：继承 BT::SyncActionNode，同步执行完立即返回，
// 这里只用打印语句表示走到的分支。
class Resupply : public BT::SyncActionNode
{
public:
    using BT::SyncActionNode::SyncActionNode;

    // 即使节点没有输入输出端口，也要实现 providedPorts() 并返回空列表。
    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus tick() override
    {
        std::cout << "返回补给点" << '\n';
        return BT::NodeStatus::SUCCESS;
    }
};

// 读取目标端口并打印目标名称的动作节点。
class GoToGoal : public BT::SyncActionNode
{
public:
    using BT::SyncActionNode::SyncActionNode;

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<std::string>("goal")};
    }

    BT::NodeStatus tick() override
    {
        std::string goal;
        if (!getInput("goal", goal)) {
            return BT::NodeStatus::FAILURE;
        }
        std::cout << "前往目标点 " << goal << '\n';
        return BT::NodeStatus::SUCCESS;
    }
};

// 兜底动作：前面条件都不满足时执行巡逻。
class Patrol : public BT::SyncActionNode
{
public:
    using BT::SyncActionNode::SyncActionNode;

    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus tick() override
    {
        std::cout << "巡逻" << '\n';
        return BT::NodeStatus::SUCCESS;
    }
};

}  // namespace nav3_bt_demo

int main()
{
    // 工厂负责把类注册成 XML 标签名，创建树时按标签名实例化节点。
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<nav3_bt_demo::LowHP>("LowHP");
    factory.registerNodeType<nav3_bt_demo::HasGoal>("HasGoal");
    factory.registerNodeType<nav3_bt_demo::Resupply>("Resupply");
    factory.registerNodeType<nav3_bt_demo::GoToGoal>("GoToGoal");
    factory.registerNodeType<nav3_bt_demo::Patrol>("Patrol");

    // 黑板保存 low_hp、goal 等共享数据，供 XML 里的 "{键名}" 读取。
    auto board = BT::Blackboard::create();
    // 树的逻辑：Fallback 依次尝试三条分支，某个任务成功就停止；
    // 每条 Sequence 先检查条件，再执行动作。
    auto tree = factory.createTreeFromText(R"(
      <root BTCPP_format="4" main_tree_to_execute="Main">
        <BehaviorTree ID="Main">
          <Fallback>
            <Sequence>
              <LowHP low="{low_hp}"/>
              <Resupply/>
            </Sequence>
            <Sequence>
              <HasGoal goal="{goal}"/>
              <GoToGoal goal="{goal}"/>
            </Sequence>
            <Patrol/>
          </Fallback>
        </BehaviorTree>
      </root>)", board);

    // 用三组输入分别触发“补给”“前往目标点”“巡逻”三条分支。
    const std::pair<bool, std::string> cases[] = {{true, "A"}, {false, "A"}, {false, ""}};
    for (auto [low, goal] : cases) {
        board->set("low_hp", low);
        board->set("goal", goal);
        // 每次 tickOnce() 从根节点执行一轮，并打印根节点返回的状态。
        std::cout << tree.tickOnce() << '\n';
    }
}
