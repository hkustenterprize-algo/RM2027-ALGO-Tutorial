#include <behaviortree_cpp/bt_factory.h>

#include <iostream>
#include <stdexcept>
#include <string>

namespace nav3_decision_demo
{

// 条件节点：读取黑板上的目标是否有效，并记录本轮是否检查过条件。
class GoalValid : public BT::ConditionNode
{
public:
    using BT::ConditionNode::ConditionNode;

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<bool>("valid")};
    }

    BT::NodeStatus tick() override
    {
        bool valid = false;
        if (!getInput("valid", valid)) {
            return BT::NodeStatus::FAILURE;
        }
        config().blackboard->set("checked", true);
        return valid ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
};

// 异步动作节点：每次 tick 推进一步，进度保存在黑板上。
// 被 ReactiveSequence 中止时，onHalted() 会留下“中止”记录，进度保持不变。
class GoToGoal : public BT::StatefulActionNode
{
public:
    using BT::StatefulActionNode::StatefulActionNode;

    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus onStart() override
    {
        return step();
    }

    BT::NodeStatus onRunning() override
    {
        return step();
    }

    void onHalted() override
    {
        config().blackboard->set("action", std::string("中止"));
    }

private:
    BT::NodeStatus step()
    {
        int progress = 0;
        (void)config().blackboard->get("progress", progress);
        ++progress;
        config().blackboard->set("progress", progress);
        config().blackboard->set("action", std::string("前往目标"));
        return progress < 7 ? BT::NodeStatus::RUNNING : BT::NodeStatus::SUCCESS;
    }
};

}  // namespace nav3_decision_demo

const char* status_name(BT::NodeStatus status)
{
    switch (status) {
    case BT::NodeStatus::SUCCESS:
        return "SUCCESS";
    case BT::NodeStatus::FAILURE:
        return "FAILURE";
    case BT::NodeStatus::RUNNING:
        return "RUNNING";
    default:
        return "IDLE";
    }
}

void run_case(const std::string& title, const std::string& xml,
              BT::BehaviorTreeFactory& factory, int invalid_at, int duration)
{
    auto board = BT::Blackboard::create();
    board->set("valid", true);
    board->set("progress", 0);
    board->set("checked", false);
    board->set("action", std::string("等待"));
    auto tree = factory.createTreeFromText(xml, board);

    std::cout << title << '\n';
    std::cout << "轮次 目标状态 条件节点 动作 进度 根节点\n";
    for (int tick = 1; tick <= 30; ++tick) {
        bool valid = !(tick >= invalid_at && tick < invalid_at + duration);
        board->set("valid", valid);
        board->set("checked", false);
        board->set("action", std::string("等待"));

        auto status = tree.tickOnce();

        bool checked = false;
        std::string action;
        int progress = 0;
        (void)board->get("checked", checked);
        (void)board->get("action", action);
        (void)board->get("progress", progress);
        std::cout << tick << ' ' << (valid ? "有效" : "无效") << ' '
                  << (checked ? "检查" : "跳过") << ' ' << action << ' '
                  << progress << ' ' << status_name(status) << '\n';
        if (status == BT::NodeStatus::SUCCESS) {
            break;
        }
    }
}

int main(int argc, char** argv)
{
    int invalid_at = 3;
    int duration = 3;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--invalid-at" && i + 1 < argc) {
            invalid_at = std::stoi(argv[++i]);
        } else if (arg == "--duration" && i + 1 < argc) {
            duration = std::stoi(argv[++i]);
        } else {
            std::cerr << "用法: " << argv[0]
                      << " [--invalid-at N] [--duration N]\n";
            return 1;
        }
    }
    if (invalid_at < 1 || invalid_at > 7 || duration < 1 || duration > 10) {
        std::cerr << "--invalid-at 取 1 到 7，--duration 取 1 到 10\n";
        return 1;
    }

    // 两棵树只有根控制节点不同：普通 Sequence 与 ReactiveSequence。
    const std::string sequence_xml = R"(
<root BTCPP_format="4" main_tree_to_execute="Main">
  <BehaviorTree ID="Main">
    <Sequence>
      <GoalValid valid="{valid}"/>
      <GoToGoal/>
    </Sequence>
  </BehaviorTree>
</root>)";
    const std::string reactive_xml = R"(
<root BTCPP_format="4" main_tree_to_execute="Main">
  <BehaviorTree ID="Main">
    <ReactiveSequence>
      <GoalValid valid="{valid}"/>
      <GoToGoal/>
    </ReactiveSequence>
  </BehaviorTree>
</root>)";

    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<nav3_decision_demo::GoalValid>("GoalValid");
    factory.registerNodeType<nav3_decision_demo::GoToGoal>("GoToGoal");
    try {
        run_case("Sequence", sequence_xml, factory, invalid_at, duration);
        run_case("ReactiveSequence", reactive_xml, factory, invalid_at, duration);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
