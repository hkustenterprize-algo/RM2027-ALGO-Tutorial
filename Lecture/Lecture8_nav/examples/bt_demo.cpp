#include <behaviortree_cpp/bt_factory.h>
#include <iostream>

int main()
{
    BT::BehaviorTreeFactory factory;
    factory.registerSimpleCondition("DoorOpen", [](BT::TreeNode& node) {
        bool open = node.getInput<bool>("open").value();
        return open ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }, {BT::InputPort<bool>("open")});

    auto board = BT::Blackboard::create();
    auto tree = factory.createTreeFromText(R"(
      <root BTCPP_format="4" main_tree_to_execute="Main">
        <BehaviorTree ID="Main">
          <ReactiveSequence>
            <DoorOpen open="{door_open}"/>
            <AlwaysSuccess/>
          </ReactiveSequence>
        </BehaviorTree>
      </root>)", board);
    for (bool open : {false, true}) {
        board->set("door_open", open);
        std::cout << tree.tickOnce() << '\n';
    }
}
