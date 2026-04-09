#include "behaviortree_cpp/bt_factory.h"
#include "robot.h"

using namespace BT;

BT::Tree createRobotBT(Robot& robot, Position basePos) {
    BehaviorTreeFactory factory;
    factory.registerNodeType<TickLocalClock>("TickLocalClock");
    factory.registerNodeType<SetBlackboard>("SetBlackboard");
    factory.registerNodeType<Move>("Move");
    factory.registerNodeType<MissionAccomplished>("MissionAccomplished");
    factory.registerNodeType<IsMoveTask>("IsMoveTask");
    factory.registerNodeType<IsMoveComplete>("IsMoveComplete");
    factory.registerNodeType<IsIdleTask>("IsIdleTask");
    factory.registerNodeType<IsOnTopOfPayload>("IsOnTopOfPayload");
    factory.registerNodeType<IsAcquiringLease>("IsAcquiringLease");
    factory.registerNodeType<HaveAcquiredLease>("HaveAcquiredLease");
    factory.registerNodeType<HaveCurrentLease>("HaveCurrentLease");
    factory.registerNodeType<BeginLeaseAcquisition>("BeginLeaseAcquisition");
    factory.registerNodeType<IsLoadTask>("IsLoadTask");
    factory.registerNodeType<IsCarryTask>("IsCarryTask");
    factory.registerNodeType<IsCarryComplete>("IsCarryComplete");
    factory.registerNodeType<AssignLoadTask>("AssignLoadTask");
    factory.registerNodeType<AssignMoveTask>("AssignMoveTask");
    factory.registerNodeType<AssignIdleTask>("AssignIdleTask");
    factory.registerNodeType<Load>("Load");
    factory.registerNodeType<Carry>("Carry");
    factory.registerNodeType<SendOnePayloadLocation>("SendOnePayloadLocation");
    factory.registerNodeType<ProcessMessages>("ProcessMessages");
    factory.registerNodeType<ClearOutbox>("ClearOutbox");
    auto bb = BT::Blackboard::create();
    bb->set("robot", &robot);
    bb->set("baseRow", basePos.row);
    bb->set("baseCol", basePos.col); 
    auto tree = factory.createTreeFromFile("./src/RobotTree.xml", bb);
    return tree;
}
