#include "behaviortree_cpp/bt_factory.h"
#include "robot.h"

using namespace BT;

BT::Tree createRobotBT(Robot& robot, Position basePos) {
    BehaviorTreeFactory factory;
    factory.registerNodeType<TickGlobalTick>("TickGlobalTick");
    factory.registerNodeType<TickLocalClock>("TickLocalClock");
    factory.registerNodeType<SetBlackboard_>("SetBlackboard_");
    factory.registerNodeType<Move>("Move");
    factory.registerNodeType<MissionAccomplished>("MissionAccomplished");
    factory.registerNodeType<IsMoveTask>("IsMoveTask");
    factory.registerNodeType<IsMoveComplete>("IsMoveComplete");
    factory.registerNodeType<IsIdleTask>("IsIdleTask");
    factory.registerNodeType<IsOnTopOfMoveablePayload>("IsOnTopOfMoveablePayload");
    factory.registerNodeType<IsAcquiringLease>("IsAcquiringLease");
    factory.registerNodeType<HaveAcquiredLease>("HaveAcquiredLease");
    factory.registerNodeType<HaveCurrentLease>("HaveCurrentLease");
    factory.registerNodeType<BeginLeaseAcquisition>("BeginLeaseAcquisition");
    factory.registerNodeType<IsLoadTask>("IsLoadTask");
    factory.registerNodeType<IsLeaseStagingTask>("IsLeaseStagingTask");
    factory.registerNodeType<IsLeasePendingTask>("IsLeasePendingTask");
    factory.registerNodeType<IsCarryTask>("IsCarryTask");
    factory.registerNodeType<IsCarryComplete>("IsCarryComplete");
    factory.registerNodeType<AssignLoadTask>("AssignLoadTask");
    factory.registerNodeType<AssignCarryTask>("AssignCarryTask");
    factory.registerNodeType<AssignMoveTask>("AssignMoveTask");
    factory.registerNodeType<AssignIdleTask>("AssignIdleTask");
    factory.registerNodeType<AssignLeaseStagingTask>("AssignLeaseStagingTask");
    factory.registerNodeType<AssignLeasePendingTask>("AssignLeasePendingTask");
    factory.registerNodeType<StageLease>("StageLease");
    factory.registerNodeType<SendLeaseRequests>("SendLeaseRequests");
    factory.registerNodeType<AdjustLeaseTimers>("AdjustLeaseTimers");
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
