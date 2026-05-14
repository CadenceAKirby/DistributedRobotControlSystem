#pragma once 
#include "behaviortree_cpp/bt_factory.h"
#include <vector>
#include <unordered_map>
#include "tasks.h"
#include "definitions.h"
#include <set>
#include "messages.pb.h"

class Robot {
    const int id; 
    const int numRobots;
    const int mapSize;
    const std::vector<Position> otherRobotBasePositions; 
    const std::vector<Position> terrain; 
    Position pos; 
    const Position basePos;
    std::unordered_map<int, PayloadState> payloads;
    std::unordered_map<int, LamportStamp> payloadId2LampClock; 
    int fuel; 
    Task currTask;
    std::unordered_map<Position, SensorData> sensorInput; 
    std::vector<robotnet::RobotMessage> inbox; 
    std::vector<robotnet::RobotMessage> outbox; 
    std::unordered_map<int, ResendMessage> msgId2ResendMsg;
    int globalTickCount;
    int messageId; 
    int leaseId;
    std::optional<Lease> currLease; 
    std::optional<LeaseAttempt> leaseAttempt;
    // Map robot id to {leaseId, lease}
    std::unordered_map<int, KnownLease> knownLeases;
    std::unordered_map<int, int> mostRecentLeaseIds; 
    std::optional<LeaseBackoff> leaseBackoff; 
    const sf::Color color; 
    double localClock; 
    double clockRate; 

public:
    
    Robot(int id, int numRobots, std::vector<Position>& otherRobotBasePositions, 
        std::vector<Position> terrain, int mapSize, Position pos, const sf::Color& color,
          std::unordered_map<int, PayloadState>& payloadStates);

    void moveTo(Position newPos) {pos = newPos;}

    sf::Color getColor() const {return color;}
    Position getBasePos() const {return basePos;}
    Position getPos() const {return pos;}
    int getId() const {return id;}
    int getNumRobots() const {return numRobots;}
    int getMapSize() const {return mapSize;}
    const std::unordered_map<int, PayloadState>& getPayloads() const {return payloads;}
    void updateOnePayloadLoc(int payloadId, Position newPos); 
    const std::set<Payload> getPayloadsAtMyPos() const;
    const std::unordered_map<int, LamportStamp>& getPayloadId2LampClock() const 
        {return payloadId2LampClock;}
    void setSensorInput(std::vector<SensorData> input);
    const std::unordered_map<Position, SensorData>& getSensorInput() {return sensorInput;}
    void addToOutbox(robotnet::RobotMessage msg) {
        outbox.push_back(msg);  
    }
    void addToInbox(robotnet::RobotMessage msg) {
        inbox.push_back(msg);
    }
    const std::vector<robotnet::RobotMessage>& getOutbox() const {
        return outbox; 
    }
    const std::vector<Position>& getOtherRobotBasePositions() {return otherRobotBasePositions;} 
    const std::vector<Position>& getTerrain() const {return terrain;}
    void incGlobalTickCount() {globalTickCount++;}
    int getGlobalTickCount() const {return globalTickCount;}
    bool inboxEmpty() {return inbox.empty();}
    void clearOutbox() {outbox.clear();}
    void sortInboxBySenderId();
    const robotnet::RobotMessage getNextInboxMsg() {
        robotnet::RobotMessage msg = inbox.back();
        inbox.pop_back();
        return msg;
    }
    void incMessageId() {messageId++;}
    int getMessageId() {return messageId;}
    void incLeaseId() {leaseId++;}
    int getLeaseId() const {return leaseId;}
    Lease* getCurrLease(); 
    const Lease* getCurrLease() const;
    LeaseAttempt* getLeaseAttempt();
    LeaseBackoff* getLeaseBackoff();
    const std::unordered_map<int, KnownLease>& getKnownLeases() const {return knownLeases;}
    // Overwrites existing entries
    void addToKnownLeases(int senderId, const KnownLease& knownLease);
    void removeKnownLease(int senderId);
    bool hasLease() const {return currLease.has_value();}
    bool hasLeaseAttempt() const {return leaseAttempt.has_value();}
    void setLeaseAttempt(const LeaseAttempt& attempt) {
         leaseAttempt.emplace(std::move(attempt));
    }
    void setLeaseBackoff(const LeaseBackoff& backoff) {
        leaseBackoff.emplace(backoff);
    }
    void clearLeaseAttempt() {leaseAttempt = std::nullopt;}
    void clearCurrLease() {currLease = std::nullopt;}
    double getLocalClock() const {return localClock;}
    double getClockRate() const {return clockRate;}
    void tickLocalClock() {localClock += clockRate;}
    // Returns true if payload is successfully updated
    // Returns false if payload id cannot be found
    bool updatePayload(const robotnet::PayloadLocation& msg, int senderId); 
    bool isIdleTask() const { return isState<Idle>(currTask); }
    bool isMoveTask() const { return isState<Moving>(currTask); }
    bool isLoadTask() const {return isState<Loading>(currTask);}
    bool isCarryTask() const {return isState<Carrying>(currTask);}
    bool isLeaseStagingTask() const {return isState<LeaseStaging>(currTask);}
    bool isLeasePendingTask() const {return isState<LeasePending>(currTask);}
    bool isStuckTask() const {return isState<Stuck>(currTask);}
    Task& getTask() {return currTask;}
    void assignMoveTask(const Position& goalPos, bool returningToBase, int posIdx) {
        currTask = Moving{0, goalPos, returningToBase, posIdx};
    }
    void assignIdleTask() {
        currTask = Idle{};
    }
    void assignLoadTask(int payloadId) {
        currTask = Loading{0, payloadId};
    }
    void assignCarryTask(int payloadId, Position goalPos, int goalLayer, int posIdx) {
        currTask = Carrying{0, payloadId, goalPos, goalLayer, posIdx};
    }
    void assignStuckTask() {
        currTask = Stuck{}; 
    }
    void assignLeaseStagingTask(); 
    void assignLeasePendingTask();
    void createLease(); 
    void tickTask(); 
    void tickCarryPosIdx();
    void tickMovePosIdx(int dir);
    void adjustKnownLeaseTimers();
    int getInboxSize() {return inbox.size();}
    void prepareLeaseTermMsg(int leaseId);
    void addResendMsg(int msgId, ResendMessage resendMsg) {
        msgId2ResendMsg[msgId] = resendMsg; 
    }
    void resendMessages();
    // Returns most recent lease id for robot or -1 for no lease
    int getMostRecentLeaseId(int robotId);
    void addMostRecentLeaseId(int robotId, int leaseId) {mostRecentLeaseIds[robotId] = leaseId;}
    void preparePayloadPosMessages();
    // Returns number of payload pickup locations that still need to be moved
    int getNumPayloadPickupLocationsLeft() const;

    // Returns true if this robot thinks that all payloads have been moved to
    // their correct position and this robot is at its base position. 
    bool missionAccomplished();
};


class Move : public BT::StatefulActionNode {
public:
    Move(const std::string& name, const BT::NodeConfig& config) 
        : BT::StatefulActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }
    
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override {}
};

class ServiceTick : public BT::SyncActionNode {
public:
    ServiceTick(const std::string& name, const BT::NodeConfig& config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class SetBlackboard_ : public BT::SyncActionNode {
public:
    SetBlackboard_(const std::string& name, const BT::NodeConfig& config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<int>("value"),
                BT::OutputPort<int>("output_key")};
    }

    BT::NodeStatus tick() override;
};

class MissionAccomplished : public BT::ConditionNode {
public:
    MissionAccomplished(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override; 
};

class IsMoveTask : public BT::ConditionNode {
public:
    IsMoveTask(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class IsMoveComplete : public BT::ConditionNode {
public:
    IsMoveComplete(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class IsIdleTask : public BT::ConditionNode {
public:
    IsIdleTask(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class IsAtBase : public BT::ConditionNode {
public:
    IsAtBase(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class IsReadyToLoad : public BT::ConditionNode {
public:
    IsReadyToLoad(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot"),
                BT::OutputPort<int>("payloadId")};
    }

    BT::NodeStatus tick() override;
};

class IsAcquiringLease : public BT::ConditionNode {
public:
    IsAcquiringLease(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot"),
                BT::OutputPort<int>("goalRow"),
                BT::OutputPort<int>("goalCol")};
    }

    BT::NodeStatus tick() override;
};

class HaveAcquiredLease : public BT::ConditionNode {
public:
    HaveAcquiredLease(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot"),
                BT::OutputPort<int>("goalRow"),
                BT::OutputPort<int>("goalCol")};
    }

    BT::NodeStatus tick() override;
};

class HaveCurrentLease : public BT::ConditionNode {
public:
    HaveCurrentLease(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class IsEnoughLeaseTimeRemaining : public BT::ConditionNode {
public:
    IsEnoughLeaseTimeRemaining(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class BeginLeaseAcquisition : public BT::SyncActionNode {
public:
    BeginLeaseAcquisition(const std::string& name, const BT::NodeConfig& config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class IsLoadTask: public BT::ConditionNode {
public:
    IsLoadTask(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class IsLeaseStagingTask : public BT::ConditionNode {
public:
    IsLeaseStagingTask(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class IsLeasePendingTask : public BT::ConditionNode {
public:
    IsLeasePendingTask(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class IsLeasePendingPeriodLive : public BT::ConditionNode {
public:
    IsLeasePendingPeriodLive(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class IsCarryTask : public BT::ConditionNode {
public:
    IsCarryTask(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class IsNextPosOpenForCarry : public BT::ConditionNode {
public:
    IsNextPosOpenForCarry(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class IsCarryComplete : public BT::ConditionNode {
public:
    IsCarryComplete(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class Carry : public BT::StatefulActionNode {
public:
    Carry(const std::string& name, const BT::NodeConfig& config)
        : BT::StatefulActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override {}
};

class AssignLoadTask : public BT::SyncActionNode {
public:
    AssignLoadTask(const std::string& name, const BT::NodeConfig& config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot"),
                BT::InputPort<int>("payloadId")};
    }

    BT::NodeStatus tick() override;
};

class AssignCarryTask : public BT::SyncActionNode {
public:
    AssignCarryTask(const std::string& name, const BT::NodeConfig& config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class AssignMoveTask : public BT::SyncActionNode {
public:
    AssignMoveTask(const std::string& name, const BT::NodeConfig& config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot"),
                BT::InputPort<int>("returning_to_base"),
                BT::InputPort<int>("goalRow"),
                BT::InputPort<int>("goalCol")};
    }

    BT::NodeStatus tick() override;
};

class AssignIdleTask : public BT::SyncActionNode {
public:
    AssignIdleTask(const std::string& name, const BT::NodeConfig& config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class TerminateCurrLease : public BT::SyncActionNode {
public:
    TerminateCurrLease(const std::string& name, const BT::NodeConfig& config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class TerminateLeaseAttempt : public BT::SyncActionNode {
public:
    TerminateLeaseAttempt(const std::string& name, const BT::NodeConfig& config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class AssignLeaseStagingTask : public BT::SyncActionNode {
public:
    AssignLeaseStagingTask(const std::string& name, const BT::NodeConfig& config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class AssignLeasePendingTask : public BT::SyncActionNode {
public:
    AssignLeasePendingTask(const std::string& name, const BT::NodeConfig& config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class StageLease : public BT::StatefulActionNode {
public:
    StageLease(const std::string& name, const BT::NodeConfig& config)
        : BT::StatefulActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override {}
};

class SendLeaseRequests : public BT::SyncActionNode {
public:
    SendLeaseRequests(const std::string& name, const BT::NodeConfig& config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class SendOnePayloadLocation : public BT::SyncActionNode {
public:
    SendOnePayloadLocation(const std::string& name, const BT::NodeConfig& config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }

    BT::NodeStatus tick() override;
};

class Load : public BT::StatefulActionNode {
public:
    Load(const std::string& name, const BT::NodeConfig& config) 
        : BT::StatefulActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<Robot*>("robot")};
    }
    
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override {}
};
