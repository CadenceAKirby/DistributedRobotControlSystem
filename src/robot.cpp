#include "robot.h"
#include <random>
#include <cmath>
#include "messages.pb.h"


// Class Robot

Robot::Robot(int id, int numRobots, int mapSize, Position pos, const sf::Color& color,
             std::unordered_map<int, PayloadState>& payloadStates)
    :
    id(id), numRobots(numRobots), mapSize(mapSize), pos(pos), basePos(pos),
    payloads(payloadStates), fuel(FUEL_MAX),
    currTask(Idle{}), messageId(0), currLease(std::nullopt),
    leaseAttempt(std::nullopt), color(color), localClock(0.0), clockRate(1.0)
{
    std::mt19937 gen(12345 + id);
    std::uniform_real_distribution<double> dist(0.995, 1.005);
    clockRate = dist(gen);
    for (auto& [payloadId, payload] : payloads) {
        payloadId2LampClock.insert({payloadId, 0});
    }
}

bool Robot::missionAccomplished() {
    for (const auto& [id, payloadState] : payloads) {
        if (payloadState.payload.currPos != payloadState.payload.goalPos || 
            payloadState.payload.currLayer != payloadState.payload.goalLayer) {
                return false;
        }
    }
    return true; 
}

void Robot::tickLampClock(int payloadId) {
    payloadId2LampClock.at(payloadId)++;
}

bool Robot::updatePayload(const robotnet::PayloadLocation& msg, int senderId) {
    
    LamportStamp curr = {payloadId2LampClock.at(msg.payload_id()), id};
    LamportStamp incoming = {msg.lamp_clock(), senderId};
    // LamportStamp overloads > to break ties when clocks are same value
    if (curr < incoming) {
        if (payloads.find(msg.payload_id()) != payloads.end()) {
            const robotnet::Position& pos = msg.pos();
            payloads.at(msg.payload_id()).payload.currPos = {pos.row(), pos.col()}; 
            payloads.at(msg.payload_id()).payload.currLayer = msg.layer();  
            return true; 
        } else {
            return false;
        }
    }
    return false; 
}

Lease* Robot::getCurrLease() {
    if (currLease.has_value()) {
        return &currLease.value();
    } else {
        return nullptr; 
    }
}

LeaseAttempt* Robot::getLeaseAttempt() {
    if (leaseAttempt.has_value()) {
        return &leaseAttempt.value();
    } else {
        return nullptr;
    }
}

void Robot::createLease() {
    currLease = std::move(leaseAttempt.value().lease); 
    leaseAttempt = std::nullopt; 
}

void Robot::tickTask() {
    std::visit([](auto& task) {
        using T = std::decay_t<decltype(task)>;
        if constexpr (std::is_same_v<T, Moving> ||
                      std::is_same_v<T, Loading> ||
                      std::is_same_v<T, Carrying>) {
            task.tick++;
        }
    }, currTask);
}

// Class TickLocalClock
BT::NodeStatus TickLocalClock::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }

    robot->tickLocalClock();
    return BT::NodeStatus::SUCCESS;
}

// Class SetBlackboard
BT::NodeStatus SetBlackboard::tick() {
    auto valueRes = getInput<int>("value");
    if (!valueRes) {
        return BT::NodeStatus::FAILURE;
    }

    setOutput("output_key", valueRes.value());
    return BT::NodeStatus::SUCCESS;
}

// Class Move
BT::NodeStatus Move::tick() {
    
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE; 
    }
    Robot* robot = robotRes.value();

    const Moving& moveTask = std::get<Moving>(robot->getTask());
    if (moveTask.goalPos == robot->getPos()) {
        robot->assignIdleTask(); 
    }
    if (moveTask.tick < NUM_TICKS) {
        robot->tickTask(); 
        return BT::NodeStatus::RUNNING; 
    }

    auto [newRow, newCol] = robot->getPos(); 
    if (!robot->isMoveTask()) {
        return BT::NodeStatus::FAILURE; 
    }   
    if (moveTask.goalPos.row > robot->getPos().row) {
        newRow += 1;
    } else if (moveTask.goalPos.row < robot->getPos().row) {
        newRow -=1;
    }
    if (moveTask.goalPos.col > robot->getPos().col) {
        newCol += 1;
    } else if (moveTask.goalPos.col < robot->getPos().col) {
        newCol -=1;
    }
    Position newPos = {newRow, newCol};
    robot->moveTo(newPos);
    return BT::NodeStatus::SUCCESS;
}

// Class MissionAccomplished
BT::NodeStatus MissionAccomplished::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE; 
    }
    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }
    return robot->missionAccomplished() ? 
        BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// Class IsMoveTask
BT::NodeStatus IsMoveTask::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }

    return robot->isMoveTask() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// Class IsMoveComplete
BT::NodeStatus IsMoveComplete::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }
    if (!robot->isMoveTask()) {
        return BT::NodeStatus::FAILURE;
    }

    const Moving& moveTask = std::get<Moving>(robot->getTask());
    return robot->getPos() == moveTask.goalPos ?
        BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// Class IsIdleTask
BT::NodeStatus IsIdleTask::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }

    return robot->isIdleTask() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// Class IsOnTopOfPayload
BT::NodeStatus IsOnTopOfPayload::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }
    std::set<Payload> payloadsAtMyPos = robot->getPayloadsAtMyPos();
    if (!payloadsAtMyPos.empty()) {
        Payload payload = *payloadsAtMyPos.begin();
        setOutput("payloadId", payload.id);
        return BT::NodeStatus::SUCCESS;
    } else {
        return BT::NodeStatus::FAILURE;
    }
}

// Class IsAcquiringLease
BT::NodeStatus IsAcquiringLease::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }

    LeaseAttempt* lease = robot->getLeaseAttempt();
    if (lease == nullptr) {
        return BT::NodeStatus::SUCCESS;
    } else {
        return BT::NodeStatus::FAILURE; 
    }
}

// Class HaveAcquiredLease
BT::NodeStatus HaveAcquiredLease::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }
    LeaseAttempt* leaseAttempt = robot->getLeaseAttempt(); 
    if (leaseAttempt == nullptr) {
        return BT::NodeStatus::FAILURE;
    }
    if (leaseAttempt->acks.size() > robot->getNumRobots() / 2 + 1) {
        setOutput("goalRow", leaseAttempt->lease.goalPos.row);
        setOutput("goalCol", leaseAttempt->lease.goalPos.col);
        robot->createLease(); 
        return BT::NodeStatus::SUCCESS;
    } else {
        return BT::NodeStatus::FAILURE;
    } 
}

// Class HaveCurrentLease
BT::NodeStatus HaveCurrentLease::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }

    Lease* lease = robot->getCurrLease();
    if (lease == nullptr) {
        return BT::NodeStatus::FAILURE;
    }

    return BT::NodeStatus::SUCCESS;
}

// Class BeginLeaseAcquisition
BT::NodeStatus BeginLeaseAcquisition::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }
    // Find closest payload to me that I can get without crossing any squares occupied by somebody else's lease, 
    // and that needs to stack on top of another already existing payload. Ex: a payload that needs to go to layer 2
    // does not qualify unless the payload it needs to go on top of is already in its correct location

    // 1.) Create set of available squares (that do not belong to another lease
    // or are not blocked)

    std::unordered_set<Position> unavailablePositions;
    for (const auto& [leaseHolderId, lease] : robot->getKnownLeases()) {
        for (const Position& pos : lease.positions) {
            unavailablePositions.insert(pos);
        }
    }
    std::unordered_set<Position> availablePositions;
    for (int row = 0; row < robot->getMapSize(); row++) {
        for (int col = 0; col < robot->getMapSize(); col++) {
            Position pos = {row, col};
            if (unavailablePositions.find(pos) == unavailablePositions.end()) {
                availablePositions.insert(pos); 
            }
        }
    }

    // 2.) Create set of payloads that are candidates to be moved. 
    // Map each 
    std::unordered_map<int, Payload> payloadCandidates; 
    for (const auto& [id, payloadState]: robot->getPayloads()) {
        // Payload is candidate to be moved if...
        // a.) Its starting location is an available position
        if (availablePositions.find(payloadState.payload.currPos) == 
            availablePositions.end()) {
            continue; 
        }
        // b.) Its ending location is an available position
        if (availablePositions.find(payloadState.payload.goalPos) ==
            availablePositions.end()) {
            continue; 
            }
        // c.) Its preceding layer is already in place
        if (payloadState.payload.goalLayer > 1) {
            bool precedingLayerInPlace = false;
            const int requiredLayer = payloadState.payload.goalLayer - 1;
            for (const auto& [otherId, otherPayloadState] : robot->getPayloads()) {
                if (otherId == id) {
                    continue;
                }

                const Payload& otherPayload = otherPayloadState.payload;
                if (otherPayload.currPos == payloadState.payload.goalPos &&
                    otherPayload.goalPos == payloadState.payload.goalPos &&
                    otherPayload.currLayer == requiredLayer &&
                    otherPayload.goalLayer == requiredLayer) {
                    precedingLayerInPlace = true;
                    break;
                }
            }

            if (!precedingLayerInPlace) {
                continue;
            }
        }
        payloadCandidates.insert({id, payloadState.payload});
    }

    // 3.) A* search to find closest payload that I can get to without using available squares

    return BT::NodeStatus::FAILURE;
}

// Class IsLoadTask
BT::NodeStatus IsLoadTask::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }
    return robot->isLoadTask() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// Class IsCarryTask
BT::NodeStatus IsCarryTask::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }

    return robot->isCarryTask() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// Class IsCarryComplete
BT::NodeStatus IsCarryComplete::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }
    const Carrying& carryTask = std::get<Carrying>(robot->getTask());
    if (carryTask.goalPos == robot->getPos()) {
        return BT::NodeStatus::SUCCESS;
    } else {
        return BT::NodeStatus::FAILURE; 
    }
}

// Class AssignLoadTask
BT::NodeStatus AssignLoadTask::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }
    auto payloadIdRes = getInput<int>("payloadId");
    if (!payloadIdRes) {
        return BT::NodeStatus::FAILURE;
    }
    int payloadId = payloadIdRes.value();
    if (robot->getPayloads().find(payloadId) != robot->getPayloads().end()) {
        robot->assignLoadTask(payloadId);
        return BT::NodeStatus::SUCCESS; 
    } else {
        return BT::NodeStatus::FAILURE;
    }
}

// Class AssignMoveTask
BT::NodeStatus AssignMoveTask::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }

    auto goalRowRes = getInput<int>("goalRow");
    if (!goalRowRes) {
        return BT::NodeStatus::FAILURE;
    }

    auto goalColRes = getInput<int>("goalCol");
    if (!goalColRes) {
        return BT::NodeStatus::FAILURE;
    }

    Position goalPos = {goalRowRes.value(), goalColRes.value()};
    robot->assignMoveTask(goalPos);
    return BT::NodeStatus::SUCCESS;
}

// Class AssignIdleTask
BT::NodeStatus AssignIdleTask::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }

    robot->assignIdleTask();
    return BT::NodeStatus::SUCCESS;
}

// Class Load
BT::NodeStatus Load::tick() {
    std::cout << "Load!" << std::endl;
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }
    if (!robot->isLoadTask()) {
        return BT::NodeStatus::FAILURE; 
    }   
    const Loading& loadTask = std::get<Loading>(robot->getTask());
    if (loadTask.tick < NUM_TICKS) {
        robot->tickTask(); 
        return BT::NodeStatus::RUNNING; 
    }
    // Make sure the payload we are loading is still at the top layer at our current pos
    const std::set<Payload> payloadsAtMyPos = robot->getPayloadsAtMyPos();
    if (payloadsAtMyPos.empty()) {
        // Should be impossible without collision
        robot->assignIdleTask();
        std::cout << "Impossible" << std::endl; 
    }
    if (payloadsAtMyPos.begin()->id != loadTask.payloadId) {
        // should also be impossible state 
        robot->assignIdleTask();
        std::cout << "Impossible" << std::endl;
    }
    robot->assignCarryTask(loadTask.payloadId, 
                    robot->getPayloads().at(loadTask.payloadId).payload.goalPos, 
                    robot->getPayloads().at(loadTask.payloadId).payload.goalLayer); 
    return BT::NodeStatus::SUCCESS;
};

// Class Carry
BT::NodeStatus Carry::tick() {
    std::cout << "Carry!" << std::endl;
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }

    if (!robot->isCarryTask()) {
        return BT::NodeStatus::FAILURE; 
    }   
    const Carrying& carryTask = std::get<Carrying>(robot->getTask());
    if (carryTask.tick < NUM_TICKS) {
        robot->tickTask();
        return BT::NodeStatus::RUNNING;
    }

    // Make sure the payload we are carrying is still at our current position
    const std::set<Payload> payloadsAtMyPos = robot->getPayloadsAtMyPos();
    if (payloadsAtMyPos.empty()) {
        // Should be impossible without collision
        robot->assignIdleTask();
        std::cout << "Impossible" << std::endl; 
    }
    if (payloadsAtMyPos.begin()->id != carryTask.payloadId) {
        // should also be impossible state 
        robot->assignIdleTask();
        std::cout << "Impossible" << std::endl;
    }
    auto [newRow, newCol] = robot->getPos();
    if (carryTask.goalPos.row > robot->getPos().row) {
        newRow += 1;
    } else if (carryTask.goalPos.row < robot->getPos().row) {
        newRow -=1;
    }
    if (carryTask.goalPos.col > robot->getPos().col) {
        newCol += 1;
    } else if (carryTask.goalPos.col < robot->getPos().col) {
        newCol -=1;
    }
    Position newPos = {newRow, newCol};
    robot->moveTo(newPos);
    robot->tickLampClock(carryTask.payloadId); 
    return BT::NodeStatus::SUCCESS;
};

// Class SendOnePayloadLocation
BT::NodeStatus SendOnePayloadLocation::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }
    if (!robot->isCarryTask()) {
        return BT::NodeStatus::FAILURE; 
    }  
    auto carryBoolRes = getInput<int>("carry_complete");
    if (!carryBoolRes) {
        return BT::NodeStatus::FAILURE;
    }
    bool carryBool = carryBoolRes == 1; 
    const Carrying& carryTask = std::get<Carrying>(robot->getTask());
    robotnet::RobotMessage msg;
    robot->incMessageId(); 
    msg.set_message_id(robot->getMessageId()); 
    msg.set_sender_id(robot->getId());
    msg.set_recipient_id(-1); 
    robotnet::PayloadLocation* payloadLocation = msg.mutable_payload_location();
    Payload payload = robot->getPayloads().at(carryTask.payloadId).payload;
    payloadLocation->set_payload_id(payload.id);
    robotnet::Position* pos = payloadLocation->mutable_pos();
    pos->set_row(payload.currPos.row); 
    pos->set_col(payload.currPos.col);
    payloadLocation->set_layer(payload.currLayer);
    payloadLocation->set_lamp_clock(
        robot->getPayloadId2LampClock().at(carryTask.payloadId));
    payloadLocation->set_carrying(carryBool); 
    robot->addToOutbox(msg); 
    
    return BT::NodeStatus::SUCCESS;
};

// Class ProcessMessages
BT::NodeStatus ProcessMessages::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }
    while (!(robot->inboxEmpty())) {
        robotnet::RobotMessage msg = robot->getNextInboxMsg();
        switch (msg.body_case()) {
            case robotnet::RobotMessage::kPayloadLocation: {
                robot->updatePayload(msg.payload_location(), msg.sender_id());
            }
            case robotnet::RobotMessage::kLeaseAck: {
                // Ignore if we don't have a current lease we are trying to acquire
                if (robot->getLeaseAttempt() == nullptr) {
                    break; 
                }
                // Ignore if ack is not for the current lease we are trying to acquire
                if (robot->getLeaseAttempt()->lease.id != msg.lease_ack().lease_id()) {
                    break; 
                }
                if (msg.lease_ack().affirmative_ack()) {
                    robot->getLeaseAttempt()->acks.insert(msg.sender_id()); 
                } else {
                    robot->clearLeaseAttempt(); 
                    for (const auto& lease : msg.lease_ack().known_leases()) {
                        const std::unordered_map<int, Lease>& knownLeases = 
                            robot->getKnownLeases();
                        if ((knownLeases.find(lease.holder_robot_id()) == knownLeases.end()) ||
                             (knownLeases.at(lease.holder_robot_id()).id < lease.lease_id())) {
                            // => We have not heard of an active lease from this robot or
                            //    there is a more up-to-date lease from this robot
                            std::unordered_set<Position> positions;
                            for (const auto& msgPositions : lease.positions()) {
                                Position pos = {msgPositions.col(), msgPositions.row()};
                                positions.insert(pos); 
                            }
                            Position goalPos = {lease.goal_pos().col(), lease.goal_pos().row()};
                            const Lease leaseToAdd = {
                                msg.message_id(),
                                positions,
                                goalPos, 
                                lease.lease_time() - (robot->getLocalClock() - msg.timestamp())
                            };
                            robot->addToKnownLeases(lease.holder_robot_id(), leaseToAdd);
                        }
                    }
                }
                
            }
            case robotnet::RobotMessage::kLeaseReq: {
                // Ignore if lease request is outdated
                // Ignore if lease request includes 
            }
        }
    }

    return BT::NodeStatus::SUCCESS;
};

// Class ClearOutbox
BT::NodeStatus ClearOutbox::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }

    robot->clearOutbox();
    return BT::NodeStatus::SUCCESS;
};
