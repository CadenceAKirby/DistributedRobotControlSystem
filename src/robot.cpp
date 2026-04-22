#include "robot.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <random>
#include "messages.pb.h"
#include "logger.h"

void processMessages(Robot* robot) {
    while (!(robot->inboxEmpty())) {
        robotnet::RobotMessage msg = robot->getNextInboxMsg();
        switch (msg.body_case()) {
            case robotnet::RobotMessage::kPayloadLocation: {
                robot->updatePayload(msg.payload_location(), msg.sender_id());
                break;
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
                for (const auto& lease : msg.lease_ack().known_leases()) {
                    const std::unordered_map<int, Lease>& knownLeases = 
                        robot->getKnownLeases();
                    if ((knownLeases.find(lease.holder_robot_id()) == knownLeases.end()) ||
                            (knownLeases.at(lease.holder_robot_id()).id < lease.lease_id())) {
                        // => We have not heard of an active lease from this robot or
                        //    there is a more up-to-date lease from this robot
                        std::vector<Position> positions;
                        for (const auto& msgPositions : lease.positions()) {
                            Position pos = {msgPositions.row(), msgPositions.col()};
                            positions.push_back(pos); 
                        }
                        const Lease leaseToAdd = {
                            lease.lease_id(),
                            positions,
                            0, // TODO: actually transfer the duration information if necessary
                            lease.lease_time() - (robot->getLocalClock() - msg.timestamp())
                        };
                        robot->addToKnownLeases(lease.holder_robot_id(), leaseToAdd);
                    }
                }
                if (msg.lease_ack().affirmative_ack()) {
                    robot->getLeaseAttempt()->acks.insert(msg.sender_id()); 
                    logLine("robot " + std::to_string(robot->getId()) +
                            " received lease ack from=" +
                            std::to_string(msg.sender_id()) +
                            " lease_id=" + std::to_string(msg.lease_ack().lease_id()));
                } else {
                    robot->clearLeaseAttempt(); 
                    robot->assignIdleTask(); 
                    robot->removeKnownLease(robot->getId()); 
                }
                break;
            }
            case robotnet::RobotMessage::kLeaseReq: {
                
                auto it = robot->getKnownLeases().find(msg.sender_id());
                // Ignore if lease request is outdated
                if (it != robot->getKnownLeases().end() &&
                    it->second.id > msg.lease_req().lease_id()) {
                    break; 
                }
                // Check if we are holding a lease that contains a position required by 
                // this incoming lease
                bool positiveAck = true; 
                std::unordered_set<Position> incomingLeasePositionsSet;
                std::vector<Position> incomingLeasePositionsVec;
                for (const auto& msgPos: msg.lease_req().positions()) {
                    Position pos = {msgPos.row(), msgPos.col()}; 
                    incomingLeasePositionsSet.insert(pos);
                    incomingLeasePositionsVec.push_back(pos); 
                }
                std::unordered_map<int, Lease> conflictingLeases;
                for (const auto& [robotId, knownLease] : robot->getKnownLeases()) {
                    for (const Position& pos : knownLease.positions) {
                        if (incomingLeasePositionsSet.find(pos) != incomingLeasePositionsSet.end()
                            && robotId != msg.sender_id()) {            
                            conflictingLeases.insert({robotId, knownLease}); 
                            positiveAck = false; 
                        }
                    }
                }

                // If we are in lease staging and we are going to ack a lease that conlicts 
                // with our lease attempt we need to kill our attempt
                if (robot->hasLeaseAttempt() && robot->isLeaseStagingTask()) {
                    for (const Position& pos : robot->getLeaseAttempt()->lease.positions) {
                        if (incomingLeasePositionsSet.find(pos) != incomingLeasePositionsSet.end()) {
                            robot->clearLeaseAttempt(); 
                            robot->assignIdleTask(); 
                        }
                    }
                }
                if (robot->hasLease()) {
                    for (const Position& pos : robot->getCurrLease()->positions) {
                        if (incomingLeasePositionsSet.find(pos) != incomingLeasePositionsSet.end()) {
                            throw std::runtime_error("mismatch between known leases and current lease!");
                        }
                    }
                }

    
                
                if (positiveAck) {
                    Lease leaseToAdd = {
                        msg.lease_req().lease_id(),
                        incomingLeasePositionsVec, 
                        0, //TODO: update this duration later if needed?
                        msg.lease_req().lease_time()
                    };
                    robot->addToKnownLeases(msg.sender_id(), leaseToAdd);
                }
                robotnet::RobotMessage ackMsg;
                ackMsg.set_sender_id(robot->getId());
                ackMsg.set_recipient_id(msg.sender_id());
                robot->incMessageId();
                ackMsg.set_message_id(robot->getMessageId());
                ackMsg.set_timestamp(robot->getLocalClock()); 
                robotnet::LeaseAck* leaseAck = ackMsg.mutable_lease_ack();
                leaseAck->set_lease_id(msg.lease_req().lease_id());
                leaseAck->set_affirmative_ack(positiveAck);
                for (const auto& [holderId, conflictingLease] : conflictingLeases) {
                    robotnet::LeaseInfo* leaseInfo = leaseAck->add_known_leases();
                    leaseInfo->set_holder_robot_id(holderId);
                    leaseInfo->set_lease_id(conflictingLease.id);
                    leaseInfo->set_lease_time(conflictingLease.duration);
                    for (const auto& pos : conflictingLease.positions) {
                        robotnet::Position* msgPos = leaseInfo->add_positions();
                        msgPos->set_row(pos.row);
                        msgPos->set_col(pos.col); 
                    }
                }
                robot->addToOutbox(ackMsg); 
                logLine("robot " + std::to_string(robot->getId()) +
                        " replied to lease request from=" + std::to_string(msg.sender_id()) +
                        " lease_id=" + std::to_string(msg.lease_req().lease_id()) +
                        " affirmative=" + std::to_string(positiveAck));
                break;
            }
            case robotnet::RobotMessage::kPayloadLocations:
            case robotnet::RobotMessage::kTermLease:
            case robotnet::RobotMessage::kTermLeaseAck:
            case robotnet::RobotMessage::BODY_NOT_SET:
            default:
                break;
        }
    }
};


// Class Robot

Robot::Robot(int id, int numRobots, int mapSize, Position pos, const sf::Color& color,
             std::unordered_map<int, PayloadState>& payloadStates)
    :
    id(id), numRobots(numRobots), mapSize(mapSize), pos(pos), basePos(pos),
    payloads(payloadStates), fuel(FUEL_MAX),
    currTask(Idle{}), globalTickCount(0), messageId(0), leaseId(0), currLease(std::nullopt),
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
    std::cout << "Mission Accomplished" << std::endl;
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
    logLine("robot " + std::to_string(id) + " acquired lease"
            + " lease_id=" + std::to_string(leaseAttempt.value().lease.id)
            + "with the following positions: ");
    for (const auto& pos : leaseAttempt.value().lease.positions) {
        logLine("(" + std::to_string(pos.row) + ", " + std::to_string(pos.col) + ")");
    }
    currLease.emplace(std::move(leaseAttempt.value().lease)); 
    leaseAttempt = std::nullopt; 
}

void Robot::assignLeaseStagingTask() {
    LeaseAttempt* leaseAttempt = getLeaseAttempt();
    // lease attempt should never be a nullptr because we only call this after
    // the BeginLeaseAcquisition node
    if (leaseAttempt != nullptr) {
        logLine("robot " + std::to_string(id) + " stage lease"
                + " lease_id=" + std::to_string(leaseAttempt->lease.id));
        currTask = LeaseStaging{
            0, calculateLeaseStagingTime((*leaseAttempt).lease.positions)
        };
    }
}

void Robot::assignLeasePendingTask() {
    LeaseAttempt* leaseAttempt = getLeaseAttempt();
    if (leaseAttempt != nullptr) {
        logLine("robot " + std::to_string(id) + " pending lease"
                + " lease_id=" + std::to_string(leaseAttempt->lease.id));
        messageId++; 
        robotnet::RobotMessage msg; 
        msg.set_sender_id(id);
        msg.set_recipient_id(-1);
        msg.set_message_id(messageId); 
        msg.set_timestamp(localClock); 
        robotnet::LeaseRequest* leaseReq = msg.mutable_lease_req();
        leaseReq->set_lease_id(leaseAttempt->lease.id);
        for (const Position& pos : leaseAttempt->lease.positions) {
            robotnet::Position* msgPos = leaseReq->add_positions();
            msgPos->set_row(pos.row); 
            msgPos->set_col(pos.col); 
        }
        leaseReq->set_lease_time(leaseAttempt->lease.duration); 
        currTask = LeasePending{localClock, LEASE_PENDING_WAIT_TIME, msg, 0};
        addToKnownLeases(id, leaseAttempt->lease); 
    }
}

void Robot::tickTask() {
    std::visit([](auto& task) {
        using T = std::decay_t<decltype(task)>;
        if constexpr (std::is_same_v<T, Moving> ||
                      std::is_same_v<T, Loading> ||
                      std::is_same_v<T, Carrying> ||
                      std::is_same_v<T, LeaseStaging>) {
            task.tick++;
        }
    }, currTask);
}

void Robot::adjustKnownLeaseTimers() {
    std::vector<int> robotIdsWithExpiredLeases;
    // Adjust lease times
    for (const auto& [robotId, knownLease] : knownLeases) {
        auto it = knownLeases.find(robotId); 
        if (it != knownLeases.end()) {
            it->second.timeLeft -= clockRate; 
            if (it->second.timeLeft <= 0) {
                robotIdsWithExpiredLeases.push_back(robotId); 
            }
        }
    }
    // Delete expired leases
    for (int robotId : robotIdsWithExpiredLeases) {
        knownLeases.erase(robotId); 
    }
}

void Robot::addToKnownLeases(int senderId, const Lease& lease) {
    if (senderId == id) {
        std::cout << "Overwriting my known lease!" << std::endl; 
    }
    knownLeases.erase(senderId);
    knownLeases.emplace(senderId, lease); 
}

void Robot::updateOnePayloadLoc(int payloadId, Position newPos) {
    Payload& payload = payloads.at(payloadId).payload;
    payload.currPos = newPos;

    if (newPos == payload.goalPos) {
        payload.currLayer = payload.goalLayer;
    }
}

// Class ServiceTick
BT::NodeStatus ServiceTick::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }
    logLine("  robot " + std::to_string(robot->getId()) + 
            + ":");
    for (const auto& [robotId, lease]: robot->getKnownLeases()) {
        logLine("known lease for robot: " + std::to_string(robotId));
        logLine(toString(lease)); 
    }

    robot->incGlobalTickCount();
    robot->tickLocalClock();
    // Adjust lease timers
    Lease* currLease = robot->getCurrLease(); 
    if (currLease != nullptr) {
        currLease->timeLeft -= robot->getClockRate();
        if (currLease->timeLeft <= 0) {
            robot->clearCurrLease(); 
            robot->assignStuckTask();
        }
    }
    LeaseAttempt* leaseAttempt = robot->getLeaseAttempt(); 
    if (leaseAttempt != nullptr) {
        // TODO: once we implement early lease killing this should never happen
        leaseAttempt->lease.timeLeft -= robot->getClockRate();
        if (leaseAttempt->lease.timeLeft <= 0) {
            robot->clearLeaseAttempt(); 
            robot->assignIdleTask(); 
        }
    }
    robot->adjustKnownLeaseTimers(); 
    processMessages(robot); 
    return BT::NodeStatus::SUCCESS;
}

const std::set<Payload> Robot::getPayloadsAtMyPos() const {
    std::set<Payload> payloads; 
    for (const auto& [pos, sensorData] : sensorInput) {
        for (const Payload& payload : sensorData.payloads) {
            if (payload.currPos == pos) {
                payloads.insert(payload); 
            }
        }
    }
    return payloads; 
}

void Robot::setSensorInput(std::vector<SensorData> input) {
    sensorInput.clear(); 
    for (const SensorData& sd : input) {
        sensorInput.insert({sd.loc, sd}); 
    }
}

// Class SetBlackboard_
BT::NodeStatus SetBlackboard_::tick() {
    auto valueRes = getInput<int>("value");
    if (!valueRes) {
        return BT::NodeStatus::FAILURE;
    }

    setOutput("output_key", valueRes.value());
    return BT::NodeStatus::SUCCESS;
}

// Class Move
BT::NodeStatus runMove(Move& node) {
    auto robotRes = node.getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }
    Robot* robot = robotRes.value();

    const Moving& moveTask = std::get<Moving>(robot->getTask());
    if (moveTask.goalPos == robot->getPos()) {
        robot->assignIdleTask();
        logLine("robot " + std::to_string(robot->getId()) + " move complete"
                + " pos=(" + std::to_string(robot->getPos().row)
                + "," + std::to_string(robot->getPos().col) + ")");
        return BT::NodeStatus::SUCCESS;
    }
    if (moveTask.tick < ACTION_TICKS) {
        robot->tickTask();
        return BT::NodeStatus::RUNNING;
    }
    // Find current position in position vector and move to next position
    // If we are returning to base we need to retrace our steps which
    // means we move backwards in our lease positions path
    int idxDir = moveTask.returningToBase ? -1 : 1;
    Position newPos; 
    const auto& positions = robot->getCurrLease()->positions;
    for (int i = 0; i < positions.size(); i++) {
        if (positions[i] == robot->getPos() && i >= 0 && i < positions.size()) {
            newPos = positions[i + idxDir]; 
        }
    }
    robot->moveTo(newPos);
    logLine("robot " + std::to_string(robot->getId()) + " move step"
            + " to=(" + std::to_string(newPos.row)
            + "," + std::to_string(newPos.col) + ")"
            + " goal=(" + std::to_string(moveTask.goalPos.row)
            + "," + std::to_string(moveTask.goalPos.col) + ")");
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus Move::onStart() {
    return runMove(*this);
}

BT::NodeStatus Move::onRunning() {
    return runMove(*this);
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

// Class IsReadyToLoad
BT::NodeStatus IsReadyToLoad::tick() {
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
    std::set<Payload> payloadsAtMyPos = robot->getPayloadsAtMyPos();
    if (!payloadsAtMyPos.empty() && 
        (payloadsAtMyPos.begin()->currLayer != payloadsAtMyPos.begin()->goalLayer ||
        payloadsAtMyPos.begin()->currPos != payloadsAtMyPos.begin()->goalPos) &&
        moveTask.goalPos == robot->getPos()) {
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
    if (leaseAttempt->acks.size() >= robot->getNumRobots() / 2 + 1) {
        Position payloadPos = 
            robot->getPayloads().at(leaseAttempt->payloadId).payload.currPos;
        setOutput("goalRow", payloadPos.row);
        setOutput("goalCol", payloadPos.col);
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

        // a.) It is not already at its goal position
        if (payloadState.payload.currLayer == payloadState.payload.goalLayer &&
            payloadState.payload.currPos == payloadState.payload.goalPos) {
                continue; 
        }
        // b.) Its starting location is an available position
        if (availablePositions.find(payloadState.payload.currPos) == 
            availablePositions.end()) {
            continue; 
        }
        // c.) Its ending location is an available position
        if (availablePositions.find(payloadState.payload.goalPos) ==
            availablePositions.end()) {
            continue; 
            }
        // d.) Its preceding layer is already in place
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

    // 3.) A* search to find closest payload that I can get to and deliver 
    // using only available squares

    // For each payloadCandidate, A* search to find the distance it will take the robot
    // to go to that payload and then deliver that payload, only using available squares.
    // If such a route is impossible then discard that candidate. After these searches 
    // there should be one or none payloadCandidates
    auto isInBounds = [&](const Position& pos) {
        return pos.row >= 0 && pos.row < robot->getMapSize() &&
               pos.col >= 0 && pos.col < robot->getMapSize();
    };

    auto getShortestPath = [&](const Position& start, const Position& goal)
        -> std::optional<std::vector<Position>> {
        if (!isInBounds(start) || !isInBounds(goal)) {
            return std::nullopt;
        }
        if (availablePositions.find(start) == availablePositions.end() ||
            availablePositions.find(goal) == availablePositions.end()) {
            return std::nullopt;
        }

        std::queue<Position> frontier;
        std::unordered_map<Position, Position> parent;
        std::unordered_set<Position> visited;

        frontier.push(start);
        visited.insert(start);

        const Position deltas[] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};

        while (!frontier.empty()) {
            Position current = frontier.front();
            frontier.pop();

            if (current == goal) {
                std::vector<Position> path;
                Position cursor = goal;
                path.push_back(cursor);
                while (cursor != start) {
                    cursor = parent.at(cursor);
                    path.push_back(cursor);
                }
                std::reverse(path.begin(), path.end());
                return path;
            }

            for (const Position& delta : deltas) {
                Position next = {current.row + delta.row, current.col + delta.col};
                if (!isInBounds(next) ||
                    availablePositions.find(next) == availablePositions.end() ||
                    visited.find(next) != visited.end()) {
                    continue;
                }

                visited.insert(next);
                parent.insert({next, current});
                frontier.push(next);
            }
        }

        return std::nullopt;
    };

    std::optional<int> bestPayloadId;
    std::optional<std::vector<Position>> bestPathToPayload;
    std::optional<std::vector<Position>> bestPathToGoal; 
    std::optional<std::vector<Position>> pathToPayload;
    std::optional<std::vector<Position>> pathToGoal; 
    int bestTotalDistance = std::numeric_limits<int>::max();
    for (const auto& [payloadId, payload] : payloadCandidates) {
        pathToPayload = getShortestPath(robot->getPos(), payload.currPos);
        if (!pathToPayload.has_value()) {
            continue;
        }

        pathToGoal = getShortestPath(payload.currPos, payload.goalPos);
        if (!pathToGoal.has_value()) {
            continue;
        }

        const int totalDistance =
            static_cast<int>(pathToPayload->size() + pathToGoal->size());
        if (!bestPayloadId.has_value() ||
            totalDistance < bestTotalDistance ||
            (totalDistance == bestTotalDistance && payloadId < *bestPayloadId)) {
            bestPayloadId = payloadId;
            bestTotalDistance = totalDistance;
            bestPathToGoal = std::move(pathToGoal); 
            bestPathToPayload = std::move(pathToPayload);  
        }
    }

    if (bestPayloadId.has_value()) {
        const Payload bestPayload = payloadCandidates.at(*bestPayloadId);
        std::vector<Position> path = *bestPathToPayload;
        path.insert(path.end(), bestPathToGoal->begin() + 1, bestPathToGoal->end()); 
        payloadCandidates.clear();
        payloadCandidates.insert({*bestPayloadId, bestPayload});
        robot->incLeaseId(); 
        double leaseTime = calculateLeaseTime(path);
        Lease lease = {
            robot->getLeaseId(),
            path,
            leaseTime,
            leaseTime
        };
        std::unordered_set<int> acks;
        // Vote for self
        acks.insert(robot->getId());
        LeaseAttempt leaseAttempt = {lease, acks, bestPayloadId.value()};
        robot->setLeaseAttempt(leaseAttempt); 
        logLine("robot " + std::to_string(robot->getId()) +
                " selected lease"
                + " payload_id=" + std::to_string(bestPayloadId.value()) +
                " lease_id=" + std::to_string(robot->getLeaseId()) +
                " cells=" + std::to_string(path.size()));
        return BT::NodeStatus::SUCCESS;
    } else {
        payloadCandidates.clear();
        logLine("robot " + std::to_string(robot->getId()) + " found no lease candidate");
        return BT::NodeStatus::FAILURE; 
    }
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

// Class IsLeaseStagingTask
BT::NodeStatus IsLeaseStagingTask::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }

    return robot->isLeaseStagingTask() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// Class IsLeasePendingTask
BT::NodeStatus IsLeasePendingTask::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }

    return robot->isLeasePendingTask() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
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

// Class AssignCarryTask
BT::NodeStatus AssignCarryTask::tick() {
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
    robot->assignCarryTask(
        loadTask.payloadId,
        robot->getPayloads().at(loadTask.payloadId).payload.goalPos,
        robot->getPayloads().at(loadTask.payloadId).payload.goalLayer
    );

    return BT::NodeStatus::FAILURE;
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
    auto returningToBaseRes = getInput<int>("returning_to_base"); 
    if (!returningToBaseRes) {
        return BT::NodeStatus::FAILURE;
    }
    Position goalPos = {goalRowRes.value(), goalColRes.value()};
    robot->assignMoveTask(goalPos, returningToBaseRes.value() == 1);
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

// Class AssignLeaseStagingTask
BT::NodeStatus AssignLeaseStagingTask::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }

    if (!robot->hasLeaseAttempt()) {
        return BT::NodeStatus::FAILURE;
    }

    robot->assignLeaseStagingTask();
    return BT::NodeStatus::SUCCESS;
}

// Class AssignLeasePendingTask
BT::NodeStatus AssignLeasePendingTask::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }

    if (!robot->hasLeaseAttempt()) {
        return BT::NodeStatus::FAILURE;
    }

    robot->assignLeasePendingTask();
    return BT::NodeStatus::SUCCESS;
}

// Class StageLease
BT::NodeStatus runStageLease(StageLease& node) {
    auto robotRes = node.getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }
    if (!robot->isLeaseStagingTask()) {
        return BT::NodeStatus::FAILURE;
    }
    const LeaseStaging& leaseStagingTask = std::get<LeaseStaging>(robot->getTask());
    if (leaseStagingTask.tick < leaseStagingTask.waitTicks) {
        robot->tickTask();
        return BT::NodeStatus::RUNNING;
    }
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus StageLease::onStart() {
    return runStageLease(*this);
}

BT::NodeStatus StageLease::onRunning() {
    return runStageLease(*this);
}

// Class SendLeaseRequests
BT::NodeStatus SendLeaseRequests::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }
    if (!robot->isLeasePendingTask()) {
        return BT::NodeStatus::FAILURE; 
    }
    LeasePending& leasePendingTask = std::get<LeasePending>(robot->getTask());
    if (leasePendingTask.ticksBeforeResend == 0) {
        logLine("robot " + std::to_string(robot->getId()) +
        " send lease request msg_id=" +
        std::to_string(leasePendingTask.fullLeaseReqMsg.message_id()) +
        " lease_id=" +
            std::to_string(leasePendingTask.fullLeaseReqMsg.lease_req().lease_id()));
        robot->addToOutbox(leasePendingTask.fullLeaseReqMsg);
        leasePendingTask.ticksBeforeResend = MSG_TICKS; 
    } else {
        leasePendingTask.ticksBeforeResend--;
    }
    return BT::NodeStatus::SUCCESS;
}

// Class Load
BT::NodeStatus runLoad(Load& node) {
    auto robotRes = node.getInput<Robot*>("robot");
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
    if (loadTask.tick < ACTION_TICKS) {
        robot->tickTask();
        return BT::NodeStatus::RUNNING;
    }
    const std::set<Payload> payloadsAtMyPos = robot->getPayloadsAtMyPos();
    if (payloadsAtMyPos.empty()) {
        robot->assignIdleTask();
        logLine("robot " + std::to_string(robot->getId()) +
                " load failed no payload at pos=(" +
                std::to_string(robot->getPos().row) + "," +
                std::to_string(robot->getPos().col) + ")");
        return BT::NodeStatus::FAILURE;
    }
    if (payloadsAtMyPos.begin()->id != loadTask.payloadId) {
        robot->assignIdleTask();
        logLine("robot " + std::to_string(robot->getId()) +
                " load failed wrong payload expected=" + std::to_string(loadTask.payloadId) +
                " actual=" + std::to_string(payloadsAtMyPos.begin()->id));
        return BT::NodeStatus::FAILURE;
    }
    logLine("robot " + std::to_string(robot->getId()) +
            " load complete payload_id=" + std::to_string(loadTask.payloadId));
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus Load::onStart() {
    return runLoad(*this);
}

BT::NodeStatus Load::onRunning() {
    return runLoad(*this);
}

// Class Carry
BT::NodeStatus runCarry(Carry& node) {
    auto robotRes = node.getInput<Robot*>("robot");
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
    if (carryTask.tick < ACTION_TICKS) {
        robot->tickTask();
        return BT::NodeStatus::RUNNING;
    }

    const std::set<Payload> payloadsAtMyPos = robot->getPayloadsAtMyPos();
    if (payloadsAtMyPos.empty()) {
        robot->assignIdleTask();
        logLine("robot " + std::to_string(robot->getId()) +
                " carry failed no payload at pos=(" +
                std::to_string(robot->getPos().row) + "," +
                std::to_string(robot->getPos().col) + ")");
        return BT::NodeStatus::FAILURE;
    }
    // This line is currently commented out. Right now travelling through other payloads
    // while carrying is acceptable

    // if (payloadsAtMyPos.begin()->id != carryTask.payloadId) {
    //     robot->assignIdleTask();
    //     logLine("robot " + std::to_string(robot->getId()) +
    //             " carry failed wrong payload expected=" + std::to_string(carryTask.payloadId) +
    //             " actual=" + std::to_string(payloadsAtMyPos.begin()->id));
    //     return BT::NodeStatus::FAILURE;
    // }
    Position newPos; 
    const auto& positions = robot->getCurrLease()->positions;
    for (int i = 0; i < positions.size(); i++) {
        if (positions[i] == robot->getPos()) {
            newPos = positions[i + 1]; 
        }
    }
    robot->moveTo(newPos);
    robot->updateOnePayloadLoc(carryTask.payloadId, newPos); 
    robot->tickLampClock(carryTask.payloadId);
    logLine("robot " + std::to_string(robot->getId()) +
            " carry step payload_id=" + std::to_string(carryTask.payloadId) +
            " to=(" + std::to_string(newPos.row) +
            "," + std::to_string(newPos.col) + ")" +
            " goal=(" + std::to_string(carryTask.goalPos.row) +
            "," + std::to_string(carryTask.goalPos.col) + ")");
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus Carry::onStart() {
    return runCarry(*this);
}

BT::NodeStatus Carry::onRunning() {
    return runCarry(*this);
}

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
    const Carrying& carryTask = std::get<Carrying>(robot->getTask());
    const Payload& currPayload = robot->getPayloads().at(carryTask.payloadId).payload; 
    // TODO: do we also need to check for layer alignment here?
    // I assume not because we handle that when we choose which payloads to move
    bool carryBool = (carryTask.goalPos != currPayload.currPos);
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
