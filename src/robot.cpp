#include "robot.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <random>
#include "messages.pb.h"
#include "logger.h"

namespace {

bool isInBounds(const Position& pos, int mapSize) {
    return pos.row >= 0 && pos.row < mapSize &&
           pos.col >= 0 && pos.col < mapSize;
}

std::string formatRobotIds(const std::unordered_set<int>& robotIds) {
    std::vector<int> sortedIds(robotIds.begin(), robotIds.end());
    std::sort(sortedIds.begin(), sortedIds.end());

    std::string result = "[";
    for (size_t i = 0; i < sortedIds.size(); ++i) {
        if (i > 0) {
            result += ",";
        }
        result += std::to_string(sortedIds[i]);
    }
    result += "]";
    return result;
}

std::string formatConflictingLeases(
    const std::unordered_map<int, Lease>& conflictingLeases) {
    std::vector<std::pair<int, int>> holdersAndLeaseIds;
    holdersAndLeaseIds.reserve(conflictingLeases.size());
    for (const auto& [holderId, lease] : conflictingLeases) {
        holdersAndLeaseIds.push_back({holderId, lease.id});
    }
    std::sort(holdersAndLeaseIds.begin(), holdersAndLeaseIds.end());

    std::string result = "[";
    for (size_t i = 0; i < holdersAndLeaseIds.size(); ++i) {
        if (i > 0) {
            result += ",";
        }
        result += std::to_string(holdersAndLeaseIds[i].first);
        result += ":";
        result += std::to_string(holdersAndLeaseIds[i].second);
    }
    result += "]";
    return result;
}

bool isGoalPositionOpenForPayload(
    const std::unordered_map<Position, std::vector<int>>& pos2PayloadIds,
    const std::unordered_map<int, PayloadState>& payloads,
    const Payload& payload) {

    auto it = pos2PayloadIds.find(payload.goalPos);

    // Base-layer payload can only be placed if the goal position is empty.
    if (payload.goalLayer == 0) {
        return it == pos2PayloadIds.end();
    }

    // For nonzero goal layers, there must already be payloads at the goal position.
    if (it == pos2PayloadIds.end()) {
        return false;
    }

    std::unordered_map<int, const Payload*> currLayerToPayload;
    for (int pId : it->second) {
        const Payload& other = payloads.at(pId).payload;
        currLayerToPayload[other.currLayer] = &other;
    }

    // Every lower layer must exist and already be correct.
    for (int layer = 0; layer < payload.goalLayer; ++layer) {
        auto layerIt = currLayerToPayload.find(layer);
        if (layerIt == currLayerToPayload.end()) {
            return false;
        }

        const Payload& lowerPayload = *layerIt->second;
        if (lowerPayload.goalPos != payload.goalPos ||
            lowerPayload.goalLayer != layer ||
            lowerPayload.currPos != lowerPayload.goalPos ||
            lowerPayload.currLayer != lowerPayload.goalLayer) {
            return false;
        }
    }

    // The destination layer itself must still be empty.
    if (currLayerToPayload.find(payload.goalLayer) != currLayerToPayload.end()) {
        return false;
    }
    return true;
}

std::vector<Position> reconstructPath(
    const std::unordered_map<Position, Position>& parent,
    const Position& start,
    const Position& end) {
    std::vector<Position> path;
    Position cursor = end;
    path.push_back(cursor);

    while (cursor != start) {
        cursor = parent.at(cursor);
        path.push_back(cursor);
    }

    std::reverse(path.begin(), path.end());
    return path;
}

struct PathSearchResult {
    std::optional<std::vector<Position>> fullPath;
    std::optional<std::vector<Position>> halfwayPath;
    int halfwayRemainingDistance = std::numeric_limits<int>::max();
};

struct BfsResult {
    std::unordered_map<Position, int> distance;
    std::unordered_map<Position, Position> parent;
};

BfsResult runBfs(
    const Position& start,
    int mapSize,
    const std::unordered_set<Position>& traversablePositions,
    bool trackParent,
    std::optional<Position> stopAt = std::nullopt) {
    BfsResult result;
    if (!isInBounds(start, mapSize) ||
        traversablePositions.find(start) == traversablePositions.end()) {
        return result;
    }

    std::queue<Position> frontier;
    frontier.push(start);
    result.distance.insert({start, 0});

    const Position deltas[] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};

    while (!frontier.empty()) {
        const Position current = frontier.front();
        frontier.pop();

        if (stopAt.has_value() && current == stopAt.value()) {
            break;
        }

        for (const Position& delta : deltas) {
            const Position next = {current.row + delta.row, current.col + delta.col};
            if (!isInBounds(next, mapSize) ||
                traversablePositions.find(next) == traversablePositions.end() ||
                result.distance.find(next) != result.distance.end()) {
                continue;
            }

            if (trackParent) {
                result.parent.insert({next, current});
            }
            result.distance.insert({next, result.distance.at(current) + 1});
            frontier.push(next);
        }
    }

    return result;
}

// TODO: make sure end result of halfway endpoint is 
PathSearchResult buildPathTowardGoal(
    const Position& start,
    const Position& goal,
    const std::unordered_set<Position>& availablePositions,
    int mapSize,
    Position basePos,
    std::unordered_map<Position, std::vector<int>>& pos2PayloadIds,
    std::unordered_map<Position, bool>& pos2AvailableForStage) {
    PathSearchResult result;
    if (!isInBounds(start, mapSize) ||
        !isInBounds(goal, mapSize) ||
        availablePositions.find(start) == availablePositions.end()) {
        return result;
    }

    BfsResult fromStart = runBfs(start, mapSize, availablePositions, true, goal);
    const auto goalDistanceIt = fromStart.distance.find(goal);
    if (goalDistanceIt != fromStart.distance.end()) {
        result.fullPath = reconstructPath(fromStart.parent, start, goal);
        return result;
    }

    std::unordered_set<Position> reverseTraversablePositions = availablePositions;
    reverseTraversablePositions.insert(goal);
    BfsResult toGoal = runBfs(goal, mapSize, reverseTraversablePositions, false);

    const std::unordered_map<Position, int>& distanceFromStart = fromStart.distance;
    const std::unordered_map<Position, Position>& parent = fromStart.parent;
    const std::unordered_map<Position, int>& distanceToGoal = toGoal.distance;

    auto startDistanceIt = distanceToGoal.find(start);
    if (startDistanceIt == distanceToGoal.end()) {
        return result;
    }

    const int initialDistance = startDistanceIt->second;
    std::optional<Position> bestHalfwayEndpoint;
    int bestHalfwayDistance = std::numeric_limits<int>::max();
    int bestHalfwayPathLength = std::numeric_limits<int>::max();

    for (const auto& [pos, pathLength] : distanceFromStart) {
        auto remainingDistanceIt = distanceToGoal.find(pos);
        if (remainingDistanceIt == distanceToGoal.end()) {
            continue;
        }
        const int remainingDistance = remainingDistanceIt->second;

        if (remainingDistance >= initialDistance) {
            continue;
        }

        if (pos == basePos) {
            continue;
        }

        if (pos2PayloadIds.find(pos) != pos2PayloadIds.end()) {
            continue;
        }

        if (!pos2AvailableForStage[pos]) {
            continue; 
        }

        if (!bestHalfwayEndpoint.has_value() ||
            remainingDistance < bestHalfwayDistance ||
            (remainingDistance == bestHalfwayDistance &&
            pathLength < bestHalfwayPathLength)) {
            bestHalfwayEndpoint = pos;
            bestHalfwayDistance = remainingDistance;
            bestHalfwayPathLength = pathLength;
        }
    }

    if (bestHalfwayEndpoint.has_value()) {
        result.halfwayPath =
            reconstructPath(parent, start, bestHalfwayEndpoint.value());
        result.halfwayRemainingDistance = bestHalfwayDistance;
    }

    return result;
}

double computeLeaseRemainingTime(double originalTimeLeft,
                                 double senderSendTime,
                                 double localReceiveTime) {
    const double rMin = 1 - WORST_CASE_CLOCK_DRIFT_DELTA / 2;
    const double rMax = 1 + WORST_CASE_CLOCK_DRIFT_DELTA / 2;
    const double sendUpperBoundTrueTime = senderSendTime / rMin; 
    const double receiveLowerBoundTrueTime = localReceiveTime / rMax;
    const double transitLowerBoundTime = std::max(0.0, receiveLowerBoundTrueTime - sendUpperBoundTrueTime);
    const double senderUpperBoundTimeRemaining = originalTimeLeft / rMin - transitLowerBoundTime; 
    return senderUpperBoundTimeRemaining * rMax; 
}


}  // namespace

void Robot::sortInboxBySenderId() {
    std::sort(inbox.begin(), inbox.end(),
              [](const robotnet::RobotMessage& lhs,
                 const robotnet::RobotMessage& rhs) {
                  if (lhs.sender_id() != rhs.sender_id()) {
                      return lhs.sender_id() > rhs.sender_id();
                  }
                  return lhs.message_id() > rhs.message_id();
              });
}

void processMessages(Robot* robot) {
    robot->sortInboxBySenderId();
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
                    const std::unordered_map<int, KnownLease>& knownLeases = 
                        robot->getKnownLeases(); 
                    if ((knownLeases.find(lease.holder_robot_id()) == knownLeases.end()) ||
                            (knownLeases.at(lease.holder_robot_id()).lease.id < lease.lease_id())) {
                        // => We have not heard of an active lease from this robot or
                        //    there is a more up-to-date lease from this robot or
                        std::vector<Position> positions;
                        for (const auto& msgPositions : lease.positions()) {
                            Position pos = {msgPositions.row(), msgPositions.col()};
                            positions.push_back(pos); 
                        }
                        double timeLeft = 
                            computeLeaseRemainingTime(lease.lease_time(), msg.timestamp(), robot->getLocalClock()); 
                        const Lease leaseToAdd = {
                            lease.lease_id(),
                            positions,
                            lease.payload_pos_idx(),
                            lease.duration(),
                            timeLeft,
                            lease.payload_id()
                        };
                        KnownLease knownLease = {leaseToAdd, false}; 
                        robot->addToKnownLeases(lease.holder_robot_id(), knownLease);
                    }
                }
                if (msg.lease_ack().affirmative_ack()) {
                    robot->getLeaseAttempt()->acks.insert(msg.sender_id()); 
                    logLine("robot " + std::to_string(robot->getId()) +
                            " received lease ack from=" +
                            std::to_string(msg.sender_id()) +
                            " lease_id=" + std::to_string(msg.lease_ack().lease_id()) +
                            " ack_count=" +
                            std::to_string(robot->getLeaseAttempt()->acks.size()) +
                            " nack_count=" +
                            std::to_string(robot->getLeaseAttempt()->nacks.size()) +
                            " ackers=" +
                            formatRobotIds(robot->getLeaseAttempt()->acks));
                    // if (robot->getNumPayloadPickupLocationsLeft() == 1) {
                    //     std::cout << "robot " << std::to_string(robot->getId()) << " receiving lease ack from " 
                    //     << "robot " << std::to_string(msg.sender_id()) << std::endl; 
                    // }
                } else {
                    robot->getLeaseAttempt()->nacks.insert(msg.sender_id()); 
                    logLine("robot " + std::to_string(robot->getId()) +
                            " received lease nack from=" +
                            std::to_string(msg.sender_id()) +
                            " lease_id=" + std::to_string(msg.lease_ack().lease_id()) +
                            " ack_count=" +
                            std::to_string(robot->getLeaseAttempt()->acks.size()) +
                            " nack_count=" +
                            std::to_string(robot->getLeaseAttempt()->nacks.size()) +
                            " nackers=" +
                            formatRobotIds(robot->getLeaseAttempt()->nacks));
                    if (robot->getLeaseAttempt()->nacks.size() >= std::ceil(robot->getNumRobots() / 2.0)) {
                        logLine("robot " + std::to_string(robot->getId()) +
                                " revoke lease attempt"
                                " reason=quorum_impossible"
                                " lease_id=" +
                                std::to_string(robot->getLeaseAttempt()->lease.id) +
                                " payload_id=" +
                                std::to_string(robot->getLeaseAttempt()->payloadId) +
                                " ack_count=" +
                                std::to_string(robot->getLeaseAttempt()->acks.size()) +
                                " nack_count=" +
                                std::to_string(robot->getLeaseAttempt()->nacks.size()));
                        robot->prepareLeaseTermMsg(robot->getLeaseAttempt()->lease.id); 
                        robot->clearLeaseAttempt(); 
                        robot->assignIdleTask(); 
                        robot->removeKnownLease(robot->getId()); 
                        break; 
                    }
                }
                break;
            }
            case robotnet::RobotMessage::kLeaseReq: {
            
                // Case: We get a duplicate lease req for a lease we currently have in known leases
                // => Still have to reack but will do recomputation 

                auto it = robot->getKnownLeases().find(msg.sender_id());
                if (it != robot->getKnownLeases().end()) {
                    const int knownLeaseId = it->second.lease.id;
                    const int incomingLeaseId = msg.lease_req().lease_id();
                    // Ignore if this lease has already been terminated
                    if (it->second.terminated && knownLeaseId == incomingLeaseId) {
                        break; 
                    }
                    // Ignore if lease request is outdated
                    if (knownLeaseId > incomingLeaseId) {
                        break; 
                    }
                    // If there is an active lease from the sender with lower id it is outdated 
                    if (knownLeaseId < incomingLeaseId) {
                        robot->removeKnownLease(msg.sender_id()); 
                    }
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
                    if (knownLease.terminated || robotId == msg.sender_id()) {
                        continue; 
                    }
                    for (const Position& pos : knownLease.lease.positions) {
                        if (incomingLeasePositionsSet.find(pos) != incomingLeasePositionsSet.end()) {            
                            conflictingLeases.insert({robotId, knownLease.lease}); 
                            positiveAck = false; 
                        }
                    }
                }
                // if (!positiveAck) {
                //     return; 
                // }

                // If we are in lease staging and we are going to ack a lease that conlicts 
                // with our lease attempt we need to kill our attempt
                if (robot->hasLeaseAttempt() && robot->isLeaseStagingTask()) {
                    for (const Position& pos : robot->getLeaseAttempt()->lease.positions) {
                        if (incomingLeasePositionsSet.find(pos) != incomingLeasePositionsSet.end()) {
                            logLine("robot " + std::to_string(robot->getId()) +
                                    " revoke staged lease"
                                    " reason=incoming_conflict"
                                    " incoming_from=" +
                                    std::to_string(msg.sender_id()) +
                                    " incoming_lease_id=" +
                                    std::to_string(msg.lease_req().lease_id()) +
                                    " own_lease_id=" +
                                    std::to_string(robot->getLeaseAttempt()->lease.id));
                            robot->clearLeaseAttempt(); 
                            robot->assignIdleTask(); 
                            break; 
                        }
                    }
                }
                    
                if (positiveAck) {
                    double timeLeft = 
                        computeLeaseRemainingTime(msg.lease_req().lease_time(),
                                                    msg.timestamp(), robot->getLocalClock()); 
                    Lease leaseToAdd = {
                        msg.lease_req().lease_id(),
                        incomingLeasePositionsVec, 
                        msg.lease_req().payload_pos_idx(), 
                        msg.lease_req().duration(),
                        timeLeft,
                        msg.lease_req().payload_id()
                    };
                    KnownLease knownLease = {leaseToAdd, false};
                    robot->addToKnownLeases(msg.sender_id(), knownLease);
                    // if (robot->getNumPayloadPickupLocationsLeft() == 1) {
                    //     std::cout << "robot " << std::to_string(robot->getId()) << " acking lease req from " 
                    //     << "robot " << std::to_string(msg.sender_id()) << std::endl; 
                    // }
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
                    leaseInfo->set_lease_time(conflictingLease.timeLeft);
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
                        " affirmative=" + std::to_string(positiveAck) +
                        " conflicting_leases=" +
                        formatConflictingLeases(conflictingLeases));
                break;
            }
            case robotnet::RobotMessage::kLeaseTerm: {
                auto it = robot->getKnownLeases().find(msg.sender_id()); 
                if (it != robot->getKnownLeases().end() && 
                    it->second.lease.id == msg.lease_term().lease_id() &&
                    !it->second.terminated) {
                    robot->removeKnownLease(msg.sender_id()); 
                }
            }
            case robotnet::RobotMessage::kPayloadLocations:
            case robotnet::RobotMessage::BODY_NOT_SET:
            default:
                break;
        }
    }
};


// Class Robot

Robot::Robot(int id, int numRobots, std::vector<Position>& otherRobotBasePositions, 
             std::vector<Position> terrain, int mapSize, Position pos, const sf::Color& color,
    std::unordered_map<int, PayloadState>& payloadStates)
    :
    id(id), numRobots(numRobots), mapSize(mapSize),
    otherRobotBasePositions(otherRobotBasePositions), terrain(terrain), pos(pos), basePos(pos),
    payloads(payloadStates), fuel(FUEL_MAX),
    currTask(Idle{}), globalTickCount(0), messageId(0), leaseId(0), currLease(std::nullopt),
    leaseAttempt(std::nullopt), color(color), localClock(0.0), clockRate(1.0)
{
    std::mt19937 gen(12345 + id);
    std::uniform_real_distribution<double> dist(0.995, 1.005);
    clockRate = dist(gen);
    for (auto& [payloadId, payload] : payloads) {
        payloadId2LampClock.insert({payloadId, {0, -1}});
    }
}

bool Robot::missionAccomplished() {
    for (const auto& [id, payloadState] : payloads) {
        if (payloadState.payload.currPos != payloadState.payload.goalPos || 
            payloadState.payload.currLayer != payloadState.payload.goalLayer ||
            pos != basePos) {
                return false;
        }
    }
    return true; 
    // std::cout << std::to_string(id) + ": Mission Accomplished!" << std::endl; 
}

int Robot::getNumPayloadPickupLocationsLeft() const {
    std::unordered_set<Position> payloadPickupLocations;
    for (const auto& [id, payloadState] : payloads) {
        if (payloadState.payload.currPos != payloadState.payload.goalPos ||
            payloadState.payload.currLayer != payloadState.payload.goalLayer) {
            payloadPickupLocations.insert(payloadState.payload.currPos);
        }
    }
    return payloadPickupLocations.size();
}


bool Robot::updatePayload(const robotnet::PayloadLocation& msg, int senderId) {
    
    LamportStamp curr = payloadId2LampClock.at(msg.payload_id());
    LamportStamp incoming = {msg.lamp_clock(), senderId};
    // LamportStamp overloads > to break ties when clocks are same value
    if (curr < incoming) {
        if (payloads.find(msg.payload_id()) != payloads.end()) {
            const robotnet::Position& pos = msg.pos();
            payloads.at(msg.payload_id()).payload.currPos = {pos.row(), pos.col()}; 
            payloads.at(msg.payload_id()).payload.currLayer = msg.layer();  
            payloadId2LampClock[msg.payload_id()] = incoming; 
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

const Lease* Robot::getCurrLease() const {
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

LeaseBackoff* Robot::getLeaseBackoff() {
    if (leaseBackoff.has_value()) {
        return &leaseBackoff.value();
    } else {
        return nullptr;
    }
}

void Robot::createLease() {
    logLine("robot " + std::to_string(id) + " acquired lease"
            + " lease_id=" + std::to_string(leaseAttempt.value().lease.id) +
            " payload_id=" + std::to_string(leaseAttempt.value().payloadId) +
            " ack_count=" + std::to_string(leaseAttempt.value().acks.size()) +
            " nack_count=" + std::to_string(leaseAttempt.value().nacks.size()) +
            " with the following positions: ");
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
        const int baseStagingTime =
            calculateLeaseStagingTime((*leaseAttempt).lease.positions);
        int backoffTime = 0;
        int retries = 0;
        LeaseBackoff* lb = getLeaseBackoff();
        if (lb != nullptr) {
            retries = lb->numBackoffs;
            const int exp = std::min(retries, 5);   // cap growth
            const int base = BACKOFF_TICKS * ((1 << exp) - 1);
            const int offset = id * BACKOFF_TICKS;
            const int maxBackoff = 100;
            backoffTime = std::min(maxBackoff, base + offset);
            backoffTime = offset + base; 
        }
        logLine("robot " + std::to_string(id) + " stage lease"
                + " lease_id=" + std::to_string(leaseAttempt->lease.id) +
                " payload_id=" + std::to_string(leaseAttempt->payloadId) +
                " drop=(" + std::to_string(leaseAttempt->lease.positions.back().row) +
                "," + std::to_string(leaseAttempt->lease.positions.back().col) + ")" +
                " base_wait=" + std::to_string(baseStagingTime) +
                " backoff_retries=" + std::to_string(retries) +
                " backoff_wait=" + std::to_string(backoffTime) +
                " total_wait=" + std::to_string(baseStagingTime + backoffTime));
        currTask = LeaseStaging{
            0, baseStagingTime + backoffTime
        };
    }
}

void Robot::assignLeasePendingTask() {
    LeaseAttempt* leaseAttempt = getLeaseAttempt();
    if (leaseAttempt != nullptr) {
        logLine("robot " + std::to_string(id) + " pending lease"
                + " lease_id=" + std::to_string(leaseAttempt->lease.id) +
                " payload_id=" + std::to_string(leaseAttempt->payloadId) +
                " revoke_in=" + std::to_string(LEASE_PENDING_WAIT_TIME) +
                " resend_in=0");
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
        KnownLease knownLease = {leaseAttempt->lease, false};
        addToKnownLeases(id, knownLease); 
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
            it->second.lease.timeLeft -= clockRate; 
            if (it->second.lease.timeLeft <= 0) {
                robotIdsWithExpiredLeases.push_back(robotId); 
            }
        }
    }
    // Mark expired leases as terminated
    for (int robotId : robotIdsWithExpiredLeases) {
        auto it = knownLeases.find(robotId);
        if (it != knownLeases.end()) {
            it->second.terminated = true; 
        }
    }
}

void Robot::addToKnownLeases(int senderId, const KnownLease& knownLease) {
    knownLeases.erase(senderId);
    knownLeases.emplace(senderId, knownLease); 
}

void Robot::updateOnePayloadLoc(int payloadId, Position newPos) {
    Payload& payload = payloads.at(payloadId).payload;
    if (payload.currPos == newPos) {
        return;
    }
    payload.currPos = newPos;
    // See if we need to update this payload's layer data
    int maxExistingLayer = -1;
    for (const Payload& payload : getPayloadsAtMyPos()) {
        maxExistingLayer = std::max(payload.currLayer, maxExistingLayer);
    }
    payload.currLayer = maxExistingLayer + 1; 

    payloadId2LampClock[payloadId].clock++; 
    payloadId2LampClock[payloadId].senderId = id; 
}

void Robot::tickCarryPosIdx() {
    if (!isCarryTask()) {
        throw std::runtime_error("Trying to modify carry task but robot is not carrying");
        return; 
    }
    Carrying& carryTask = std::get<Carrying>(getTask()); 
    carryTask.posIdx++; 
}
void Robot::tickMovePosIdx(int dir) {
    if (!isMoveTask()) {
        throw std::runtime_error("Trying to modify move task but robot is not moving");
    }
    Moving& moveTask = std::get<Moving>(getTask());
    moveTask.posIdx += dir; 
}

void Robot::removeKnownLease(int senderId) {
    auto it = knownLeases.find(senderId); 
    if (it != knownLeases.end()) {
       it->second.terminated = true;  
       it->second.lease.timeLeft = 0;
    }
}

int Robot::getMostRecentLeaseId(int robotId) {
    auto it = mostRecentLeaseIds.find(robotId);
    if (it == mostRecentLeaseIds.end()) {
        return -1;
    } else {
        return it->second; 
    }
}

void Robot::preparePayloadPosMessages() {
    for (const auto& [payloadId, payloadState] : payloads) {
        bool carryBool = false; 
        if (isCarryTask()) {
            const Carrying& carryTask = std::get<Carrying>(getTask());
            const Payload& currPayload = payloads.at(carryTask.payloadId).payload; 
            bool carryBool = (carryTask.goalPos != currPayload.currPos);
        }
        robotnet::RobotMessage msg;
        incMessageId(); 
        msg.set_message_id(messageId); 
        msg.set_sender_id(id);
        msg.set_recipient_id(-1); 
        robotnet::PayloadLocation* payloadLocation = msg.mutable_payload_location();
        Payload payload = payloads.at(payloadId).payload;
        payloadLocation->set_payload_id(payload.id);
        robotnet::Position* pos = payloadLocation->mutable_pos();
        pos->set_row(payload.currPos.row); 
        pos->set_col(payload.currPos.col);
        payloadLocation->set_layer(payload.currLayer);
        payloadLocation->set_lamp_clock(
            payloadId2LampClock.at(payloadId).clock);
        payloadLocation->set_carrying(carryBool); 
        addToOutbox(msg);     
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
    for (const auto& [robotId, knownLease]: robot->getKnownLeases()) {
        logLine("known lease for robot: " + std::to_string(robotId) +
                " terminated=" + std::to_string(knownLease.terminated));
        logLine(toString(knownLease.lease)); 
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
    robot->resendMessages(); 
    if (robot->getGlobalTickCount() % PAYLOAD_POSITION_SEND_TICKS == 0) {
        robot->preparePayloadPosMessages(); 
    }
    processMessages(robot); 
    return BT::NodeStatus::SUCCESS;
}

const std::set<Payload> Robot::getPayloadsAtMyPos() const {
    std::set<Payload> payloads; 
    for (const auto& [position, sensorData] : sensorInput) {
        for (const Payload& payload : sensorData.payloads) {
            if (position == pos) {
                payloads.insert(payload); 
            }
        }
    }
    return payloads; 
}

void Robot::resendMessages() {
    auto it = msgId2ResendMsg.begin();
    while (it != msgId2ResendMsg.end()) {
        if (it->second.resendCount <= 0) {
            it = msgId2ResendMsg.erase(it);
        } else if (it->second.tickOfLastResend + RESEND_EVERY == getGlobalTickCount()) {
            addToOutbox(it->second.msg); 
            it->second.resendCount--; 
            it->second.tickOfLastResend = getGlobalTickCount(); 
            it++; 
        } else {
            it++; 
        }
    }
}

void Robot::setSensorInput(std::vector<SensorData> input) {
    sensorInput.clear(); 
    for (const SensorData& sd : input) {
        sensorInput.insert({sd.loc, sd}); 
    }
}

void Robot::prepareLeaseTermMsg(int leaseId) {
    robotnet::RobotMessage msg;
    msg.set_sender_id(id);
    msg.set_recipient_id(-1);
    incMessageId();
    msg.set_message_id(messageId);
    msg.set_timestamp(localClock);
    robotnet::LeaseTermination* lease_term = msg.mutable_lease_term();
    lease_term->set_lease_id(leaseId); 
    addToOutbox(msg);
    ResendMessage resendMsg = {msg, RESEND_COUNT, getGlobalTickCount()};
    addResendMsg(msg.message_id(), resendMsg);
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
    int newIdx = moveTask.posIdx + idxDir;
    if (newIdx < 0 || newIdx >= positions.size()) {
        throw std::runtime_error("Index out of range"); 
    }
    newPos = positions[moveTask.posIdx + idxDir];
    robot->moveTo(newPos);
    robot->tickMovePosIdx(idxDir); 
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

// Class IsAtBase
BT::NodeStatus IsAtBase::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }

    return robot->getPos() == robot->getBasePos()
        ? BT::NodeStatus::SUCCESS
        : BT::NodeStatus::FAILURE;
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
        Position payloadPos = leaseAttempt->lease.positions[leaseAttempt->lease.payloadPickupPosIdx]; 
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

// Class IsEnoughLeaseTimeRemaining
BT::NodeStatus IsEnoughLeaseTimeRemaining::tick() {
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
    // Estimate of how many ticks it will take to to go to the payload,
    // load it, drop it off, and come back (with margin built in)
    int totalTripTicks = 
        (lease->positions.size()) * ACTION_TICKS * 2 // Move & Carry
        + ACTION_TICKS // LOAD
        + ROBOT_FAILURE_MARGIN_TICKS; // Margin
        
    if (totalTripTicks < lease->timeLeft) {
        return BT::NodeStatus::SUCCESS;
    } else {
        // TODO: shut down robot here
        return BT::NodeStatus::FAILURE;
    }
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

    // if (robot->getNumRobots() > 4 && robot->getNumPayloadPickupLocationsLeft() <= 3 && 
    //     robot->getId() % 2 != 0) {
    //     return BT::NodeStatus::FAILURE; 
    // }

    // Find closest payload to me that I can get without crossing any squares occupied by somebody else's lease, 
    // and that needs to stack on top of another already existing payload. Ex: a payload that needs to go to layer 2
    // does not qualify unless the payload it needs to go on top of is already in its correct location

    // 1.) Create set of available squares (that do not belong to another lease
    // or are not blocked)

    std::unordered_set<Position> unavailablePositions;
    for (const auto& [leaseHolderId, knownLease] : robot->getKnownLeases()) {
        if (knownLease.terminated) {
            continue; 
        }
        for (const Position& pos : knownLease.lease.positions) {
            unavailablePositions.insert(pos);
        }
    }
    for (const Position& pos : robot->getOtherRobotBasePositions()) {
        unavailablePositions.insert(pos);
    }
    for (const Position& pos : robot->getTerrain()) {
        unavailablePositions.insert(pos);
    }
    std::unordered_set<Position> availablePositions;
    // True if a position can be a staging position
    // is not a final dropoff goal for any payload and is not an unavailable position
    std::unordered_map<Position, bool> pos2AvailableForStage;
    for (int row = 0; row < robot->getMapSize(); row++) {
        for (int col = 0; col < robot->getMapSize(); col++) {
            Position pos = {row, col};
            if (unavailablePositions.find(pos) == unavailablePositions.end()) {
                availablePositions.insert(pos); 
                pos2AvailableForStage[pos] = true; // This is refined later
            }
        }
    }

    // 2.) Create set of payloads that are candidates to be moved. 
    std::unordered_map<int, Payload> payloadCandidates; 
    std::unordered_map<Position, std::vector<int>> pos2PayloadIds; 
    for (const auto& [id, payloadState]: robot->getPayloads()) {
        pos2AvailableForStage[payloadState.payload.goalPos] = false; 
        auto it = pos2PayloadIds.find(payloadState.payload.currPos);
        if (it != pos2PayloadIds.end()) {
            pos2PayloadIds[payloadState.payload.currPos].push_back(id); 
        } else {
            std::vector<int> vec = {id};
            pos2PayloadIds[payloadState.payload.currPos] = vec;
        }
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

        // c.) Payload is on the top at its current location
        bool top = true; 
        for (const auto& [otherId, otherPayloadState] : robot->getPayloads()) {
            if (otherId == id) {
                continue;
            }
            if (otherPayloadState.payload.currPos == payloadState.payload.currPos &&
                otherPayloadState.payload.currLayer > payloadState.payload.currLayer) {
                top = false;
                break;
            }
        }
        if (!top) {
            continue; 
        }

        // d.) We are not aware of any other leases going after that payload 
        //      at the same pickup location in the last n ticks
        int n = 50;
        bool competition = false;
        for (const auto [leaseId, knownLease] : robot->getKnownLeases()) {
            if (knownLease.lease.positions[knownLease.lease.payloadPickupPosIdx] ==
                payloadState.payload.currPos && 
                knownLease.lease.payloadId == payloadState.payload.id &&
                knownLease.lease.timeLeft >= -n) {
                    competition = true;
                    std::cout << "robot " + std::to_string(robot->getId()) << " is not pursuing payload "
                    << std::to_string(payloadState.payload.id) << " because someone else already is" << std::endl;
                    break; 
            }
        }
        if (competition) {
            continue; 
        }

        payloadCandidates.insert({id, payloadState.payload});
    }
    if (payloadCandidates.size() > 0) {
        // std::cout << std::to_string(payloadCandidates.size()) + " payload candidates found!" << std::endl; 
    } 

    // 3.) A* search to find closest payload that I can get to and deliver 
    // using only available squares

    // For each payloadCandidate, A* search to find the distance it will take the robot
    // to go to that payload and then deliver that payload, only using available squares.
    // If such a route is impossible then discard that candidate. After these searches 
    // there should be one or none payloadCandidates
    struct LeasePathCandidate {
        int payloadId;
        std::vector<Position> pathToPayload;
        std::vector<Position> deliveryPath;
        int totalDistance;
        int remainingDistance;
    };

    std::optional<LeasePathCandidate> bestFullCandidate;
    std::optional<LeasePathCandidate> bestHalfwayCandidate;
    // std::cout << "robot " + std::to_string(robot->getId()) << std::endl;
    for (const auto& [payloadId, payload] : payloadCandidates) { 
        // std::cout << "payload candidate id: " << std::to_string(payloadId) << std::endl; 
        // std::cout << "payload currPos: ("
        //   << payload.currPos.row << ", "
        //   << payload.currPos.col << ")"
        //   << std::endl;
        const PathSearchResult pathToPayloadResult =
            buildPathTowardGoal(
                robot->getPos(),
                payload.currPos,
                availablePositions,
                robot->getMapSize(),
                robot->getBasePos(),
                pos2PayloadIds,
                pos2AvailableForStage);
        if (!pathToPayloadResult.fullPath.has_value()) {
            continue;
        }
        // std::cout << "Path to payload found" << std::endl; 

        std::unordered_set<Position> deliveryAvailablePositions = availablePositions;
        if (!isGoalPositionOpenForPayload(pos2PayloadIds, robot->getPayloads(), payload)) {
            deliveryAvailablePositions.erase(payload.goalPos);
        } else {
            // std::cout << "delivery position available!" << std::endl; 
        }
        PathSearchResult deliveryPathResult;
        bool prunedAll = false;
        // if this payload is in the right position but wrong layer we need to retrace the steps 
        // we took to pick this payload up
        if (payload.currPos == payload.goalPos && payload.currLayer != payload.goalLayer) {
            std::vector<Position> path = pathToPayloadResult.fullPath.value();
            // std::cout << "Need to move payload to unblock!" << std::endl; 
            for (int i = path.size() - 1; i >= 0; i--) {
                // std::cout << "path index = " + std::to_string(i) << std::endl; 
                //for (const auto& [payloadId, payloadState] : robot->getPayloads()) {
                    // if (payloadId == 21) {
                    //     std::cout << "I think payload 21 is at (" <<
                    //     std::to_string(payloadState.payload.currPos.row) <<
                    //     ", " << std::to_string(payloadState.payload.currPos.col) <<
                    //     ")" << std::endl; 

                    // }
                //}
                if (pos2PayloadIds.find(path[i]) == pos2PayloadIds.end() && 
                    path[i] != robot->getBasePos() &&
                    pos2AvailableForStage[path[i]]) {
                    path.erase(path.begin() + i + 1, path.end()); 
                    if (i == 0) {
                        std::cout <<"hmm"<< std::endl; 
                        prunedAll = true; 
                    }
                    // std::cout << "new dropoff point location is (" <<
                    // std::to_string(path[i].row) << ", " << std::to_string(path[i].col) <<
                    // ")" << std::endl; 
                    break; 
                }
            }
            deliveryPathResult = {
                std::nullopt,
                path,
                static_cast<int>(path.size())
            };
        } else {
            deliveryPathResult = buildPathTowardGoal(
                payload.currPos,
                payload.goalPos,
                deliveryAvailablePositions,
                robot->getMapSize(),
                robot->getBasePos(),
                pos2PayloadIds,
                pos2AvailableForStage);
        }
        if (prunedAll) {
            continue;
        }

        // if (deliveryPathResult.fullPath.has_value()) {
        //     if (!inPlace) { 
        //         if (deliveryPathResult.fullPath.value().size() > 1) {
        //             // ==> We need to give a halfway candidate
        //             // std::cout << "We need to give a halfway candidate" << std::endl; 
        //             std::vector<Position> newDeliveryPath = deliveryPathResult.fullPath.value();
        //             newDeliveryPath.pop_back(); 
        //             deliveryPathResult.halfwayPath = newDeliveryPath; 
        //         } else {
        //             continue; 
        //         }
        //         deliveryPathResult.fullPath = std::nullopt; 
        //     }
        // }

        if (deliveryPathResult.fullPath.has_value()) {
            // std::cout << "deliveryPathResult has a full path value" << std::endl; 
            const int totalDistance = static_cast<int>(
                pathToPayloadResult.fullPath->size() +
                deliveryPathResult.fullPath->size());
            if (!bestFullCandidate.has_value() ||
                totalDistance < bestFullCandidate->totalDistance ||
                (totalDistance == bestFullCandidate->totalDistance &&
                 payloadId < bestFullCandidate->payloadId)) {
                bestFullCandidate = LeasePathCandidate{
                    payloadId,
                    *pathToPayloadResult.fullPath,
                    *deliveryPathResult.fullPath,
                    totalDistance,
                    0
                };
            }
            continue;
        }

        if (!deliveryPathResult.halfwayPath.has_value()) {
            // std::cout << "deliveryPathResult doesn't have a halfway path value" << std::endl; 
            continue;
        } // else {
            // std::cout << "deliveryPathResult has a halfway path value" << std::endl; 
            // Make sure that there is no other payload at the dropoff point, prune path if necessary
            std::vector<Position>& path = deliveryPathResult.halfwayPath.value();
            // if (path.size() == 0) {
            //     // std::cout << "Shouldn't print!" << std::endl;         
            //     // payloadCandidates.clear();
            //     // logLine("robot " + std::to_string(robot->getId()) + " found no lease candidate");
            //     // return BT::NodeStatus::FAILURE; 
            //     continue; 
            // }
            // bool prunedPath = false;
            // for (int i = path.size() - 1; i >= 0; i--) {
                // std::cout << "path index = " + std::to_string(i) << std::endl; 
                //for (const auto& [payloadId, payloadState] : robot->getPayloads()) {
                    // if (payloadId == 21) {
                    //     std::cout << "I think payload 21 is at (" <<
                    //     std::to_string(payloadState.payload.currPos.row) <<
                    //     ", " << std::to_string(payloadState.payload.currPos.col) <<
                    //     ")" << std::endl; 

                    // }
                //}
                // if (pos2PayloadIds.find(path[i]) == pos2PayloadIds.end() && 
                //     path[i] != robot->getBasePos()) {
                //     path.erase(path.begin() + i + 1, path.end()); 
                //     // std::cout << "new dropoff point location is (" <<
                //     // std::to_string(path[i].row) << ", " << std::to_string(path[i].col) <<
                //     // ")" << std::endl; 
                //     prunedPath = true;
                //     break; 
                // }
            // }
            // If we didn't prune path at all then prune the path entirely
            // such that payloadPickupPosIsDropoffPos will be true
            // if (!prunedPath) {
            //     path.erase(path.begin() + 1, path.end());
            // }

            // bool payloadPickupPosIsDropoffPos = path.back() == payload.currPos;
            // if (payloadPickupPosIsDropoffPos) {
            //     std::cout << "payloadPickupPosIsDropoffPos is true!" << std::endl; 
            // } else {
            //     std::cout << "payloadPickupPosIsDropoffPos is false!" << std::endl; 
            // } 
            // bool iAmTrappingAPayloadThatNeedsToMove = false;
            // std::vector<int> payloadIdsAtPickupPos = pos2PayloadIds[path.front()]; 
            // for (const int pId : payloadIdsAtPickupPos) {
            //     const Payload payload_ = robot->getPayloads().at(pId).payload; 
            //     if (payload_.currLayer != payload_.goalLayer ||
            //         payload_.currPos != payload_.goalPos) {
            //             iAmTrappingAPayloadThatNeedsToMove = true;
            //             break; 
            //         }
            // }
            // if (path.back() == robot->getBasePos() || 
            //     (payloadPickupPosIsDropoffPos && payload.currPos == payload.goalPos) || 
            //     (!iAmTrappingAPayloadThatNeedsToMove)) {
            //     continue; 
            // }
            // If path has been pruned so the ending location of the payload is the payload's current
            // location, and the payload is already in the correct position,
            // we need to have the robot retrace its steps. 
            // if (payloadPickupPosIsDropoffPos) {
            //     // std::cout << "I need to see this" << std::endl;
            //     deliveryPathResult.halfwayPath = pathToPayloadResult.fullPath.value();
            //     std::vector<Position>& tempPath = deliveryPathResult.halfwayPath.value();
            //     int pathSize = tempPath.size();
            //     for (int i = pathSize - 1; i >= 0 ; i--) {
            //         // std::cout << "tempPath index = " + std::to_string(i) << std::endl; 
            //         if (pos2PayloadIds.find(tempPath[i]) == pos2PayloadIds.end() &&
            //             tempPath[i] != robot->getBasePos()) {
            //             tempPath.erase(tempPath.begin(), tempPath.begin() + i); 
            //             std::reverse(tempPath.begin(), tempPath.end()); 
            //             break; 
            //         }
            //     }
                // if (tempPath.empty() || tempPath.back() == robot->getBasePos()) {
                //     // std::cout << "temp path is empty or temp path ends at robot base pos" << std::endl;
                //     continue;
                // }
        //     }
        
        if (deliveryPathResult.halfwayPath.value().size() == 0) {
            continue; 
        }
        if (deliveryPathResult.halfwayRemainingDistance ==
            std::numeric_limits<int>::max()) {
            continue;
        }

        const int totalDistance = static_cast<int>(
            pathToPayloadResult.fullPath->size() +
            deliveryPathResult.halfwayPath->size());
        if (!bestHalfwayCandidate.has_value() ||
            deliveryPathResult.halfwayRemainingDistance <
                bestHalfwayCandidate->remainingDistance ||
            (deliveryPathResult.halfwayRemainingDistance ==
                 bestHalfwayCandidate->remainingDistance &&
             totalDistance < bestHalfwayCandidate->totalDistance) ||
            (deliveryPathResult.halfwayRemainingDistance ==
                 bestHalfwayCandidate->remainingDistance &&
             totalDistance == bestHalfwayCandidate->totalDistance &&
             payloadId < bestHalfwayCandidate->payloadId)) {
            bestHalfwayCandidate = LeasePathCandidate{
                payloadId,
                *pathToPayloadResult.fullPath,
                *deliveryPathResult.halfwayPath,
                totalDistance,
                deliveryPathResult.halfwayRemainingDistance
            };
        }
    }
    

    LeasePathCandidate* selectedCandidate = nullptr;
    if (bestFullCandidate.has_value()) {
        selectedCandidate = &bestFullCandidate.value(); 
        // ==> We have a full path to the goal pos
        // std::cout << "We have a full path to the goal pos" << std::endl; 
        // selectedCandidate = &bestFullCandidate.value();
        // const Payload& candidatePayload = 
        //     robot->getPayloads().at(bestFullCandidate.value().payloadId).payload;
        // if (candidatePayload.currPos == candidatePayload.goalPos &&
        //     candidatePayload.currLayer != candidatePayload.goalLayer) {
        //     // std::cout << "Should not print!" << std::endl; 
        //     // => payload is in right position, wrong layer
        //      // TODO: modify path here
        //     std::vector<Position> pathToPayload = bestFullCandidate.value().pathToPayload;
        //     if (pathToPayload.size() == 0) {
        //         throw std::runtime_error("Candidate has length 0 path to payload"); 
        //     }
        //     for (int i = pathToPayload.size() - 1; 
        //          i > pathToPayload.size() - pathToPayload.size() / 4; 
        //          i--) {
        //         if (pos2PayloadIds.find(pathToPayload[i]) == pos2PayloadIds.end()) {
        //             pathToPayload.erase(pathToPayload.begin() + i + 1, pathToPayload.end()); 
        //             selectedCandidate->deliveryPath = pathToPayload; 
        //         }
        //     }
        // }
    } else if (bestHalfwayCandidate.has_value()) {
        // std::cout << "We have a halfway path!" << std::endl; 
        selectedCandidate = &bestHalfwayCandidate.value();
    }
    
    if (selectedCandidate != nullptr) {
        const Payload bestPayload = payloadCandidates.at(selectedCandidate->payloadId);
        std::vector<Position> path = selectedCandidate->pathToPayload;
        path.insert(
            path.end(),
            selectedCandidate->deliveryPath.begin() + 1,
            selectedCandidate->deliveryPath.end());
        payloadCandidates.clear();
        payloadCandidates.insert({selectedCandidate->payloadId, bestPayload});
        robot->incLeaseId(); 
        double leaseTime = calculateLeaseTime(path);
        Lease lease = {
            robot->getLeaseId(),
            path,
            selectedCandidate->pathToPayload.size() - 1,
            leaseTime,
            leaseTime,
            selectedCandidate->payloadId 
        };
        std::unordered_set<int> acks;
        // Vote for self
        acks.insert(robot->getId());
        std::unordered_set<int> nacks; 
        LeaseAttempt leaseAttempt = {lease, acks, nacks, selectedCandidate->payloadId};
        // Backoff is incremented when we try the same payload id and dropoff destination again
        LeaseBackoff* leaseBackoff = robot->getLeaseBackoff(); 
        if (leaseBackoff == nullptr || 
            (leaseBackoff->lease.payloadId != lease.payloadId) ||
            leaseBackoff->lease.positions.back() != lease.positions.back()) {
            LeaseBackoff lb = {lease, 0}; 
            robot->setLeaseBackoff(lb); 
        } else {
            leaseBackoff->numBackoffs++;
        }
        robot->setLeaseAttempt(leaseAttempt); 
        logLine("robot " + std::to_string(robot->getId()) +
                " selected lease"
                + " payload_id=" + std::to_string(selectedCandidate->payloadId) +
                " lease_id=" + std::to_string(robot->getLeaseId()) +
                " drop=(" + std::to_string(path.back().row) +
                "," + std::to_string(path.back().col) + ")" +
                " cells=" + std::to_string(path.size()) +
                " backoff_retries=" +
                std::to_string(robot->getLeaseBackoff()->numBackoffs));
        // if (robot->getNumPayloadPickupLocationsLeft() == 1) {
        //     std::cout << "robot " << std::to_string(robot->getId()) << " is going for payload " 
        //     << std::to_string(selectedCandidate->payloadId) << std::endl; 
        // }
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

// Class IsLeasePendingPeriodLive
BT::NodeStatus IsLeasePendingPeriodLive::tick() {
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
    leasePendingTask.ticksBeforeRevoke--; 
    if (leasePendingTask.ticksBeforeRevoke <= 0) {
        LeaseAttempt* leaseAttempt = robot->getLeaseAttempt();
        if (leaseAttempt != nullptr) {
            logLine("robot " + std::to_string(robot->getId()) +
                    " revoke lease attempt"
                    " reason=pending_timeout"
                    " lease_id=" + std::to_string(leaseAttempt->lease.id) +
                    " payload_id=" + std::to_string(leaseAttempt->payloadId) +
                    " ack_count=" + std::to_string(leaseAttempt->acks.size()) +
                    " nack_count=" + std::to_string(leaseAttempt->nacks.size()) +
                    " ackers=" + formatRobotIds(leaseAttempt->acks) +
                    " nackers=" + formatRobotIds(leaseAttempt->nacks));
        }
        return BT::NodeStatus::FAILURE;
    } else {
        return BT::NodeStatus::SUCCESS;
    }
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

// Class IsNextPosOpenForCarry
BT::NodeStatus IsNextPosOpenForCarry::tick() {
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
    Lease* currLease = robot->getCurrLease();
    if (currLease == nullptr) {
        throw std::runtime_error("Is carrying but does not have current lease"); 
    }
    if (carryTask.posIdx + 1 >= currLease->positions.size()) {
        throw std::runtime_error("Next carry position does not exist in lease positions");
    }
    Position nextCarryPos = currLease->positions[carryTask.posIdx + 1];
    // If the next position is not the carry destination we don't need to check further 
    auto it = robot->getPayloads().find(carryTask.payloadId); 
    if (it == robot->getPayloads().end()) {
        throw std::runtime_error("Payload that we are carrying not found in robot's payload collection");
    }
    // if (it->second.payload.goalPos != nextCarryPos) {
    //     return BT::NodeStatus::SUCCESS;
    // }
    if (carryTask.goalPos != nextCarryPos) {
        return BT::NodeStatus::SUCCESS;
    }
    auto it2 = robot->getSensorInput().find(nextCarryPos);
    if (it2 == robot->getSensorInput().end()) {
        throw std::runtime_error("No sensor data found from next carry position");
    }
    for (const Payload& payload : it2->second.payloads) {
        if (payload.currLayer == carryTask.goalLayer) {
            // => There is already a payload where we need to drop our current payload at
            // Update known payloads
            // robot->updateOnePayloadLoc(payload.id, payload.currPos); 
            return BT::NodeStatus::FAILURE; 
        }
    }
    
    return BT::NodeStatus::SUCCESS;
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
    Lease* currLease = robot->getCurrLease();
    if (currLease == nullptr || currLease->positions.empty()) {
        return BT::NodeStatus::FAILURE;
    }

    const Payload& payload = robot->getPayloads().at(loadTask.payloadId).payload;
    const Position dropPos = currLease->positions.back();
    const std::vector<Position>& leasePositions = robot->getCurrLease()->positions; 
    auto it = std::find(leasePositions.begin(), leasePositions.end(), robot->getPos());
    if (it == leasePositions.end()) {
        throw std::runtime_error("Couldn't find current loading position in lease");
        return BT::NodeStatus::FAILURE;
    }
    int posIdx = std::distance(leasePositions.begin(), it);

    robot->assignCarryTask(
        loadTask.payloadId,
        dropPos,
        dropPos == payload.goalPos ? payload.goalLayer : payload.currLayer,
        posIdx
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
    int posIdx; 
    if (robot->getBasePos() == robot->getPos()) {
        posIdx = 0; 
    } else {
        Lease* currLease = robot->getCurrLease();
        if (currLease == nullptr || currLease->positions.empty()) {
            return BT::NodeStatus::FAILURE;
        }
        std::vector<Position> leasePositions = currLease->positions; 
        auto it = std::find(leasePositions.begin(), leasePositions.end(), robot->getPos());
        if (it == leasePositions.end()) {
            throw std::runtime_error("Couldn't find current loading position in lease");
            return BT::NodeStatus::FAILURE;
        }
        posIdx = std::distance(leasePositions.begin(), it);
    }
    robot->assignMoveTask(goalPos, returningToBaseRes.value() == 1, posIdx);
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

// Class TerminateCurrLease
BT::NodeStatus TerminateCurrLease::tick() {
    auto robotRes = getInput<Robot*>("robot");
    if (!robotRes) {
        return BT::NodeStatus::FAILURE;
    }

    Robot* robot = robotRes.value();
    if (robot == nullptr) {
        return BT::NodeStatus::FAILURE;
    }
    Lease* currLease = robot->getCurrLease();
    if (currLease == nullptr) {
        return BT::NodeStatus::FAILURE;
    }
    robot->prepareLeaseTermMsg(currLease->id);
    robot->clearCurrLease();
    robot->removeKnownLease(robot->getId());
    return BT::NodeStatus::SUCCESS;
}

// Class TerminateLeaseAttempt
BT::NodeStatus TerminateLeaseAttempt::tick() {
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

    logLine("robot " + std::to_string(robot->getId()) +
            " terminate lease attempt"
            " lease_id=" + std::to_string(leaseAttempt->lease.id) +
            " payload_id=" + std::to_string(leaseAttempt->payloadId));
    robot->prepareLeaseTermMsg(leaseAttempt->lease.id);
    robot->clearLeaseAttempt();
    robot->removeKnownLease(robot->getId());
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
        LeaseAttempt* leaseAttempt = robot->getLeaseAttempt();
        logLine("robot " + std::to_string(robot->getId()) +
        " send lease request msg_id=" +
        std::to_string(leasePendingTask.fullLeaseReqMsg.message_id()) +
        " lease_id=" +
            std::to_string(leasePendingTask.fullLeaseReqMsg.lease_req().lease_id()) +
        " revoke_in=" + std::to_string(static_cast<int>(leasePendingTask.ticksBeforeRevoke)) +
        (leaseAttempt != nullptr
             ? " ack_count=" + std::to_string(leaseAttempt->acks.size()) +
                   " nack_count=" + std::to_string(leaseAttempt->nacks.size())
             : ""));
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
    int newIdx = carryTask.posIdx + 1; 
    if (carryTask.posIdx + 1 >= positions.size()) {
        throw std::runtime_error("Index out of range!"); 
    }
    newPos = positions[newIdx];
    robot->moveTo(newPos);
    robot->tickCarryPosIdx(); 
    robot->updateOnePayloadLoc(carryTask.payloadId, newPos); 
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
        robot->getPayloadId2LampClock().at(carryTask.payloadId).clock);
    payloadLocation->set_carrying(carryBool); 
    robot->addToOutbox(msg); 
    
    return BT::NodeStatus::SUCCESS;
};
