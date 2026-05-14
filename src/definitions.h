#pragma once
#include <cmath>
#include <string>
#include <SFML/Graphics.hpp>
#include <unordered_set>
#include "messages.pb.h"

static const int FUEL_MAX = 100;
// how many game ticks to perform one action (MOVE, CARRY, LOAD)
static const int ACTION_TICKS = 6;
static const int MSG_TICKS = ACTION_TICKS / 2; 
static const int LEASE_PENDING_WAIT_TIME = 25; 
static const double ROBOT_FAILURE_MARGIN_TICKS = 10.0;
static const double NETWORK_MARGIN_TICKS = 100.0;
// Worst case clock drift is delta .01 time units per tree tick
static const double WORST_CASE_CLOCK_DRIFT_DELTA = 0.01; 
static const int PAYLOAD_POSITION_SEND_TICKS = ACTION_TICKS * 5; 
static const int RESEND_COUNT = 5;
static const int RESEND_EVERY = 5; 
static const int BACKOFF_TICKS = 4; 

struct Position {
    int row;
    int col;

    bool operator==(const Position& other) const {
        return row == other.row && col == other.col;
    }

    bool operator!=(const Position& other) const {
        return !(*this == other);
    }
};

namespace std {
template <>
struct hash<Position> {
    std::size_t operator()(const Position& pos) const noexcept {
        std::size_t rowHash = std::hash<int>{}(pos.row);
        std::size_t colHash = std::hash<int>{}(pos.col);
        return rowHash ^ (colHash << 1);
    }
};
}  // namespace std

// Uses the lease data to determine how long lease should be for
double calculateLeaseTime(const std::vector<Position>& positions);

inline int calculateLeaseStagingTime(const std::vector<Position>& positions) {
    // Crude first attempt, can develop more complex algorithm if needed
    return static_cast<int>(std::round(calculateLeaseTime(positions) / 30));  
}

struct Lease {
    // message id of the lease that was sent
    const int id; 
    const std::vector<Position> positions; 
    const int payloadPickupPosIdx;
    const double duration;
    double timeLeft;  
    int payloadId;

    bool operator==(const Lease& other) const {
        return positions == other.positions;
    }
};

struct KnownLease {
    Lease lease; 
    bool terminated; 
};

struct LeaseBackoff {
    Lease lease;
    int numBackoffs; 
};


namespace std {
template <>
struct hash<Lease> {
    std::size_t operator()(const Lease& lease) const noexcept {
        return std::hash<int>{}(lease.id);
    }
};
}  // namespace std

struct LeaseAttempt {
    Lease lease; 
    // ids of robots who have acked this lease
    std::unordered_set<int> acks; 
    std::unordered_set<int> nacks; 
    int payloadId; // Which payload we are going after
};

struct Payload {
    const int id; 
    Position currPos;
    int currLayer;
    const Position goalPos;
    const int goalLayer;

    bool operator<(const Payload& other) const {
        if (currPos.row != other.currPos.row) {
            return currPos.row < other.currPos.row;
        } 
        else if (currPos.col != other.currPos.col) {
            return currPos.col < other.currPos.col;
        } 
        // Counting on fact that 2 payloads cannot occupy same layer
        else {
            return currLayer > other.currLayer;
        }
    }
};

struct PayloadState {
    Payload payload;
    // Is -1 if the payload is not being carried
    int carrierRobotId;
};


struct LamportStamp {
    int clock; 
    int senderId; 
    bool operator<(const LamportStamp& other) {
        if (clock < other.clock) {
            return true;
        }
        else if (clock > other.clock) {
            return false;
        }
        else {
            return senderId < other.senderId; 
        }
    }

};

struct SensorData {
    Position loc; 
    const std::vector<Payload> payloads;
    const int robotId; 
}; 

struct ResendMessage {
    robotnet::RobotMessage msg;
    int resendCount; 
    int tickOfLastResend; 
};

float computePythDist(Position p1, Position p2);
std::string toString(const Lease& lease);
