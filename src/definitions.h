#pragma once
#include <string>
#include <SFML/Graphics.hpp>
#include <unordered_set>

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

static const double LEASE_TIME = 10.0;

struct Lease {
    // message id of the lease that was sent
    int id; 
    std::unordered_set<Position> positions; 
    Position goalPos; 
    double duration = LEASE_TIME; 

    bool operator==(const Lease& other) const {
        return id == other.id;
    }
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

float computePythDist(Position p1, Position p2);
