#pragma once
#include "definitions.h"
#include "messages.pb.h"
#include <variant>

static const int FUEL_MAX = 100;
// how many game ticks to perform one action (MOVE, CARRY, LOAD)
static const int NUM_TICKS = 3;
static const double LEASE_PENDING_WAIT_TIME = 10; 

struct Idle {};
struct Moving {
    int tick; 
    Position goalPos;
    bool returningToBase; 
};
struct Fueling {};
struct Loading {
    int tick;
    int payloadId; 
};
struct Carrying {
    int tick; 
    int payloadId;
    Position goalPos;
    int goalLayer;
}; 

struct LeaseStaging {
    int tick;
    int waitTicks; 
};

struct LeasePending {
    double leaseCreationTime;
    double timeBeforeRevoke;
    robotnet::RobotMessage fullLeaseReqMsg;
};

struct Stuck {};

using Task = std::variant<Idle, Moving, Fueling, Loading, Carrying, 
                        LeaseStaging, LeasePending, Stuck>;

template <typename T>
bool isState(const Task& task) {
    return std::holds_alternative<T>(task);
}
