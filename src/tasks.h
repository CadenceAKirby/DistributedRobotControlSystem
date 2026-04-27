#pragma once
#include "definitions.h"
#include "messages.pb.h"
#include <variant>

static const int FUEL_MAX = 100;
// how many game ticks to perform one action (MOVE, CARRY, LOAD)
static const int ACTION_TICKS = 6;
static const int MSG_TICKS = ACTION_TICKS / 2; 
static const double LEASE_PENDING_WAIT_TIME = 10; 

struct Idle {};
struct Moving {
    int tick; 
    Position goalPos;
    bool returningToBase; 
    int posIdx; // index of position we are currently in in the lease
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
    int posIdx; // index of position we are currently in in the lease
}; 

struct LeaseStaging {
    int tick;
    int waitTicks; 
};

struct LeasePending {
    double leaseCreationTime;
    double timeBeforeRevoke;
    robotnet::RobotMessage fullLeaseReqMsg;
    int ticksBeforeResend; 
};

struct Stuck {};

using Task = std::variant<Idle, Moving, Fueling, Loading, Carrying, 
                        LeaseStaging, LeasePending, Stuck>;

template <typename T>
bool isState(const Task& task) {
    return std::holds_alternative<T>(task);
}
