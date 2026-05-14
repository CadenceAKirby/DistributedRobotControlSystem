#pragma once
#include "definitions.h"
#include "messages.pb.h"
#include <variant>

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
    double ticksBeforeRevoke;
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
