#pragma once
#include "definitions.h"
#include <variant>

static const int FUEL_MAX = 100;
// how many game ticks to perform one action (MOVE, CARRY, LOAD)
static const int NUM_TICKS = 3;

struct Idle {};
struct Moving {
    int tick; 
    Position goalPos;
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

using Task = std::variant<Idle, Moving, Fueling, Loading, Carrying>;

template <typename T>
bool isState(const Task& task) {
    return std::holds_alternative<T>(task);
}
