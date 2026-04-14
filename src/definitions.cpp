#include "definitions.h"
#include <cmath>
#include "tasks.h"


float computePythDist(Position p1, Position p2) {
    float dRow = float(p1.row) - float(p2.row);
    float dCol = float(p1.col) - float(p2.col);
    return std::sqrt(dRow * dRow + dCol * dCol);
}

double calculateLeaseTime(const std::unordered_set<Position>& positions) {

    int moveTime = static_cast<double>(positions.size()) * NUM_TICKS;
    double loadTime = NUM_TICKS;
    double baseTime = moveTime + loadTime + NETWORK_MARGIN_TICKS + ROBOT_FAILURE_MARGIN_TICKS;
    return baseTime + baseTime * WORST_CASE_CLOCK_DRIFT_DELTA;
}