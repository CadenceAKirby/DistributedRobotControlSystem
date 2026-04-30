#include "definitions.h"
#include <cmath>
#include <sstream>
#include "tasks.h"


float computePythDist(Position p1, Position p2) {
    float dRow = float(p1.row) - float(p2.row);
    float dCol = float(p1.col) - float(p2.col);
    return std::sqrt(dRow * dRow + dCol * dCol);
}

double calculateLeaseTime(const std::vector<Position>& positions) {

    int moveAndCarryTime = static_cast<double>(positions.size()) * ACTION_TICKS;
    double loadTime = ACTION_TICKS;
    double baseTime = 2 * moveAndCarryTime + loadTime + NETWORK_MARGIN_TICKS + ROBOT_FAILURE_MARGIN_TICKS;
    return baseTime + baseTime * WORST_CASE_CLOCK_DRIFT_DELTA;
}

std::string toString(const Lease& lease) {
    std::ostringstream out;
    out << "Lease{id=" << lease.id
        << ", duration=" << lease.duration
        << ", timeLeft=" << lease.timeLeft
        << ", positions=[";

    for (std::size_t i = 0; i < lease.positions.size(); ++i) {
        const Position& pos = lease.positions[i];
        if (i > 0) {
            out << ", ";
        }
        out << "(" << pos.row << ", " << pos.col << ")";
    }

    out << "]}";
    return out.str();
}
