#include "definitions.h"
#include <cmath>


float computePythDist(Position p1, Position p2) {
    float dRow = float(p1.row) - float(p2.row);
    float dCol = float(p1.col) - float(p2.col);
    return std::sqrt(dRow * dRow + dCol * dCol);
}