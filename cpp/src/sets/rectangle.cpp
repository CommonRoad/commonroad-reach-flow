#include "cr_reach_flow/sets/rectangle.hpp"

#include <cmath>

using namespace reach_flow::sets;

double Rectangle::diagonal() const {
    return sqrt(diagonal_squared());
}

double Rectangle::diagonal_squared() const {
    return pow(length(), 2) + pow(width(), 2);
}
