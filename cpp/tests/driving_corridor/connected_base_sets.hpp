#pragma once

#include "cr_reach_flow/sets/base_set.hpp"

struct ConnectedBaseSets {
    // Group of connected base sets (if 11 is left out, the remaining base set are not connected)
    // area = 1.0
    const reach_flow::sets::BaseSet base_set11{{0, 0, 1, 1}, {0, 0, 1, 1}};
    // area = 1.125
    const reach_flow::sets::BaseSet base_set12{{1, 1, 1.9, 1.9}, {0.75, 0.75, 2, 2}};
    // area = 1.25
    const reach_flow::sets::BaseSet base_set13{{1, 1, 2, 2}, {-1, -1, 0.25, 0.25}};

    // Disconnected base sets
    // area = 6.0
    const reach_flow::sets::BaseSet base_set2{{-5, 0, 1, 1}, {3, 2, 4, 3}};
    // area = 1.0
    const reach_flow::sets::BaseSet base_set3{{2, 2, 3, 3}, {5, 4, 6, 5}};
};
