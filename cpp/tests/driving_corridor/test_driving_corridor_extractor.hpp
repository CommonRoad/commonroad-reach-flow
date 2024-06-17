#pragma once

#include "cr_reach_flow/driving_corridor/driving_corridor_extractor.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"

#include <gtest/gtest.h>

class DrivingCorridorExtractorTest : public testing::Test {
  protected:
    DrivingCorridorExtractorTest();

    // Group of connected base sets (if 11 is left out, the remaining base set are not connected)
    const reach_flow::sets::BaseSet base_set11{{0, 0, 1, 1}, {0, 0, 1, 1}};
    const reach_flow::sets::BaseSet base_set12{{0, 0, 0.7, 0.7}, {1, 1, 2, 2}};
    const reach_flow::sets::BaseSet base_set13{{1, 1, 2, 2}, {0, 0, 0.8, 0.8}};

    // Disconnected base sets
    const reach_flow::sets::BaseSet base_set2{{-5, 0, 1, 1}, {2, 2, 3, 3}};
    const reach_flow::sets::BaseSet base_set3{{2, 2, 3, 3}, {4, 4, 5, 5}};

    const reach_flow::data_structure::ReachGraph<reach_flow::nodes::DynamicReachNode> reach_graph;
    const reach_flow::driving_corridor::DrivingCorridorExtractor<reach_flow::nodes::DynamicReachNode> extractor;
};
