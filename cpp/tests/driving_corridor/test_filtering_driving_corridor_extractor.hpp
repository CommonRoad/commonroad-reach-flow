#pragma once

#include "connected_base_sets.hpp"

#include "cr_reach_flow/driving_corridor/filtering_driving_corridor_extractor.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"

#include <gtest/gtest.h>

class FilteringDrivingCorridorExtractorTest : public testing::Test {
  protected:
    FilteringDrivingCorridorExtractorTest();

    const ConnectedBaseSets base_sets;

    const reach_flow::reach_graph::ReachGraph<reach_flow::nodes::DynamicReachNode> reach_graph;
    const reach_flow::driving_corridor::DrivingCorridor<reach_flow::nodes::DynamicReachNode> lon_corridor;
    const std::unordered_map<int, double> lon_trajectory;
    reach_flow::driving_corridor::FilteringDrivingCorridorExtractor<reach_flow::nodes::DynamicReachNode, double>
        extractor;
};
