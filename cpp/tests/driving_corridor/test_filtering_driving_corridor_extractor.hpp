#pragma once

#include "connected_base_sets.hpp"

#include "cr_reach_flow/driving_corridor/filtering_driving_corridor_extractor.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"

#include <gtest/gtest.h>

class FilteringDrivingCorridorExtractorTest : public testing::Test {
  protected:
    FilteringDrivingCorridorExtractorTest();

    const ConnectedBaseSets base_sets;

    const reach_flow::graphs::ComponentGraph<reach_flow::nodes::DynamicReachNode> comp_graph;
    reach_flow::driving_corridor::FilteringDrivingCorridorExtractor<reach_flow::nodes::DynamicReachNode, double>
        extractor;
};
