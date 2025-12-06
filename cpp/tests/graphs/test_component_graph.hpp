#pragma once

#include "../driving_corridor/connected_base_sets.hpp"

#include "cr_reach_flow/graphs/component_graph.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"

#include <gtest/gtest.h>

class ComponentGraphTest : public testing::Test {
  protected:
    ComponentGraphTest();

    const ConnectedBaseSets base_sets;

    const reach_flow::graphs::ReachGraph<reach_flow::nodes::DynamicReachNode> reach_graph;
    const reach_flow::graphs::ReachGraph<reach_flow::nodes::DynamicReachNode> reach_graph_backward_filtering;
    const reach_flow::graphs::ComponentGraph<reach_flow::nodes::DynamicReachNode> component_graph;
};
