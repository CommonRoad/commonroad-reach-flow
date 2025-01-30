#pragma once

#include "../driving_corridor/connected_base_sets.hpp"

#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/reach_graph/component_graph.hpp"

#include <gtest/gtest.h>

class ComponentGraphTest : public testing::Test {
  protected:
    ComponentGraphTest();

    const ConnectedBaseSets base_sets;

    const reach_flow::reach_graph::ReachGraph<reach_flow::nodes::DynamicReachNode> reach_graph;
    const reach_flow::reach_graph::ComponentGraph<reach_flow::nodes::DynamicReachNode> component_graph;
};
