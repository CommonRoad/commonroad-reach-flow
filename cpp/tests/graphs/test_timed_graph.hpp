#pragma once

#include "cr_reach_flow/graphs/timed_graph.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class TimedGraphTest : public testing::Test {
  protected:
    TimedGraphTest();

    reach_flow::sets::BaseSet base_set1{{0, 0, 1, 1}, {2, 2, 3, 3}};
    reach_flow::sets::BaseSet base_set2{{1, 1, 2, 2}, {3, 3, 4, 4}};
    reach_flow::sets::BaseSet base_set3{{2, 2, 3, 3}, {4, 4, 5, 5}};

    reach_flow::graphs::TimedGraph<reach_flow::nodes::DynamicReachNode> timed_graph;

    reach_flow::graphs::TimedGraph<int> timed_graph_paths;
    reach_flow::graphs::TimedGraph<int>::Vertex src0;
    reach_flow::graphs::TimedGraph<int>::Vertex src1;
    reach_flow::graphs::TimedGraph<int>::Vertex v10;
    reach_flow::graphs::TimedGraph<int>::Vertex v11;
    reach_flow::graphs::TimedGraph<int>::Vertex v20;
    reach_flow::graphs::TimedGraph<int>::Vertex v21;
    reach_flow::graphs::TimedGraph<int>::Vertex dst0;
    reach_flow::graphs::TimedGraph<int>::Vertex dst1;
};
