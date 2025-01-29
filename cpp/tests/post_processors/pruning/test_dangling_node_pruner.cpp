#include "test_dangling_node_pruner.hpp"

#include "cr_reach_flow/reach_graph/reach_graph.hpp"

using namespace reach_flow::post_processors;

using reach_flow::nodes::DynamicReachNode;
using reach_flow::reach_graph::ReachGraph;

TEST_F(DanglingNodePrunerTest, Process) {
    auto reach_graph = ReachGraph<DynamicReachNode>::from_reach_nodes({
        {0,
         {std::make_shared<DynamicReachNode>(std::nullopt, std::unordered_set<size_t>{}),
          std::make_shared<DynamicReachNode>(base_set, std::unordered_set<size_t>{})}},
        {1,
         {std::make_shared<DynamicReachNode>(std::nullopt, std::unordered_set<size_t>{1}),
          std::make_shared<DynamicReachNode>(std::nullopt, std::unordered_set<size_t>{1})}},
    });

    dangling_node_pruner.process(reach_graph);

    auto vertices_0 = reach_graph.get_vertices_at_step(0);
    ASSERT_EQ(vertices_0.size(), 1);
    EXPECT_EQ(reach_graph[vertices_0[0]].second->get_set().position_rectangle(), base_set.position_rectangle());

    EXPECT_EQ(reach_graph.get_vertices_at_step(1).size(), 2);
}
