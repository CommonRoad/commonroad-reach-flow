#include "test_component_graph.hpp"

#include <gmock/gmock.h>

using namespace reach_flow::reach_graph;

using reach_flow::nodes::DynamicReachNode;
using testing::UnorderedElementsAre;

using ReachVertex = ComponentGraph<DynamicReachNode>::Vertex;

ComponentGraphTest::ComponentGraphTest()
    : reach_graph(ReachGraph<DynamicReachNode>::from_reach_nodes(
          {{0,
            {std::make_shared<DynamicReachNode>(base_sets.base_set11, std::unordered_set<size_t>{}),
             std::make_shared<DynamicReachNode>(base_sets.base_set12, std::unordered_set<size_t>{}),
             std::make_shared<DynamicReachNode>(base_sets.base_set13, std::unordered_set<size_t>{})}},
           {1,
            {std::make_shared<DynamicReachNode>(base_sets.base_set2, std::unordered_set<size_t>{0, 1, 2}),
             std::make_shared<DynamicReachNode>(base_sets.base_set3, std::unordered_set<size_t>{1, 2})}}})),
      component_graph(reach_graph) {}

TEST_F(ComponentGraphTest, NumNodes) { EXPECT_EQ(component_graph.num_nodes(), 5); }

TEST_F(ComponentGraphTest, Structure) {
    const auto reach_vertices_0 = reach_graph.get_vertices_at_step(0);
    ASSERT_EQ(reach_vertices_0.size(), 3);
    const auto reach_vertices_1 = reach_graph.get_vertices_at_step(1);
    ASSERT_EQ(reach_vertices_1.size(), 2);

    const auto nodes_0 = component_graph.get_nodes_at_step(0);
    EXPECT_THAT(nodes_0,
                UnorderedElementsAre(std::unordered_set{reach_vertices_0[0], reach_vertices_0[1], reach_vertices_0[2]},
                                     std::unordered_set{reach_vertices_0[1]}, std::unordered_set{reach_vertices_0[2]}));

    const auto nodes_1 = component_graph.get_nodes_at_step(1);
    EXPECT_THAT(nodes_1,
                UnorderedElementsAre(std::unordered_set{reach_vertices_1[0]}, std::unordered_set{reach_vertices_1[1]}));

    const auto vertices_1 = component_graph.get_vertices_at_step(1);
    ASSERT_EQ(vertices_1.size(), 2);
    const auto flipped = !component_graph[vertices_1[0]].second.contains(reach_vertices_1[0]);
    const auto vertex_10 = flipped ? vertices_1[1] : vertices_1[0];
    const auto vertex_11 = flipped ? vertices_1[0] : vertices_1[1];

    std::vector<std::unordered_set<ReachVertex>> predecessors_10;
    for (const auto &pred : component_graph.get_predecessors(vertex_10)) {
        predecessors_10.emplace_back(component_graph[pred].second);
    }
    EXPECT_THAT(predecessors_10, UnorderedElementsAre(std::unordered_set{reach_vertices_0[0], reach_vertices_0[1],
                                                                         reach_vertices_0[2]}));

    std::vector<std::unordered_set<ReachVertex>> predecessors_11;
    for (const auto &pred : component_graph.get_predecessors(vertex_11)) {
        predecessors_11.emplace_back(component_graph[pred].second);
    }
    EXPECT_THAT(predecessors_11,
                UnorderedElementsAre(std::unordered_set{reach_vertices_0[1]}, std::unordered_set{reach_vertices_0[2]}));
}
