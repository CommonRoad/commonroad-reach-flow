#include "test_reach_graph.hpp"

#include <gmock/gmock.h>

using namespace reach_flow::reach_graph;

using reach_flow::nodes::DynamicReachNode;
using testing::UnorderedElementsAre;

ReachGraphTest::ReachGraphTest()
    : reach_graph(ReachGraph<DynamicReachNode>::from_reach_nodes(
          {{0,
            {std::make_shared<DynamicReachNode>(base_set1, std::unordered_set<size_t>{}),
             std::make_shared<DynamicReachNode>(base_set2, std::unordered_set<size_t>{})}},
           {1,
            {std::make_shared<DynamicReachNode>(base_set1, std::unordered_set<size_t>{0}),
             std::make_shared<DynamicReachNode>(base_set3, std::unordered_set<size_t>{1})}},
           {2,
            {std::make_shared<DynamicReachNode>(base_set2, std::unordered_set<size_t>{0, 1}),
             std::make_shared<DynamicReachNode>(base_set3, std::unordered_set<size_t>{1})}}})) {}

TEST_F(ReachGraphTest, ConstructorThrows) {
    TimedGraph<DynamicReachNode>::Vertex v;
    // Parents at initial time step must be empty
    EXPECT_THROW(ReachGraph<DynamicReachNode>::from_reach_nodes(
                     {{0, {std::make_shared<DynamicReachNode>(base_set1, std::unordered_set<size_t>{0})}}}),
                 std::invalid_argument);
}

TEST_F(ReachGraphTest, InitialTimeStep) { EXPECT_EQ(reach_graph.get_initial_time_step(), 0); }

TEST_F(ReachGraphTest, FinalTimeStep) { EXPECT_EQ(reach_graph.get_final_time_step(), 2); }

TEST_F(ReachGraphTest, Vertices) {
    auto vertices = reach_graph.get_vertices();
    ASSERT_EQ(vertices.size(), 6);
    EXPECT_EQ(reach_graph.num_nodes(), 6);
    reach_graph.remove_vertex(vertices[0]);
    auto vertices_after = reach_graph.get_vertices();
    EXPECT_EQ(vertices_after.size(), 5);
    EXPECT_EQ(reach_graph.num_nodes(), 5);
}

TEST_F(ReachGraphTest, VerticesAtStep) {
    auto vertices_0 = reach_graph.get_vertices_at_step(0);
    ASSERT_EQ(vertices_0.size(), 2);
    EXPECT_EQ(reach_graph[vertices_0[0]].first, 0);
    EXPECT_EQ(reach_graph[vertices_0[1]].first, 0);
    EXPECT_EQ(reach_graph[vertices_0[0]].second->get_set().position_rectangle(), base_set1.position_rectangle());
    EXPECT_EQ(reach_graph[vertices_0[1]].second->get_set().position_rectangle(), base_set2.position_rectangle());
}

TEST_F(ReachGraphTest, NodesAtStep) {
    auto nodes_0 = reach_graph.get_nodes_at_step(0);
    ASSERT_EQ(nodes_0.size(), 2);
    EXPECT_EQ(nodes_0[0]->get_set().position_rectangle(), base_set1.position_rectangle());
    EXPECT_EQ(nodes_0[1]->get_set().position_rectangle(), base_set2.position_rectangle());
}

TEST_F(ReachGraphTest, Successors) {
    auto vertices_0 = reach_graph.get_vertices_at_step(0);
    auto vertices_1 = reach_graph.get_vertices_at_step(1);
    auto vertices_2 = reach_graph.get_vertices_at_step(2);

    EXPECT_EQ(reach_graph.num_successors(vertices_0[0]), 1);
    EXPECT_THAT(reach_graph.get_successors(vertices_0[0]), UnorderedElementsAre(vertices_1[0]));

    EXPECT_EQ(reach_graph.num_successors(vertices_0[1]), 1);
    EXPECT_THAT(reach_graph.get_successors(vertices_0[1]), UnorderedElementsAre(vertices_1[1]));

    EXPECT_EQ(reach_graph.num_successors(vertices_1[0]), 1);
    EXPECT_THAT(reach_graph.get_successors(vertices_1[0]), UnorderedElementsAre(vertices_2[0]));

    EXPECT_EQ(reach_graph.num_successors(vertices_1[1]), 2);
    EXPECT_THAT(reach_graph.get_successors(vertices_1[1]), UnorderedElementsAre(vertices_2[0], vertices_2[1]));

    EXPECT_EQ(reach_graph.num_successors(vertices_2[0]), 0);
    EXPECT_TRUE(reach_graph.get_successors(vertices_2[0]).empty());

    EXPECT_EQ(reach_graph.num_successors(vertices_2[1]), 0);
    EXPECT_TRUE(reach_graph.get_successors(vertices_2[1]).empty());
}

TEST_F(ReachGraphTest, Predecessors) {
    auto vertices_0 = reach_graph.get_vertices_at_step(0);
    auto vertices_1 = reach_graph.get_vertices_at_step(1);
    auto vertices_2 = reach_graph.get_vertices_at_step(2);

    EXPECT_EQ(reach_graph.num_predecessors(vertices_0[0]), 0);
    EXPECT_TRUE(reach_graph.get_predecessors(vertices_0[0]).empty());

    EXPECT_EQ(reach_graph.num_predecessors(vertices_0[1]), 0);
    EXPECT_TRUE(reach_graph.get_predecessors(vertices_0[1]).empty());

    EXPECT_EQ(reach_graph.num_predecessors(vertices_1[0]), 1);
    EXPECT_THAT(reach_graph.get_predecessors(vertices_1[0]), UnorderedElementsAre(vertices_0[0]));

    EXPECT_EQ(reach_graph.num_predecessors(vertices_1[1]), 1);
    EXPECT_THAT(reach_graph.get_predecessors(vertices_1[1]), UnorderedElementsAre(vertices_0[1]));

    EXPECT_EQ(reach_graph.num_predecessors(vertices_2[0]), 2);
    EXPECT_THAT(reach_graph.get_predecessors(vertices_2[0]), UnorderedElementsAre(vertices_1[0], vertices_1[1]));

    EXPECT_EQ(reach_graph.num_predecessors(vertices_2[1]), 1);
    EXPECT_THAT(reach_graph.get_predecessors(vertices_2[1]), UnorderedElementsAre(vertices_1[1]));
}

TEST_F(ReachGraphTest, AddNodes) {
    const auto vertices = reach_graph.add_nodes(3, {std::make_shared<DynamicReachNode>(base_set1)});
    ASSERT_EQ(vertices.size(), 1);
    const auto &[time_step, node] = reach_graph[vertices[0]];
    EXPECT_EQ(time_step, 3);
    EXPECT_EQ(node->get_set().position_rectangle(), base_set1.position_rectangle());
    EXPECT_EQ(reach_graph.get_initial_time_step(), 0);
    EXPECT_EQ(reach_graph.get_final_time_step(), 3);
}

TEST_F(ReachGraphTest, AddNodesEmpty) {
    // Initial and final time step are also updated for empty vectors
    auto vertices = reach_graph.add_nodes(3, {});
    EXPECT_TRUE(vertices.empty());
    EXPECT_EQ(reach_graph.get_initial_time_step(), 0);
    EXPECT_EQ(reach_graph.get_final_time_step(), 3);
}

TEST_F(ReachGraphTest, AddEdge) {
    auto src = reach_graph.get_vertices_at_step(0)[0];
    auto dst = reach_graph.get_vertices_at_step(1)[1];
    reach_graph.add_edge(src, dst);
    EXPECT_EQ(reach_graph.num_successors(src), 2);
    EXPECT_EQ(reach_graph.num_predecessors(dst), 2);
}

TEST_F(ReachGraphTest, RemoveVertex) {
    auto vertex = reach_graph.get_vertices_at_step(0)[0];
    reach_graph.remove_vertex(vertex);
    auto vertices_0_after = reach_graph.get_vertices_at_step(0);
    ASSERT_EQ(vertices_0_after.size(), 1);
    EXPECT_EQ(reach_graph[vertices_0_after[0]].second->get_set().position_rectangle(), base_set2.position_rectangle());
    EXPECT_EQ(reach_graph.num_predecessors(reach_graph.get_vertices_at_step(1)[0]), 0);
}

TEST_F(ReachGraphTest, FilterByVertices) {
    auto vertices_0 = reach_graph.get_vertices_at_step(0);
    auto vertices_1 = reach_graph.get_vertices_at_step(1);
    auto vertices_2 = reach_graph.get_vertices_at_step(2);

    auto vertices_to_keep = std::unordered_set{vertices_0[1], vertices_1[1], vertices_2[0]};
    auto filtered_graph = reach_graph.filter_by_vertices(vertices_to_keep);

    EXPECT_EQ(filtered_graph.num_nodes(), 3);
    EXPECT_EQ(filtered_graph.get_initial_time_step(), 0);
    EXPECT_EQ(filtered_graph.get_final_time_step(), 2);

    auto filtered_vertices_0 = filtered_graph.get_vertices_at_step(0);
    auto filtered_vertices_1 = filtered_graph.get_vertices_at_step(1);
    auto filtered_vertices_2 = filtered_graph.get_vertices_at_step(2);

    ASSERT_EQ(filtered_vertices_0.size(), 1);
    EXPECT_EQ(filtered_graph[filtered_vertices_0[0]].second->get_set().position_rectangle(),
              base_set2.position_rectangle());

    ASSERT_EQ(filtered_vertices_1.size(), 1);
    EXPECT_EQ(filtered_graph[filtered_vertices_1[0]].second->get_set().position_rectangle(),
              base_set3.position_rectangle());

    ASSERT_EQ(filtered_vertices_2.size(), 1);
    EXPECT_EQ(filtered_graph[filtered_vertices_2[0]].second->get_set().position_rectangle(),
              base_set2.position_rectangle());

    EXPECT_EQ(filtered_graph.num_predecessors(filtered_vertices_2[0]), 1);
    EXPECT_THAT(filtered_graph.get_predecessors(filtered_vertices_2[0]), UnorderedElementsAre(filtered_vertices_1[0]));

    EXPECT_EQ(filtered_graph.num_predecessors(filtered_vertices_1[0]), 1);
    EXPECT_THAT(filtered_graph.get_predecessors(filtered_vertices_1[0]), UnorderedElementsAre(filtered_vertices_0[0]));
}
TEST_F(ReachGraphTest, FilterByLonTrajectory) {
    auto lon_trajectory = std::unordered_map<int, double>{{0, 1.5}, {1, 2.5}, {2, 1.5}};
    auto filtered_graph = reach_graph.filter_by_lon_trajectory(lon_trajectory);

    EXPECT_EQ(filtered_graph.num_nodes(), 3);
    EXPECT_EQ(filtered_graph.get_initial_time_step(), 0);
    EXPECT_EQ(filtered_graph.get_final_time_step(), 2);

    auto filtered_vertices_0 = filtered_graph.get_vertices_at_step(0);
    auto filtered_vertices_1 = filtered_graph.get_vertices_at_step(1);
    auto filtered_vertices_2 = filtered_graph.get_vertices_at_step(2);

    ASSERT_EQ(filtered_vertices_0.size(), 1);
    EXPECT_EQ(filtered_graph[filtered_vertices_0[0]].second->get_set().position_rectangle(),
              base_set2.position_rectangle());

    ASSERT_EQ(filtered_vertices_1.size(), 1);
    EXPECT_EQ(filtered_graph[filtered_vertices_1[0]].second->get_set().position_rectangle(),
              base_set3.position_rectangle());

    ASSERT_EQ(filtered_vertices_2.size(), 1);
    EXPECT_EQ(filtered_graph[filtered_vertices_2[0]].second->get_set().position_rectangle(),
              base_set2.position_rectangle());

    EXPECT_EQ(filtered_graph.num_predecessors(filtered_vertices_2[0]), 1);
    EXPECT_THAT(filtered_graph.get_predecessors(filtered_vertices_2[0]), UnorderedElementsAre(filtered_vertices_1[0]));

    EXPECT_EQ(filtered_graph.num_predecessors(filtered_vertices_1[0]), 1);
    EXPECT_THAT(filtered_graph.get_predecessors(filtered_vertices_1[0]), UnorderedElementsAre(filtered_vertices_0[0]));
}
