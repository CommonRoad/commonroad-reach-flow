#include "test_timed_graph.hpp"

#include <gmock/gmock.h>

using namespace reach_flow::graphs;

using reach_flow::nodes::DynamicReachNode;
using testing::UnorderedElementsAre;

TimedGraphTest::TimedGraphTest() {
    {
        auto &graph = timed_graph;

        // Nodes
        const auto vertex_00 = graph.add_node(0, DynamicReachNode{base_set1});
        const auto vertex_01 = graph.add_node(0, DynamicReachNode{base_set2});
        const auto vertex_10 = graph.add_node(1, DynamicReachNode{base_set1});
        const auto vertex_11 = graph.add_node(1, DynamicReachNode{base_set3});
        const auto vertex_20 = graph.add_node(2, DynamicReachNode{base_set2});
        const auto vertex_21 = graph.add_node(2, DynamicReachNode{base_set3});

        // Edges
        graph.add_edge(vertex_00, vertex_10);
        graph.add_edge(vertex_01, vertex_11);
        graph.add_edge(vertex_10, vertex_20);
        graph.add_edge(vertex_11, vertex_20);
        graph.add_edge(vertex_11, vertex_21);
    }
    {
        auto &graph = timed_graph_paths;

        // Nodes
        src_0 = graph.add_node(0, 0);
        src_1 = graph.add_node(0, 1);
        const auto vertex_10 = graph.add_node(1, 1);
        const auto vertex_11 = graph.add_node(1, 2);
        const auto vertex_20 = graph.add_node(2, 5);
        const auto vertex_21 = graph.add_node(2, 3);
        dst_0 = graph.add_node(3, 3);
        dst_1 = graph.add_node(3, 7);

        // Edges
        graph.add_edge(src_0, vertex_10);
        graph.add_edge(src_0, vertex_11);
        graph.add_edge(src_1, vertex_10);
        graph.add_edge(src_1, vertex_11);
        graph.add_edge(vertex_10, vertex_20);
        graph.add_edge(vertex_10, vertex_21);
        graph.add_edge(vertex_11, vertex_20);
        graph.add_edge(vertex_11, vertex_21);
        graph.add_edge(vertex_20, dst_0);
        graph.add_edge(vertex_21, dst_1);
    }
}

TEST_F(TimedGraphTest, InitialTimeStep) { EXPECT_EQ(timed_graph.get_initial_time_step(), 0); }

TEST_F(TimedGraphTest, FinalTimeStep) { EXPECT_EQ(timed_graph.get_final_time_step(), 2); }

TEST_F(TimedGraphTest, VertexAccess) {
    const auto vertices_0 = timed_graph.get_vertices_at_step(0);
    ASSERT_FALSE(vertices_0.empty());
    const auto vertex = vertices_0[0];

    {
        const auto &[time_step, node] = timed_graph[vertex];
        EXPECT_EQ(time_step, 0);
        EXPECT_EQ(node.get_set().position_rectangle(), base_set1.position_rectangle());
    }

    {
        const auto &[time_step, node] = timed_graph.get_timed_node(vertex);
        EXPECT_EQ(time_step, 0);
        EXPECT_EQ(node.get_set().position_rectangle(), base_set1.position_rectangle());
    }

    timed_graph[vertex].first = 1;
    EXPECT_EQ(timed_graph[vertex].first, 1);
    EXPECT_EQ(timed_graph[vertex].second.get_set().position_rectangle(), base_set1.position_rectangle());
}

TEST_F(TimedGraphTest, Vertices) {
    const auto vertices = timed_graph.get_vertices();
    ASSERT_EQ(vertices.size(), 6);
    EXPECT_EQ(timed_graph.num_nodes(), 6);
    timed_graph.remove_vertex(vertices[0]);
    auto vertices_after = timed_graph.get_vertices();
    EXPECT_EQ(vertices_after.size(), 5);
    EXPECT_EQ(timed_graph.num_nodes(), 5);
}

TEST_F(TimedGraphTest, VerticesAtStep) {
    const auto vertices_0 = timed_graph.get_vertices_at_step(0);
    ASSERT_EQ(vertices_0.size(), 2);
    EXPECT_EQ(timed_graph[vertices_0[0]].first, 0);
    EXPECT_EQ(timed_graph[vertices_0[1]].first, 0);
    EXPECT_EQ(timed_graph[vertices_0[0]].second.get_set().position_rectangle(), base_set1.position_rectangle());
    EXPECT_EQ(timed_graph[vertices_0[1]].second.get_set().position_rectangle(), base_set2.position_rectangle());
}

TEST_F(TimedGraphTest, NodesAtStep) {
    const auto nodes_0 = timed_graph.get_nodes_at_step(0);
    ASSERT_EQ(nodes_0.size(), 2);
    EXPECT_EQ(nodes_0[0].get_set().position_rectangle(), base_set1.position_rectangle());
    EXPECT_EQ(nodes_0[1].get_set().position_rectangle(), base_set2.position_rectangle());
}

TEST_F(TimedGraphTest, Successors) {
    const auto vertices_0 = timed_graph.get_vertices_at_step(0);
    const auto vertices_1 = timed_graph.get_vertices_at_step(1);
    const auto vertices_2 = timed_graph.get_vertices_at_step(2);

    EXPECT_EQ(timed_graph.num_successors(vertices_0[0]), 1);
    EXPECT_THAT(timed_graph.get_successors(vertices_0[0]), UnorderedElementsAre(vertices_1[0]));

    EXPECT_EQ(timed_graph.num_successors(vertices_0[1]), 1);
    EXPECT_THAT(timed_graph.get_successors(vertices_0[1]), UnorderedElementsAre(vertices_1[1]));

    EXPECT_EQ(timed_graph.num_successors(vertices_1[0]), 1);
    EXPECT_THAT(timed_graph.get_successors(vertices_1[0]), UnorderedElementsAre(vertices_2[0]));

    EXPECT_EQ(timed_graph.num_successors(vertices_1[1]), 2);
    EXPECT_THAT(timed_graph.get_successors(vertices_1[1]), UnorderedElementsAre(vertices_2[0], vertices_2[1]));

    EXPECT_EQ(timed_graph.num_successors(vertices_2[0]), 0);
    EXPECT_TRUE(timed_graph.get_successors(vertices_2[0]).empty());

    EXPECT_EQ(timed_graph.num_successors(vertices_2[1]), 0);
    EXPECT_TRUE(timed_graph.get_successors(vertices_2[1]).empty());
}

TEST_F(TimedGraphTest, Predecessors) {
    const auto vertices_0 = timed_graph.get_vertices_at_step(0);
    const auto vertices_1 = timed_graph.get_vertices_at_step(1);
    const auto vertices_2 = timed_graph.get_vertices_at_step(2);

    EXPECT_EQ(timed_graph.num_predecessors(vertices_0[0]), 0);
    EXPECT_TRUE(timed_graph.get_predecessors(vertices_0[0]).empty());

    EXPECT_EQ(timed_graph.num_predecessors(vertices_0[1]), 0);
    EXPECT_TRUE(timed_graph.get_predecessors(vertices_0[1]).empty());

    EXPECT_EQ(timed_graph.num_predecessors(vertices_1[0]), 1);
    EXPECT_THAT(timed_graph.get_predecessors(vertices_1[0]), UnorderedElementsAre(vertices_0[0]));

    EXPECT_EQ(timed_graph.num_predecessors(vertices_1[1]), 1);
    EXPECT_THAT(timed_graph.get_predecessors(vertices_1[1]), UnorderedElementsAre(vertices_0[1]));

    EXPECT_EQ(timed_graph.num_predecessors(vertices_2[0]), 2);
    EXPECT_THAT(timed_graph.get_predecessors(vertices_2[0]), UnorderedElementsAre(vertices_1[0], vertices_1[1]));

    EXPECT_EQ(timed_graph.num_predecessors(vertices_2[1]), 1);
    EXPECT_THAT(timed_graph.get_predecessors(vertices_2[1]), UnorderedElementsAre(vertices_1[1]));
}

TEST_F(TimedGraphTest, AddNodes) {
    const auto vertices = timed_graph.add_nodes(3, {DynamicReachNode{base_set1}});
    ASSERT_EQ(vertices.size(), 1);
    const auto &[time_step, node] = timed_graph[vertices[0]];
    EXPECT_EQ(time_step, 3);
    EXPECT_EQ(node.get_set().position_rectangle(), base_set1.position_rectangle());
    EXPECT_EQ(timed_graph.get_initial_time_step(), 0);
    EXPECT_EQ(timed_graph.get_final_time_step(), 3);
}

TEST_F(TimedGraphTest, AddNodesEmpty) {
    // Initial and final time step are also updated for empty vectors
    const auto vertices = timed_graph.add_nodes(3, {});
    EXPECT_TRUE(vertices.empty());
    EXPECT_EQ(timed_graph.get_initial_time_step(), 0);
    EXPECT_EQ(timed_graph.get_final_time_step(), 3);
}

TEST_F(TimedGraphTest, AddEdge) {
    const auto src = timed_graph.get_vertices_at_step(0)[0];
    const auto dst = timed_graph.get_vertices_at_step(1)[1];
    timed_graph.add_edge(src, dst);
    EXPECT_EQ(timed_graph.num_successors(src), 2);
    EXPECT_EQ(timed_graph.num_predecessors(dst), 2);
}

TEST_F(TimedGraphTest, RemoveVertex) {
    const auto vertex = timed_graph.get_vertices_at_step(0)[0];
    timed_graph.remove_vertex(vertex);
    const auto vertices_0_after = timed_graph.get_vertices_at_step(0);
    ASSERT_EQ(vertices_0_after.size(), 1);
    EXPECT_EQ(timed_graph[vertices_0_after[0]].second.get_set().position_rectangle(), base_set2.position_rectangle());
    EXPECT_EQ(timed_graph.num_predecessors(timed_graph.get_vertices_at_step(1)[0]), 0);
}

TEST_F(TimedGraphTest, FilterByVertices) {
    const auto vertices_0 = timed_graph.get_vertices_at_step(0);
    const auto vertices_1 = timed_graph.get_vertices_at_step(1);
    const auto vertices_2 = timed_graph.get_vertices_at_step(2);

    const auto vertices_to_keep = std::unordered_set{vertices_0[1], vertices_1[1], vertices_2[0]};
    const auto filtered_graph = timed_graph.filter_by_vertices(vertices_to_keep);

    EXPECT_EQ(filtered_graph.num_nodes(), 3);
    EXPECT_EQ(filtered_graph.get_initial_time_step(), 0);
    EXPECT_EQ(filtered_graph.get_final_time_step(), 2);

    const auto filtered_vertices_0 = filtered_graph.get_vertices_at_step(0);
    const auto filtered_vertices_1 = filtered_graph.get_vertices_at_step(1);
    const auto filtered_vertices_2 = filtered_graph.get_vertices_at_step(2);

    ASSERT_EQ(filtered_vertices_0.size(), 1);
    EXPECT_EQ(filtered_graph[filtered_vertices_0[0]].second.get_set().position_rectangle(),
              base_set2.position_rectangle());

    ASSERT_EQ(filtered_vertices_1.size(), 1);
    EXPECT_EQ(filtered_graph[filtered_vertices_1[0]].second.get_set().position_rectangle(),
              base_set3.position_rectangle());

    ASSERT_EQ(filtered_vertices_2.size(), 1);
    EXPECT_EQ(filtered_graph[filtered_vertices_2[0]].second.get_set().position_rectangle(),
              base_set2.position_rectangle());

    EXPECT_EQ(filtered_graph.num_predecessors(filtered_vertices_2[0]), 1);
    EXPECT_THAT(filtered_graph.get_predecessors(filtered_vertices_2[0]), UnorderedElementsAre(filtered_vertices_1[0]));

    EXPECT_EQ(filtered_graph.num_predecessors(filtered_vertices_1[0]), 1);
    EXPECT_THAT(filtered_graph.get_predecessors(filtered_vertices_1[0]), UnorderedElementsAre(filtered_vertices_0[0]));
}

TEST_F(TimedGraphTest, ShortestPathCost) {
    constexpr double tolerance = 10e-6;

    int cost_uses = 0;
    auto vertex_cost = [this, &cost_uses](const auto &vertex) {
        cost_uses += 1;
        return static_cast<double>(timed_graph_paths[vertex].second);
    };

    const auto cost_to_dst_1 = timed_graph_paths.shortest_path_cost(
        {src_1}, [this](const auto &vertex) { return vertex == dst_1; }, vertex_cost);
    EXPECT_NEAR(cost_to_dst_1, 12, tolerance);
    EXPECT_LE(cost_uses, timed_graph_paths.num_nodes());

    cost_uses = 0;
    const auto cost_to_dst = timed_graph_paths.shortest_path_cost(
        {src_1}, [this](const auto &vertex) { return vertex == dst_1 || vertex == dst_0; }, vertex_cost);
    EXPECT_NEAR(cost_to_dst, 10, tolerance);
    EXPECT_LE(cost_uses, timed_graph_paths.num_nodes());

    cost_uses = 0;
    const auto cost_to_dst_1_all = timed_graph_paths.shortest_path_cost(
        {src_0, src_1}, [this](const auto &vertex) { return vertex == dst_1; }, vertex_cost);
    EXPECT_NEAR(cost_to_dst_1_all, 11, tolerance);
    EXPECT_LE(cost_uses, timed_graph_paths.num_nodes());

    cost_uses = 0;
    const auto cost_to_dst_all = timed_graph_paths.shortest_path_cost(
        {src_0, src_1}, [this](const auto &vertex) { return vertex == dst_1 || vertex == dst_0; }, vertex_cost);
    EXPECT_NEAR(cost_to_dst_all, 9, tolerance);
    EXPECT_LE(cost_uses, timed_graph_paths.num_nodes());
}
