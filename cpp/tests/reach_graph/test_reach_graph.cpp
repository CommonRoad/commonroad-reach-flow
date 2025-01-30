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

TEST_F(ReachGraphTest, FromReachNodesThrows) {
    // Parents at initial time step must be empty
    EXPECT_THROW(ReachGraph<DynamicReachNode>::from_reach_nodes(
                     {{0, {std::make_shared<DynamicReachNode>(base_set1, std::unordered_set<size_t>{0})}}}),
                 std::invalid_argument);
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
