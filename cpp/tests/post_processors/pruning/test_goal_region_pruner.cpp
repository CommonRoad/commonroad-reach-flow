#include "test_goal_region_pruner.hpp"

using namespace reach_flow::post_processors;

using reach_flow::graphs::ReachGraph;
using reach_flow::model_checking::StateSet;
using reach_flow::nodes::DynamicReachNode;

TEST_F(GoalRegionPrunerTest, Process) {
    auto reach_graph = ReachGraph<DynamicReachNode>::from_reach_nodes({
        {0,
         {std::make_shared<DynamicReachNode>(base_set_goal, std::unordered_set<size_t>{}),
          std::make_shared<DynamicReachNode>(base_set_not_goal, std::unordered_set<size_t>{})}},
        {1,
         {std::make_shared<DynamicReachNode>(base_set_goal, std::unordered_set<size_t>{0, 1}),
          std::make_shared<DynamicReachNode>(base_set_not_goal, std::unordered_set<size_t>{0, 1})}},
    });

    goal_region_pruner.process(reach_graph);

    // Note that the pruner only affects the final time step
    EXPECT_EQ(reach_graph.get_vertices_at_step(0).size(), 2);

    const auto vertices_1 = reach_graph.get_vertices_at_step(1);
    ASSERT_EQ(vertices_1.size(), 1);
    EXPECT_EQ(reach_graph[vertices_1[0]].second->get_set().position_rectangle(), base_set_goal.position_rectangle());
}
