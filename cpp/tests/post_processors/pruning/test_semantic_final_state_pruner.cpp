#include "test_semantic_final_state_pruner.hpp"

using namespace reach_flow::post_processors;

using reach_flow::graphs::ReachGraph;
using reach_flow::model_checking::AutStateSet;
using reach_flow::nodes::DynamicReachNode;

void SemanticFinalStatePrunerTest::SetUp() {
    ASSERT_TRUE(automaton->is_accepting_state(accepting_state));
    ASSERT_FALSE(automaton->is_accepting_state(non_accepting_state));
}

TEST_F(SemanticFinalStatePrunerTest, Process) {
    auto reach_graph = ReachGraph<DynamicReachNode>::from_reach_nodes({
        {0,
         {std::make_shared<DynamicReachNode>(std::nullopt, std::unordered_set<size_t>{}),
          std::make_shared<DynamicReachNode>(std::nullopt, std::unordered_set<size_t>{})}},
        {1,
         {std::make_shared<DynamicReachNode>(base_set, std::unordered_set<size_t>{0}, std::nullopt,
                                             AutStateSet{accepting_state, non_accepting_state}),
          std::make_shared<DynamicReachNode>(std::nullopt, std::unordered_set<size_t>{1}, std::nullopt,
                                             AutStateSet{non_accepting_state})}},
    });
    semantic_final_state_pruner.process(reach_graph);

    // Note that the pruner only affects the final time step
    EXPECT_EQ(reach_graph.get_vertices_at_step(0).size(), 2);

    auto vertices_1 = reach_graph.get_vertices_at_step(1);
    ASSERT_EQ(vertices_1.size(), 1);
    EXPECT_EQ(reach_graph[vertices_1[0]].data->get_set().position_rectangle(), base_set.position_rectangle());
}
