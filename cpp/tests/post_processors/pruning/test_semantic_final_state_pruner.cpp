#include "test_semantic_final_state_pruner.hpp"

using namespace reach_flow::post_processors;

using reach_flow::model_checking::StateSet;
using reach_flow::nodes::DynamicReachNode;
using reach_flow::reach_graph::ReachGraph;

// TEST_F(SemanticFinalStatePrunerTest, Process) {
//     auto reach_graph = ReachGraph<DynamicReachNode>{{
//         {0,
//          {std::make_shared<DynamicReachNode>(std::nullopt, std::unordered_set<size_t>{}),
//           std::make_shared<DynamicReachNode>(std::nullopt, std::unordered_set<size_t>{})}},
//         {1,
//          {std::make_shared<DynamicReachNode>(base_set, std::unordered_set<size_t>{0}, std::nullopt, StateSet{{1},
//          {2}}),
//           std::make_shared<DynamicReachNode>(std::nullopt, std::unordered_set<size_t>{1}, std::nullopt,
//                                              StateSet{automaton->initial_state()})}},
//     }};
//     ASSERT_TRUE(automaton->is_accepting_state({1}));

//     semantic_final_state_pruner.process(reach_graph);

//     // Note that the pruner only affects the final time step
//     EXPECT_EQ(reach_graph.get_vertices_at_step(0).size(), 2);

//     auto vertices_1 = reach_graph.get_vertices_at_step(1);
//     ASSERT_EQ(vertices_1.size(), 1);
//     EXPECT_EQ(reach_graph[vertices_1[0]].second->get_set().position_rectangle(), base_set.position_rectangle());
// }
