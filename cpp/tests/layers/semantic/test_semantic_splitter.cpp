#include "test_semantic_splitter.hpp"

#include <gmock/gmock.h>

using reach_flow::nodes::SemanticReachNode;
using testing::UnorderedElementsAre;

SemanticSplitterTest::SemanticSplitterTest()
    : rule("G InFrontOf_V" + std::to_string(TestEnvironments::id_obstacle_one)),
      semantic_splitter_base(automaton, test_envs.world_one, test_envs.ccs_one),
      semantic_splitter(automaton, test_envs.world_one, test_envs.ccs_one), base_set1({0, 0, 50, 5}, {0, 0, 4, 1}),
      base_set2({10, 20, 60, 30}, {-3, 2, 6, 7}) {}

// TEST_F(SemanticSplitterTest, SplitBaseSet) {
//     auto split_base_sets =
//         semantic_splitter_base.split_base_set(TestEnvironments::time_step, base_set1, {automaton->initial_state()});

//     ASSERT_EQ(split_base_sets.size(), 1);
//     auto &[split_base_set, target_states] = split_base_sets[0];

//     // expect p_lon_min to be larger than originally
//     EXPECT_GT(split_base_set.p_lon_min(), base_set1.p_lon_min());
//     // other dimensions should be unchanged
//     EXPECT_EQ(split_base_set.p_lon_max(), base_set1.p_lon_max());
//     EXPECT_EQ(split_base_set.v_lon_min(), base_set1.v_lon_min());
//     EXPECT_EQ(split_base_set.v_lon_max(), base_set1.v_lon_max());
//     EXPECT_EQ(split_base_set.lat_polygon().bounding_box(), base_set1.lat_polygon().bounding_box());

//     // states should have transitioned to the only successor state of the initial state
//     EXPECT_THAT(target_states, UnorderedElementsAre(reach_flow::model_checking::State{1}));
// }

// TEST_F(SemanticSplitterTest, SplitBaseSetEmptyStates) {
//     auto split_base_sets = semantic_splitter_base.split_base_set(TestEnvironments::time_step, base_set1, {});

//     EXPECT_TRUE(split_base_sets.empty());
// }

// TEST_F(SemanticSplitterTest, Process) {
//     auto node1 = SemanticReachNode{base_set1, {3}, {}, {automaton->initial_state()}};
//     auto split_nodes = semantic_splitter.process(TestEnvironments::time_step, node1, false);

//     ASSERT_EQ(split_nodes.size(), 1);
//     auto &split_node = split_nodes[0];

//     // expect p_lon_min to be larger than originally
//     EXPECT_GT(split_node.get_set().p_lon_min(), base_set1.p_lon_min());

//     // parents did not change
//     EXPECT_THAT(split_node.get_parent_ids(), UnorderedElementsAre(3));

//     // states should have transitioned to the only successor state of the initial state
//     EXPECT_THAT(split_node.get_current_automaton_states(),
//     UnorderedElementsAre(reach_flow::model_checking::State{1}));
// }

// TEST_F(SemanticSplitterTest, Initialize) {
//     auto node1 = SemanticReachNode{base_set1, {3}, {}, {}};
//     auto split_nodes = semantic_splitter.process(TestEnvironments::time_step, node1, true);

//     ASSERT_EQ(split_nodes.size(), 1);
//     auto &split_node = split_nodes[0];

//     // expect p_lon_min to be larger than originally
//     EXPECT_GT(split_node.get_set().p_lon_min(), base_set1.p_lon_min());

//     // parents did not change
//     EXPECT_THAT(split_node.get_parent_ids(), UnorderedElementsAre(3));

//     // states should have transitioned to the only successor state of the initial state
//     EXPECT_THAT(split_node.get_current_automaton_states(),
//     UnorderedElementsAre(reach_flow::model_checking::State{1}));
// }

// TEST_F(SemanticSplitterTest, ProcessAll) {
//     auto node1 = SemanticReachNode{base_set1, {3}, {}, {automaton->initial_state()}};
//     auto node2 = SemanticReachNode{base_set2, {4}, {}, {automaton->initial_state()}};
//     auto nodes = std::vector{node1, node2};
//     auto split_nodes = semantic_splitter.process_all(TestEnvironments::time_step, nodes, false);

//     ASSERT_EQ(split_nodes.size(), 2);

//     // expect p_lon_min to be larger than originally
//     EXPECT_GT(split_nodes[0].get_set().p_lon_min(), base_set1.p_lon_min());
//     EXPECT_GT(split_nodes[1].get_set().p_lon_min(), base_set2.p_lon_min());

//     // parents did not change
//     EXPECT_THAT(split_nodes[0].get_parent_ids(), UnorderedElementsAre(3));
//     EXPECT_THAT(split_nodes[1].get_parent_ids(), UnorderedElementsAre(4));

//     // states should have transitioned to the only successor state of the initial state
//     EXPECT_THAT(split_nodes[0].get_current_automaton_states(),
//                 UnorderedElementsAre(reach_flow::model_checking::State{1}));
//     EXPECT_THAT(split_nodes[1].get_current_automaton_states(),
//                 UnorderedElementsAre(reach_flow::model_checking::State{1}));
// }

// TEST_F(SemanticSplitterTest, InitializeAll) {
//     auto node1 = SemanticReachNode{base_set1, {3}, {}, {}};
//     auto node2 = SemanticReachNode{base_set2, {4}, {}, {}};
//     auto nodes = std::vector{node1, node2};
//     auto split_nodes = semantic_splitter.process_all(TestEnvironments::time_step, nodes, true);

//     ASSERT_EQ(split_nodes.size(), 2);

//     // expect p_lon_min to be larger than originally
//     EXPECT_GT(split_nodes[0].get_set().p_lon_min(), base_set1.p_lon_min());
//     EXPECT_GT(split_nodes[1].get_set().p_lon_min(), base_set2.p_lon_min());

//     // parents did not change
//     EXPECT_THAT(split_nodes[0].get_parent_ids(), UnorderedElementsAre(3));
//     EXPECT_THAT(split_nodes[1].get_parent_ids(), UnorderedElementsAre(4));

//     // states should have transitioned to the only successor state of the initial state
//     EXPECT_THAT(split_nodes[0].get_current_automaton_states(),
//                 UnorderedElementsAre(reach_flow::model_checking::State{1}));
//     EXPECT_THAT(split_nodes[1].get_current_automaton_states(),
//                 UnorderedElementsAre(reach_flow::model_checking::State{1}));
// }
