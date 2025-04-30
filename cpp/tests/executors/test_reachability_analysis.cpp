#include "test_reachability_analysis.hpp"

#include <gmock/gmock.h>

using reach_flow::executors::ReachNodeTracker;
using reach_flow::executors::StepResult;
using reach_flow::nodes::DynamicReachNode;
using testing::InSequence;
using testing::Return;
using testing::UnorderedPointwise;

ReachabilityAnalysisTest::ReachabilityAnalysisTest() {
    initialize_extractor();
    set_mock_expectations();
}

void ReachabilityAnalysisTest::initialize_extractor() {
    InSequence seq;
    EXPECT_CALL(*processing_layer, process_all(testing::_, testing::_, true))
        .WillOnce(Return(std::vector{
            DynamicReachNode{base_sets.base_set11, std::unordered_set<size_t>{}},
            DynamicReachNode{base_sets.base_set12, std::unordered_set<size_t>{}},
            DynamicReachNode{base_sets.base_set13, std::unordered_set<size_t>{}},
            DynamicReachNode{base_sets.base_set2, std::unordered_set<size_t>{}},
            DynamicReachNode{base_sets.base_set3, std::unordered_set<size_t>{}},
        }));
    EXPECT_CALL(*frontier, add(initial_time_step, testing::SizeIs(5)));
    reachability_analysis.initialize(State{initial_time_step, 0, 0, 0, 0, 0});
}

MATCHER(PositionRectangle, "") {
    auto node = std::get<0>(arg);
    auto base_set = std::get<1>(arg);
    return node.get_set().position_rectangle() == base_set.position_rectangle();
}

void ReachabilityAnalysisTest::set_mock_expectations() const {
    InSequence seq;
    // First call to compute_next_step
    EXPECT_CALL(*frontier, pop_next_nodes(initial_time_step, final_time_step))
        .WillOnce(Return(
            std::pair{initial_time_step,
                      std::vector<ReachNodeTracker<DynamicReachNode>>{
                          {std::make_shared<DynamicReachNode>(base_sets.base_set11, std::unordered_set<size_t>{})},
                          {std::make_shared<DynamicReachNode>(base_sets.base_set12, std::unordered_set<size_t>{})},
                          {std::make_shared<DynamicReachNode>(base_sets.base_set13, std::unordered_set<size_t>{})},
                      }}));
    EXPECT_CALL(*processing_layer,
                process_all(initial_time_step + 1,
                            UnorderedPointwise(PositionRectangle(),
                                               {base_sets.base_set11, base_sets.base_set12, base_sets.base_set13}),
                            false))
        .WillOnce(Return(std::vector{DynamicReachNode{base_sets.base_set11, std::unordered_set<size_t>{0}}}));
    EXPECT_CALL(*frontier, add(initial_time_step + 1, testing::SizeIs(1))).WillOnce(Return());

    // Second call to compute_next_step
    EXPECT_CALL(*frontier, pop_next_nodes(initial_time_step, final_time_step))
        .WillOnce(Return(std::pair{initial_time_step + 1, std::vector<ReachNodeTracker<DynamicReachNode>>{
                                                              {std::make_shared<DynamicReachNode>(
                                                                  base_sets.base_set11, std::unordered_set<size_t>{0})},
                                                          }}));

    // Third call to compute_next_step
    EXPECT_CALL(*frontier, pop_next_nodes(initial_time_step, final_time_step))
        .WillOnce(Return(std::pair{initial_time_step, std::vector<ReachNodeTracker<DynamicReachNode>>{
                                                          {std::make_shared<DynamicReachNode>(
                                                              base_sets.base_set2, std::unordered_set<size_t>{})},
                                                      }}));
    EXPECT_CALL(*processing_layer, process_all(initial_time_step + 1,
                                               UnorderedPointwise(PositionRectangle(), {base_sets.base_set2}), false))
        .WillOnce(Return(std::vector{DynamicReachNode{base_sets.base_set2, std::unordered_set<size_t>{0}}}));
    EXPECT_CALL(*frontier, add(initial_time_step + 1, testing::SizeIs(1))).WillOnce(Return());

    // Fourth call to compute_next_step
    EXPECT_CALL(*frontier, pop_next_nodes(initial_time_step, final_time_step))
        .WillOnce(Return(std::pair{initial_time_step + 1, std::vector<ReachNodeTracker<DynamicReachNode>>{
                                                              {std::make_shared<DynamicReachNode>(
                                                                  base_sets.base_set2, std::unordered_set<size_t>{4})},
                                                          }}));
    // Fifth call to compute_next_step
    EXPECT_CALL(*frontier, pop_next_nodes(initial_time_step, final_time_step))
        .WillOnce(Return(std::pair{initial_time_step, std::vector<ReachNodeTracker<DynamicReachNode>>{
                                                          {std::make_shared<DynamicReachNode>(
                                                              base_sets.base_set3, std::unordered_set<size_t>{})},
                                                      }}));
    EXPECT_CALL(*processing_layer, process_all(initial_time_step + 1,
                                               UnorderedPointwise(PositionRectangle(), {base_sets.base_set3}), false))
        .WillOnce(Return(std::vector<DynamicReachNode>{}));
    EXPECT_CALL(*frontier, add(initial_time_step + 1, testing::SizeIs(0))).WillOnce(Return());

    // Sixth call to compute_next_step
    EXPECT_CALL(*frontier, pop_next_nodes(initial_time_step, final_time_step)).WillOnce(Return(std::nullopt));
    EXPECT_CALL(*processing_layer, process_all(testing::_, testing::_, false)).Times(0);
    EXPECT_CALL(*frontier, add(testing::_, testing::_)).Times(0);
}

TEST_F(ReachabilityAnalysisTest, ComputeNextStep) {
    // First call to compute_next_step processes the largest connected component consisting of 3 base sets
    // and adds it to the reach graph
    auto result = reachability_analysis.compute_next_step();
    EXPECT_EQ(result, StepResult::OK);
    EXPECT_EQ(reachability_analysis.get_reach_graph().get_nodes_at_step(initial_time_step).size(), 3);

    // Second call finds the newly added node as a goal
    result = reachability_analysis.compute_next_step();
    EXPECT_EQ(result, StepResult::GOAL_REACHED);
    EXPECT_EQ(reachability_analysis.get_reach_graph().get_nodes_at_step(initial_time_step + 1).size(), 1);

    // Third call processes the second-largest component of the initial step
    result = reachability_analysis.compute_next_step();
    EXPECT_EQ(result, StepResult::OK);
    EXPECT_EQ(reachability_analysis.get_reach_graph().get_nodes_at_step(initial_time_step).size(), 4);

    // Fourth call finds the newly added node as a goal
    result = reachability_analysis.compute_next_step();
    EXPECT_EQ(result, StepResult::GOAL_REACHED);
    EXPECT_EQ(reachability_analysis.get_reach_graph().get_nodes_at_step(initial_time_step + 1).size(), 2);

    // Fifth call processes the last component of the initial step
    result = reachability_analysis.compute_next_step();
    EXPECT_EQ(result, StepResult::OK);
    EXPECT_EQ(reachability_analysis.get_reach_graph().get_nodes_at_step(initial_time_step).size(), 5);

    // Sixth call finds no goal as the result is empty
    result = reachability_analysis.compute_next_step();
    EXPECT_EQ(result, StepResult::FRONTIER_EMPTY);
}

TEST_F(ReachabilityAnalysisTest, RunToNextGoal) {
    // First call to run_to_next_goal processes the largest connected component consisting of 3 base sets
    // and then finds the processing result as goal
    auto result = reachability_analysis.run_to_next_goal();
    EXPECT_TRUE(result);
    EXPECT_EQ(reachability_analysis.get_reach_graph().get_nodes_at_step(initial_time_step).size(), 3);
    EXPECT_EQ(reachability_analysis.get_reach_graph().get_nodes_at_step(initial_time_step + 1).size(), 1);

    // Second call processes the second-largest component of the initial step and finds the result as goal
    result = reachability_analysis.run_to_next_goal();
    EXPECT_TRUE(result);
    EXPECT_EQ(reachability_analysis.get_reach_graph().get_nodes_at_step(initial_time_step).size(), 4);
    EXPECT_EQ(reachability_analysis.get_reach_graph().get_nodes_at_step(initial_time_step + 1).size(), 2);

    // Third call processes the last base set and finds no goal as the result is empty
    result = reachability_analysis.run_to_next_goal();
    EXPECT_FALSE(result);
    EXPECT_EQ(reachability_analysis.get_reach_graph().get_nodes_at_step(initial_time_step).size(), 5);
    EXPECT_EQ(reachability_analysis.get_reach_graph().get_nodes_at_step(initial_time_step + 1).size(), 2);
}

TEST_F(ReachabilityAnalysisTest, CreateReachGraph) {
    EXPECT_CALL(*post_processor, process(testing::_)).Times(4);
    auto reach_graph = reachability_analysis.get_post_processed_reach_graph();
    // Unprocessed vertices are removed, so we expect 0 nodes here
    EXPECT_EQ(reach_graph.num_nodes(), 0);

    reachability_analysis.run_to_next_goal();
    reach_graph = reachability_analysis.get_post_processed_reach_graph();
    // First connected component is processed
    EXPECT_EQ(reach_graph.num_nodes(), 4);

    reachability_analysis.run_to_next_goal();
    reach_graph = reachability_analysis.get_post_processed_reach_graph();
    // Second connected component is processed
    EXPECT_EQ(reach_graph.num_nodes(), 6);

    reachability_analysis.run_to_next_goal();
    reach_graph = reachability_analysis.get_post_processed_reach_graph();
    // Third connected component is processed (but it has no successors)
    EXPECT_EQ(reach_graph.num_nodes(), 7);
}
