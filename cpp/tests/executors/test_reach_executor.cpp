#include "test_reach_executor.hpp"

#include <gmock/gmock.h>

using reach_flow::nodes::DynamicReachNode;
using testing::InSequence;
using testing::Return;
using testing::SizeIs;
using testing::UnorderedPointwise;

void ReachExecutorTest::initialize_executor() {
    ON_CALL(*processing_layer, process_all(testing::_, testing::_, true))
        .WillByDefault(
            Return(std::vector<DynamicReachNode>{DynamicReachNode{std::nullopt, std::unordered_set<size_t>{}},
                                                 DynamicReachNode{std::nullopt, std::unordered_set<size_t>{}}}));
    reach_executor.initialize(State{initial_time_step, 0, 0, 0, 0, 0});
}

MATCHER_P(CheckStateTimeStep, state1, "") {
    auto state2 = arg;
    return state1.getTimeStep() == state2.getTimeStep();
}

MATCHER(Parents, "") {
    auto node = std::get<0>(arg);
    auto parents = std::get<1>(arg);
    return node.get_parent_ids() == parents;
}

TEST_F(ReachExecutorTest, Initialize) {
    const State initial_state{initial_time_step, 0, 0, 0, 0, 0};

    InSequence seq;
    EXPECT_CALL(*initializer, initialize(CheckStateTimeStep(initial_state)))
        .WillOnce(Return(std::vector<DynamicReachNode>{DynamicReachNode{}}));
    EXPECT_CALL(*processing_layer, process_all(initial_time_step, SizeIs(1), true))
        .WillOnce(Return(std::vector<DynamicReachNode>{DynamicReachNode{}, DynamicReachNode{}}));

    reach_executor.initialize(initial_state);
    EXPECT_EQ(reach_executor.get_reach_graph().get_nodes_at_step(initial_time_step).size(), 2);
}

TEST_F(ReachExecutorTest, ComputeThrows) {
    // Uninitialized executor throws on compute
    EXPECT_THROW(reach_executor.compute(initial_time_step), std::logic_error);

    // Executor is initialized, but time step is not the same
    initialize_executor();
    EXPECT_THROW(reach_executor.compute(initial_time_step + 2), std::logic_error);
}

TEST_F(ReachExecutorTest, ComputeSingle) {
    initialize_executor();

    EXPECT_CALL(
        *processing_layer,
        process_all(initial_time_step + 1, UnorderedPointwise(Parents(), {std::unordered_set<size_t>{0}, {1}}), false))
        .WillOnce(
            Return(std::vector<DynamicReachNode>{DynamicReachNode{std::nullopt, std::unordered_set<size_t>{0, 1}}}));

    reach_executor.compute(initial_time_step + 1);
    EXPECT_EQ(reach_executor.get_reach_graph().get_nodes_at_step(initial_time_step + 1).size(), 1);
}

TEST_F(ReachExecutorTest, ComputeMulti) {
    initialize_executor();

    InSequence seq;
    EXPECT_CALL(
        *processing_layer,
        process_all(initial_time_step + 1, UnorderedPointwise(Parents(), {std::unordered_set<size_t>{0}, {1}}), false))
        .WillOnce(
            Return(std::vector<DynamicReachNode>{DynamicReachNode{std::nullopt, std::unordered_set<size_t>{0, 1}}}));
    EXPECT_CALL(*processing_layer, process_all(initial_time_step + 2,
                                               UnorderedPointwise(Parents(), {std::unordered_set<size_t>{0}}), false))
        .WillOnce(Return(std::vector<DynamicReachNode>{DynamicReachNode{std::nullopt, std::unordered_set<size_t>{0}},
                                                       DynamicReachNode{std::nullopt, std::unordered_set<size_t>{0}}}));
    EXPECT_CALL(
        *processing_layer,
        process_all(initial_time_step + 3, UnorderedPointwise(Parents(), {std::unordered_set<size_t>{0}, {1}}), false))
        .WillOnce(Return(std::vector<DynamicReachNode>{DynamicReachNode{std::nullopt, std::unordered_set<size_t>{0}},
                                                       DynamicReachNode{std::nullopt, std::unordered_set<size_t>{0, 1}},
                                                       DynamicReachNode{std::nullopt, std::unordered_set<size_t>{1}}}));

    reach_executor.compute(initial_time_step + 1, initial_time_step + 3);
    EXPECT_EQ(reach_executor.get_reach_graph().get_nodes_at_step(initial_time_step + 1).size(), 1);
    EXPECT_EQ(reach_executor.get_reach_graph().get_nodes_at_step(initial_time_step + 2).size(), 2);
    EXPECT_EQ(reach_executor.get_reach_graph().get_nodes_at_step(initial_time_step + 3).size(), 3);
}

TEST_F(ReachExecutorTest, GetPostProcessedReachGraph) {
    initialize_executor();

    EXPECT_CALL(*post_processor, process(testing::_));
    auto reach_graph = reach_executor.get_post_processed_reach_graph();
    EXPECT_EQ(reach_graph.num_nodes(), 2);
}
