#include "test_otf_corridor_extractor.hpp"

#include <gmock/gmock.h>

using reach_flow::executors::StepResult;
using reach_flow::nodes::DynamicReachNode;
using testing::InSequence;
using testing::Return;
using testing::UnorderedPointwise;

void OtfCorridorExtractorTest::initialize_extractor() {
    ON_CALL(*processing_layer, process_all(testing::_, testing::_, true))
        .WillByDefault(Return(std::vector{DynamicReachNode{base_set11, std::unordered_set<size_t>{}},
                                          DynamicReachNode{base_set12, std::unordered_set<size_t>{}},
                                          DynamicReachNode{base_set13, std::unordered_set<size_t>{}},
                                          DynamicReachNode{base_set2, std::unordered_set<size_t>{}},
                                          DynamicReachNode{base_set3, std::unordered_set<size_t>{}}}));
    extractor.initialize(State{initial_time_step, 0, 0, 0, 0, 0});
}

MATCHER(PositionRectangle, "") {
    auto node = std::get<0>(arg);
    auto base_set = std::get<1>(arg);
    return node.get_set().position_rectangle() == base_set.position_rectangle();
}

TEST_F(OtfCorridorExtractorTest, ComputeNextStep) {
    initialize_extractor();

    // First call to compute_next_step processes the largest connected component consisting of 3 base sets
    // and adds it to the reach graph
    InSequence seq;
    EXPECT_CALL(*processing_layer,
                process_all(initial_time_step + 1,
                            UnorderedPointwise(PositionRectangle(), {base_set11, base_set12, base_set13}), false))
        .WillOnce(Return(std::vector{DynamicReachNode{base_set11, std::unordered_set<size_t>{0}}}));
    auto result = extractor.compute_next_step();
    EXPECT_EQ(result, StepResult::OK);
    EXPECT_EQ(extractor.get_reach_graph().get_nodes_at_step(initial_time_step).size(), 3);

    // Second call finds the newly added node as a goal
    result = extractor.compute_next_step();
    EXPECT_EQ(result, StepResult::GOAL_REACHED);
    EXPECT_EQ(extractor.get_reach_graph().get_nodes_at_step(initial_time_step + 1).size(), 1);

    // Third call processes the second-largest component of the initial step
    EXPECT_CALL(*processing_layer,
                process_all(initial_time_step + 1, UnorderedPointwise(PositionRectangle(), {base_set2}), false))
        .WillOnce(Return(std::vector{DynamicReachNode{base_set2, std::unordered_set<size_t>{0}}}));
    result = extractor.compute_next_step();
    EXPECT_EQ(result, StepResult::OK);
    EXPECT_EQ(extractor.get_reach_graph().get_nodes_at_step(initial_time_step).size(), 4);

    // Fourth call finds the newly added node as a goal
    result = extractor.compute_next_step();
    EXPECT_EQ(result, StepResult::GOAL_REACHED);
    EXPECT_EQ(extractor.get_reach_graph().get_nodes_at_step(initial_time_step + 1).size(), 2);
}

TEST_F(OtfCorridorExtractorTest, ComputeNextCorridorMulti) {
    initialize_extractor();

    // First call to run_to_next_goal processes the largest connected component consisting of 3 base sets
    // and then finds the processing result as goal
    InSequence seq;
    EXPECT_CALL(*processing_layer,
                process_all(initial_time_step + 1,
                            UnorderedPointwise(PositionRectangle(), {base_set11, base_set12, base_set13}), false))
        .WillOnce(Return(std::vector{DynamicReachNode{base_set11, std::unordered_set<size_t>{0}}}));
    auto result = extractor.run_to_next_goal();
    EXPECT_TRUE(result);
    EXPECT_EQ(extractor.get_reach_graph().get_nodes_at_step(initial_time_step).size(), 3);
    EXPECT_EQ(extractor.get_reach_graph().get_nodes_at_step(initial_time_step + 1).size(), 1);

    // Second call processes the second-largest component of the initial step and finds the result as goal
    EXPECT_CALL(*processing_layer,
                process_all(initial_time_step + 1, UnorderedPointwise(PositionRectangle(), {base_set2}), false))
        .WillOnce(Return(std::vector{DynamicReachNode{base_set2, std::unordered_set<size_t>{0}}}));
    result = extractor.run_to_next_goal();
    EXPECT_TRUE(result);
    EXPECT_EQ(extractor.get_reach_graph().get_nodes_at_step(initial_time_step).size(), 4);
    EXPECT_EQ(extractor.get_reach_graph().get_nodes_at_step(initial_time_step + 1).size(), 2);

    // Third call processes the last base set and finds no goal as the result is empty
    EXPECT_CALL(*processing_layer,
                process_all(initial_time_step + 1, UnorderedPointwise(PositionRectangle(), {base_set3}), false))
        .WillOnce(Return(std::vector<DynamicReachNode>{}));
    result = extractor.run_to_next_goal();
    EXPECT_FALSE(result);
    EXPECT_EQ(extractor.get_reach_graph().get_nodes_at_step(initial_time_step).size(), 5);
    EXPECT_EQ(extractor.get_reach_graph().get_nodes_at_step(initial_time_step + 1).size(), 2);
}

TEST_F(OtfCorridorExtractorTest, CreateReachGraph) {
    initialize_extractor();
    ON_CALL(*processing_layer, process_all(testing::_, testing::_, false))
        .WillByDefault(Return(std::vector{DynamicReachNode{base_set11, std::unordered_set<size_t>{0}}}));
    ;

    EXPECT_CALL(*post_processor, process(testing::_)).Times(4);
    auto reach_graph = extractor.get_post_processed_reach_graph();
    // Unprocessed vertices are removed, so we expect 0 nodes here
    EXPECT_EQ(reach_graph.num_nodes(), 0);

    extractor.run_to_next_goal();
    reach_graph = extractor.get_post_processed_reach_graph();
    // First connected component is processed
    EXPECT_EQ(reach_graph.num_nodes(), 4);

    extractor.run_to_next_goal();
    reach_graph = extractor.get_post_processed_reach_graph();
    // Second connected component is processed
    EXPECT_EQ(reach_graph.num_nodes(), 6);

    extractor.run_to_next_goal();
    reach_graph = extractor.get_post_processed_reach_graph();
    // Third connected component is processed
    EXPECT_EQ(reach_graph.num_nodes(), 8);
}

TEST_F(OtfCorridorExtractorTest, ExtractCorridors) {
    initialize_extractor();
    EXPECT_CALL(*processing_layer, process_all(testing::_, testing::_, false))
        .WillOnce(Return(std::vector{DynamicReachNode{base_set11, std::unordered_set<size_t>{0}}}))
        .WillOnce(Return(std::vector{DynamicReachNode{base_set2, std::unordered_set<size_t>{0}}}))
        .WillOnce(Return(std::vector{DynamicReachNode{base_set3, std::unordered_set<size_t>{0}}}));

    EXPECT_CALL(*post_processor, process(testing::_)).Times(5);
    auto driving_corridors = extractor.extract_corridors();
    EXPECT_EQ(driving_corridors.size(), 0);

    // We can find three corridors by doing three iterations
    extractor.run_to_next_goal();
    driving_corridors = extractor.extract_corridors();
    EXPECT_EQ(driving_corridors.size(), 1);

    extractor.run_to_next_goal();
    driving_corridors = extractor.extract_corridors();
    EXPECT_EQ(driving_corridors.size(), 1);

    extractor.run_to_next_goal();
    driving_corridors = extractor.extract_corridors();
    EXPECT_EQ(driving_corridors.size(), 1);

    // No new corridors are found anymore
    extractor.run_to_next_goal();
    driving_corridors = extractor.extract_corridors();
    EXPECT_TRUE(driving_corridors.empty());
}
