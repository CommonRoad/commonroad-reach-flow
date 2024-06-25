#include "test_otf_corridor_extractor.hpp"

#include <gmock/gmock.h>

using reach_flow::nodes::DynamicReachNode;
using testing::InSequence;
using testing::Return;
using testing::UnorderedPointwise;

void OtfCorridorExtractorTest::initialize_extractor() {
    ON_CALL(*processing_layer, process_all(testing::_, testing::_, true))
        .WillByDefault(
            Return(std::vector<DynamicReachNode>{DynamicReachNode{base_set11, std::unordered_set<size_t>{}},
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

TEST_F(OtfCorridorExtractorTest, ComputeThrows) {
    // Uninitialized executor throws on compute
    EXPECT_THROW(extractor.compute(initial_time_step), std::logic_error);

    // Executor is initialized, but time step is not the same
    initialize_extractor();
    EXPECT_THROW(extractor.compute(initial_time_step + 2), std::logic_error);
}

TEST_F(OtfCorridorExtractorTest, ComputeSingle) {
    initialize_extractor();

    // First call to compute processes the largest connected component consisting of 3 base sets
    InSequence seq;
    EXPECT_CALL(*processing_layer,
                process_all(initial_time_step + 1,
                            UnorderedPointwise(PositionRectangle(), {base_set11, base_set12, base_set13}), false))
        .WillOnce(Return(std::vector<DynamicReachNode>{DynamicReachNode{std::nullopt, std::unordered_set<size_t>{0}}}));
    extractor.compute(initial_time_step + 1);
    EXPECT_EQ(extractor.get_reach_graph().get_nodes_at_step(initial_time_step + 1).size(), 1);

    // Second call processes the second-largest component and adds the resulting nodes
    EXPECT_CALL(*processing_layer,
                process_all(initial_time_step + 1, UnorderedPointwise(PositionRectangle(), {base_set2}), false))
        .WillOnce(Return(std::vector<DynamicReachNode>{DynamicReachNode{std::nullopt, std::unordered_set<size_t>{0}}}));
    extractor.compute(initial_time_step + 1);
    EXPECT_EQ(extractor.get_reach_graph().get_nodes_at_step(initial_time_step + 1).size(), 2);
}

TEST_F(OtfCorridorExtractorTest, ComputeMulti) {
    initialize_extractor();

    InSequence seq;
    EXPECT_CALL(*processing_layer,
                process_all(initial_time_step + 1,
                            UnorderedPointwise(PositionRectangle(), {base_set11, base_set12, base_set13}), false))
        .WillOnce(Return(std::vector<DynamicReachNode>{DynamicReachNode{base_set13, std::unordered_set<size_t>{0, 1}},
                                                       DynamicReachNode{base_set12, std::unordered_set<size_t>{2}}}));
    EXPECT_CALL(*processing_layer,
                process_all(initial_time_step + 2, UnorderedPointwise(PositionRectangle(), {base_set13}), false))
        .WillOnce(Return(std::vector<DynamicReachNode>{DynamicReachNode{std::nullopt, std::unordered_set<size_t>{0}}}));

    extractor.compute(initial_time_step + 1, initial_time_step + 2);
    EXPECT_EQ(extractor.get_reach_graph().get_nodes_at_step(initial_time_step + 1).size(), 2);
    EXPECT_EQ(extractor.get_reach_graph().get_nodes_at_step(initial_time_step + 2).size(), 1);

    // Second call will pick up computation with remaining nodes at step initial_time_step + 2
    EXPECT_CALL(*processing_layer,
                process_all(initial_time_step + 2, UnorderedPointwise(PositionRectangle(), {base_set12}), false))
        .WillOnce(Return(std::vector<DynamicReachNode>{DynamicReachNode{std::nullopt, std::unordered_set<size_t>{0}},
                                                       DynamicReachNode{std::nullopt, std::unordered_set<size_t>{0}}}));

    extractor.compute(initial_time_step + 1, initial_time_step + 2);
    EXPECT_EQ(extractor.get_reach_graph().get_nodes_at_step(initial_time_step + 1).size(), 2);
    EXPECT_EQ(extractor.get_reach_graph().get_nodes_at_step(initial_time_step + 2).size(), 3);
}

TEST_F(OtfCorridorExtractorTest, CreateReachGraph) {
    initialize_extractor();

    EXPECT_CALL(*post_processor, process(testing::_));
    auto reach_graph = extractor.get_post_processed_reach_graph();
    EXPECT_EQ(reach_graph.num_nodes(), 5);
}

TEST_F(OtfCorridorExtractorTest, ExtractCorridors) {
    initialize_extractor();

    EXPECT_CALL(*post_processor, process(testing::_));
    auto driving_corridors = extractor.extract_corridors();
    EXPECT_EQ(driving_corridors.size(), 3);
}
