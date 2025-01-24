#pragma once

#include "initializers/mock_initializer.hpp"
#include "layers/mock_layer.hpp"
#include "post_processors/mock_post_processor.hpp"

#include "cr_reach_flow/executors/otf_corridor_extractor.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"

#include <gtest/gtest.h>

class OtfCorridorExtractorTest : public testing::Test {
  protected:
    static constexpr int initial_time_step{1};
    static constexpr int final_time_step{initial_time_step + 1};

    void initialize_extractor();

    // Group of connected base sets (if 11 is left out, the remaining base set are not connected)
    const reach_flow::sets::BaseSet base_set11{{0, 0, 1, 1}, {0, 0, 1, 1}};
    const reach_flow::sets::BaseSet base_set12{{1, 1, 1.9, 1.9}, {0.75, 0.75, 2, 2}};
    const reach_flow::sets::BaseSet base_set13{{1, 1, 2, 2}, {-1, -1, 0.25, 0.25}};

    // Disconnected base sets
    const reach_flow::sets::BaseSet base_set2{{-3, 0, -1, 1}, {2, 2, 3, 3}};
    const reach_flow::sets::BaseSet base_set3{{3, 2, 4, 3}, {4, 4, 5, 5}};

    std::shared_ptr<testing::NiceMock<MockInitializer<reach_flow::nodes::DynamicReachNode>>> initializer =
        std::make_shared<testing::NiceMock<MockInitializer<reach_flow::nodes::DynamicReachNode>>>();

    std::shared_ptr<testing::NiceMock<MockLayer<reach_flow::nodes::DynamicReachNode>>> processing_layer =
        std::make_shared<testing::NiceMock<MockLayer<reach_flow::nodes::DynamicReachNode>>>();

    std::shared_ptr<MockPostProcessor<reach_flow::nodes::DynamicReachNode>> post_processor =
        std::make_shared<MockPostProcessor<reach_flow::nodes::DynamicReachNode>>();

    reach_flow::executors::OtfCorridorExtractor<reach_flow::nodes::DynamicReachNode> extractor{
        initial_time_step, final_time_step, initializer, processing_layer, post_processor};
};
