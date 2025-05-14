#pragma once

#include "driving_corridor/connected_base_sets.hpp"
#include "executors/frontiers/mock_frontier.hpp"
#include "initializers/mock_initializer.hpp"
#include "layers/mock_layer.hpp"
#include "post_processors/mock_post_processor.hpp"

#include "cr_reach_flow/executors/reachability_analysis.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"

#include <gtest/gtest.h>

class ReachabilityAnalysisTest : public testing::Test {
  protected:
    static constexpr int initial_time_step{1};
    static constexpr int final_time_step{initial_time_step + 1};

    ReachabilityAnalysisTest();

    void initialize_extractor();

    void set_mock_expectations() const;

    const ConnectedBaseSets base_sets;

    std::shared_ptr<MockFrontier<reach_flow::nodes::DynamicReachNode>> frontier =
        std::make_shared<MockFrontier<reach_flow::nodes::DynamicReachNode>>();

    std::shared_ptr<testing::NiceMock<MockInitializer<reach_flow::nodes::DynamicReachNode>>> initializer =
        std::make_shared<testing::NiceMock<MockInitializer<reach_flow::nodes::DynamicReachNode>>>();

    std::shared_ptr<testing::NiceMock<MockLayer<reach_flow::nodes::DynamicReachNode>>> processing_layer =
        std::make_shared<testing::NiceMock<MockLayer<reach_flow::nodes::DynamicReachNode>>>();

    std::shared_ptr<MockPostProcessor<reach_flow::nodes::DynamicReachNode>> post_processor =
        std::make_shared<MockPostProcessor<reach_flow::nodes::DynamicReachNode>>();

    reach_flow::executors::ReachabilityAnalysis<reach_flow::nodes::DynamicReachNode> reachability_analysis{
        initial_time_step, final_time_step, initializer, processing_layer, post_processor, frontier};
};
