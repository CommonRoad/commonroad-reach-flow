#pragma once

#include "initializers/mock_initializer.hpp"
#include "layers/mock_layer.hpp"
#include "post_processors/mock_post_processor.hpp"

#include "cr_reach_flow/executors/frontiers/best_first_frontier.hpp"
#include "cr_reach_flow/executors/frontiers/frontier.hpp"
#include "cr_reach_flow/executors/frontiers/frontier_factory.hpp"
#include "cr_reach_flow/executors/reachability_analysis.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"

#include <gtest/gtest.h>

class ReachabilityAnalysisTest : public testing::Test {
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

    static inline reach_flow::driving_corridor::utility_heuristic::UtilityFactory<reach_flow::nodes::DynamicReachNode>
        utility_factory{};

    std::shared_ptr<reach_flow::executors::frontiers::Frontier<reach_flow::nodes::DynamicReachNode>> frontier =
        reach_flow::executors::frontiers::FrontierFactory<reach_flow::nodes::DynamicReachNode>::
            make_speedy_search_frontier(utility_factory.make_sum_utility(utility_factory.make_area_utility()));

    std::shared_ptr<testing::NiceMock<MockInitializer<reach_flow::nodes::DynamicReachNode>>> initializer =
        std::make_shared<testing::NiceMock<MockInitializer<reach_flow::nodes::DynamicReachNode>>>();

    std::shared_ptr<testing::NiceMock<MockLayer<reach_flow::nodes::DynamicReachNode>>> processing_layer =
        std::make_shared<testing::NiceMock<MockLayer<reach_flow::nodes::DynamicReachNode>>>();

    std::shared_ptr<MockPostProcessor<reach_flow::nodes::DynamicReachNode>> post_processor =
        std::make_shared<MockPostProcessor<reach_flow::nodes::DynamicReachNode>>();

    reach_flow::executors::ReachabilityAnalysis<reach_flow::nodes::DynamicReachNode> extractor{
        initial_time_step, final_time_step, frontier, initializer, processing_layer, post_processor};
};
