#pragma once

#include "driving_corridor/cost_functions/mock_cost.hpp"
#include "executors/reach_node_trackers.hpp"

#include "cr_reach_flow/executors/frontiers/accumulating_best_first_frontier.hpp"

#include <gtest/gtest.h>

class AccumulatingBestFirstFrontierTest : public testing::Test {
  protected:
    static constexpr int time_step{1};

    AccumulatingBestFirstFrontierTest();

    const ReachNodeTrackers trackers;
    const ConnectedBaseSets base_sets;

    const std::shared_ptr<MockConnectedComponentCost<reach_flow::nodes::DynamicReachNode, int>> cost_function_int =
        std::make_shared<testing::NiceMock<MockConnectedComponentCost<reach_flow::nodes::DynamicReachNode, int>>>();

    const std::shared_ptr<MockConnectedComponentCost<reach_flow::nodes::DynamicReachNode, double>>
        cost_function_double = std::make_shared<
            testing::NiceMock<MockConnectedComponentCost<reach_flow::nodes::DynamicReachNode, double>>>();

    const std::shared_ptr<MockConnectedComponentCost<reach_flow::nodes::DynamicReachNode, double>> heuristic =
        std::make_shared<testing::NiceMock<MockConnectedComponentCost<reach_flow::nodes::DynamicReachNode, double>>>();

    reach_flow::executors::frontiers::AccumulatingBestFirstFrontier<reach_flow::nodes::DynamicReachNode>
        accumulating_best_first_frontier;

    reach_flow::executors::frontiers::AccumulatingBestFirstFrontier<reach_flow::nodes::DynamicReachNode>
        accumulating_best_first_frontier_with_heuristic;

    reach_flow::executors::frontiers::AccumulatingBestFirstFrontier<reach_flow::nodes::DynamicReachNode, int>
        accumulating_best_first_frontier_with_non_accumulating;
};
