#pragma once

#include "driving_corridor/cost_functions/mock_cost.hpp"
#include "executors/reach_node_trackers.hpp"

#include "cr_reach_flow/executors/frontiers/non_accumulating_best_first_frontier.hpp"

#include <gtest/gtest.h>

class NonAccumulatingBestFirstFrontierTest : public testing::Test {
  protected:
    using CostValue = int;

    static constexpr int time_step{1};

    NonAccumulatingBestFirstFrontierTest();

    const ReachNodeTrackers trackers;
    const ConnectedBaseSets base_sets;

    const std::shared_ptr<MockConnectedComponentCost<reach_flow::nodes::DynamicReachNode, CostValue>> cost_function =
        std::make_shared<
            testing::NiceMock<MockConnectedComponentCost<reach_flow::nodes::DynamicReachNode, CostValue>>>();

    reach_flow::executors::frontiers::NonAccumulatingBestFirstFrontier<reach_flow::nodes::DynamicReachNode, CostValue>
        non_accumulating_best_first_frontier;
};
