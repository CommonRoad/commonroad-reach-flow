#pragma once

#include "driving_corridor/cost_functions/mock_cost.hpp"
#include "driving_corridor/cost_functions/reach_nodes.hpp"

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/weighted_sum_cost.hpp"

#include <gtest/gtest.h>

class WeightedSumCostTest : public testing::Test {
  protected:
    WeightedSumCostTest();

    const ReachNodes reach_nodes;

    std::shared_ptr<MockConnectedComponentCost<reach_flow::nodes::DynamicReachNode, double>> cost1 =
        std::make_shared<MockConnectedComponentCost<reach_flow::nodes::DynamicReachNode, double>>();
    std::shared_ptr<MockConnectedComponentCost<reach_flow::nodes::DynamicReachNode, double>> cost2 =
        std::make_shared<MockConnectedComponentCost<reach_flow::nodes::DynamicReachNode, double>>();

    reach_flow::driving_corridor::cost_functions::connected_component::WeightedSumCost<
        reach_flow::nodes::DynamicReachNode>
        weighted_sum_cost;
};
