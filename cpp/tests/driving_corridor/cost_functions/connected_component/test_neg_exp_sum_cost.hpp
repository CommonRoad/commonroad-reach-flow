#pragma once

#include "driving_corridor/cost_functions/mock_cost.hpp"
#include "driving_corridor/cost_functions/reach_nodes.hpp"

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/neg_exp_sum_cost.hpp"

#include <gtest/gtest.h>

class NegExpSumCostTest : public testing::Test {
  protected:
    NegExpSumCostTest();

    const ReachNodes reach_nodes;

    std::shared_ptr<MockReachNodeCost<reach_flow::nodes::DynamicReachNode>> inner_cost =
        std::make_shared<MockReachNodeCost<reach_flow::nodes::DynamicReachNode>>();

    reach_flow::driving_corridor::cost_functions::connected_component::NegExpSumCost<
        reach_flow::nodes::DynamicReachNode>
        neg_exp_sum_cost;
};
