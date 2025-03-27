#pragma once

#include "driving_corridor/cost_functions/connected_component/mock_conn_comp_cost.hpp"
#include "driving_corridor/cost_functions/reach_nodes.hpp"

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/lexicographic_cost.hpp"

#include <gtest/gtest.h>

class LexicographicCostTest : public testing::Test {
  protected:
    LexicographicCostTest();

    const ReachNodes reach_nodes;

    std::shared_ptr<MockConnCompCost<reach_flow::nodes::DynamicReachNode, int>> cost1 =
        std::make_shared<MockConnCompCost<reach_flow::nodes::DynamicReachNode, int>>();
    std::shared_ptr<MockConnCompCost<reach_flow::nodes::DynamicReachNode, double>> cost2 =
        std::make_shared<MockConnCompCost<reach_flow::nodes::DynamicReachNode, double>>();

    reach_flow::driving_corridor::cost_functions::connected_component::LexicographicCost<
        reach_flow::nodes::DynamicReachNode, int, double>
        lexicographic_cost;
};
