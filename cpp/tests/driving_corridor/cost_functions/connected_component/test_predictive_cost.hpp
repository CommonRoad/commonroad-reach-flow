#pragma once

#include "driving_corridor/cost_functions/mock_cost.hpp"
#include "driving_corridor/cost_functions/reach_nodes.hpp"

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/predictive_cost.hpp"

#include <gtest/gtest.h>

class PredictiveCostTest : public testing::Test {
  protected:
    static constexpr double clamp = 1e6;

    PredictiveCostTest();

    const ReachNodes reach_nodes;
    const ConnectedBaseSets base_sets;

    std::shared_ptr<reach_flow::nodes::DynamicReachNode> node_intersecting_1 =
        std::make_shared<reach_flow::nodes::DynamicReachNode>(
            reach_flow::sets::BaseSet{{-4, 0.25, 0.5, 0.5}, {0.5, 0, 2.5, 2.5}});

    std::shared_ptr<reach_flow::nodes::DynamicReachNode> node_intersecting_2 =
        std::make_shared<reach_flow::nodes::DynamicReachNode>(
            reach_flow::sets::BaseSet{{-6, 0.5, -4, 0.75}, {2, 2, 3.5, 2.5}});

    std::shared_ptr<reach_flow::nodes::DynamicReachNode> node_intersecting_1_velocity_does_not_match =
        std::make_shared<reach_flow::nodes::DynamicReachNode>(
            reach_flow::sets::BaseSet{{-4, -1, 0.5, -0.5}, {0.5, -1, 2.5, 0.5}});

    std::shared_ptr<reach_flow::nodes::DynamicReachNode> node_intersecting_1_small =
        std::make_shared<reach_flow::nodes::DynamicReachNode>(
            reach_flow::sets::BaseSet{{-4, 0.25, 0.001, 0.5}, {0.999, 0, 2.5, 2.5}});

    std::shared_ptr<testing::NiceMock<MockConnectedComponentCost<reach_flow::nodes::DynamicReachNode, double>>>
        inner_cost = std::make_shared<
            testing::NiceMock<MockConnectedComponentCost<reach_flow::nodes::DynamicReachNode, double>>>();

    reach_flow::driving_corridor::cost_functions::connected_component::PredictiveCost<
        reach_flow::nodes::DynamicReachNode>
        predictive_cost;
};
