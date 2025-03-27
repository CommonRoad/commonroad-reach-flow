#pragma once

#include "driving_corridor/cost_functions/reach_nodes.hpp"

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/area_cost.hpp"

#include <gtest/gtest.h>

class AreaCostTest : public testing::Test {
  protected:
    AreaCostTest();

    const ReachNodes reach_nodes;

    reach_flow::driving_corridor::cost_functions::connected_component::AreaCost<reach_flow::nodes::DynamicReachNode>
        area_cost_overlap_free;
    reach_flow::driving_corridor::cost_functions::connected_component::AreaCost<reach_flow::nodes::DynamicReachNode>
        area_cost_overlap;
};
