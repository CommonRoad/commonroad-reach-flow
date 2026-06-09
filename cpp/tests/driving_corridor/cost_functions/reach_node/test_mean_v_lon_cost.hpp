#pragma once

#include "driving_corridor/cost_functions/reach_nodes.hpp"

#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/mean_v_lon_cost.hpp"

#include <gtest/gtest.h>

class MeanVLonCostTest : public testing::Test {
  protected:
    const ReachNodes reach_nodes{};

    reach_flow::driving_corridor::cost_functions::reach_node::MeanVLonCost<reach_flow::nodes::DynamicReachNode>
        mean_v_lon_cost;
};
