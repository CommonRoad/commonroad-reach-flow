#pragma once

#include "driving_corridor/cost_functions/reach_nodes.hpp"

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/time_step_cost.hpp"

#include <gtest/gtest.h>

class TimeStepCostTest : public testing::Test {
  protected:
    const ReachNodes reach_nodes{};

    reach_flow::driving_corridor::cost_functions::connected_component::TimeStepCost<reach_flow::nodes::DynamicReachNode>
        time_step_cost;
};
