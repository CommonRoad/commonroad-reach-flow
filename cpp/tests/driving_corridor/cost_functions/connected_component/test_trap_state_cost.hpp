#pragma once

#include "driving_corridor/cost_functions/reach_nodes.hpp"

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/trap_state_cost.hpp"

#include <gtest/gtest.h>

class TrapStateCostTest : public testing::Test {
  protected:
    static constexpr int final_time_step = 42;
    static inline reach_flow::model_checking::AutState zero_trapped_zero_accepting = {0, 0};
    static inline reach_flow::model_checking::AutState zero_trapped_two_accepting = {1, 1};
    static inline reach_flow::model_checking::AutState one_trapped = {2, 0};
    static inline reach_flow::model_checking::AutState two_trapped = {2, 2};

    TrapStateCostTest();

    void SetUp() override;

    const ReachNodes reach_nodes;
    const std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> automaton;

    reach_flow::driving_corridor::cost_functions::connected_component::TrapStateCost<
        reach_flow::nodes::DynamicReachNode>
        trap_state_cost;
};
