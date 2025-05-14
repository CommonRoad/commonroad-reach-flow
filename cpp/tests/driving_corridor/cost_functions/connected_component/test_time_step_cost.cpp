#include "test_time_step_cost.hpp"

using namespace reach_flow::driving_corridor::cost_functions::connected_component;

TEST_F(TimeStepCostTest, ComputeCost) {
    constexpr int time_step = 42;
    const auto cost =
        time_step_cost.compute_cost({reach_nodes.node11, reach_nodes.node12, reach_nodes.node13}, time_step);
    // Cost is negative time step, because we want higher time steps to have lower cost
    EXPECT_EQ(cost, -time_step);
}
