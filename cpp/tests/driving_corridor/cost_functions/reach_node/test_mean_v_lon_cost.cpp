#include "test_mean_v_lon_cost.hpp"

TEST_F(MeanVLonCostTest, ComputeCost) {
    const auto cost11 = mean_v_lon_cost.compute_cost(reach_nodes.node11, 0);
    EXPECT_DOUBLE_EQ(cost11, 0.5);
    const auto cost12 = mean_v_lon_cost.compute_cost(reach_nodes.node12, 0);
    EXPECT_DOUBLE_EQ(cost12, 1.45);
    const auto cost13 = mean_v_lon_cost.compute_cost(reach_nodes.node13, 0);
    EXPECT_DOUBLE_EQ(cost13, 1.5);
    const auto cost2 = mean_v_lon_cost.compute_cost(reach_nodes.node2, 0);
    EXPECT_DOUBLE_EQ(cost2, 0.5);
    const auto cost3 = mean_v_lon_cost.compute_cost(reach_nodes.node3, 0);
    EXPECT_DOUBLE_EQ(cost3, 2.5);
}
