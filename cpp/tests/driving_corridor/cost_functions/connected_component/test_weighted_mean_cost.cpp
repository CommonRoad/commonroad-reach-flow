#include "test_weighted_mean_cost.hpp"

using namespace reach_flow::driving_corridor::cost_functions::connected_component;
using testing::Return;
using testing::UnorderedElementsAre;

WeightedMeanCostTest::WeightedMeanCostTest() : weighted_mean_cost(inner_cost) {}

TEST_F(WeightedMeanCostTest, ComputeCost) {
    EXPECT_CALL(*inner_cost, compute_cost(reach_nodes.node11, 0)).WillOnce(Return(1.0));
    EXPECT_CALL(*inner_cost, compute_cost(reach_nodes.node12, 0)).WillOnce(Return(2.0));
    EXPECT_CALL(*inner_cost, compute_cost(reach_nodes.node13, 0)).WillOnce(Return(3.0));

    const auto cost = weighted_mean_cost.compute_cost({reach_nodes.node11, reach_nodes.node12, reach_nodes.node13}, 0);
    constexpr double area_weighted_cost = 7.0;
    constexpr double area_sum = 3.375;
    EXPECT_DOUBLE_EQ(cost, area_weighted_cost / area_sum);
}
