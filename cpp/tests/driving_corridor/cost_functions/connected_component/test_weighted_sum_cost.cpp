#include "test_weighted_sum_cost.hpp"

using namespace reach_flow::driving_corridor::cost_functions::connected_component;
using reach_flow::nodes::DynamicReachNode;
using testing::Return;
using testing::UnorderedElementsAre;

WeightedSumCostTest::WeightedSumCostTest() : weighted_sum_cost{{2.0, cost1}, {4.0, cost2}} {}

TEST_F(WeightedSumCostTest, ComputeCost) {
    EXPECT_CALL(*cost1,
                compute_cost(UnorderedElementsAre(reach_nodes.node11, reach_nodes.node12, reach_nodes.node13), 0))
        .WillOnce(Return(1.0));
    EXPECT_CALL(*cost2,
                compute_cost(UnorderedElementsAre(reach_nodes.node11, reach_nodes.node12, reach_nodes.node13), 0))
        .WillOnce(Return(1.0));

    const auto cost = weighted_sum_cost.compute_cost({reach_nodes.node11, reach_nodes.node12, reach_nodes.node13}, 0);
    EXPECT_DOUBLE_EQ(cost, 6.0);
}
