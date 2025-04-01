#include "test_neg_exp_sum_cost.hpp"

using namespace reach_flow::driving_corridor::cost_functions::connected_component;
using testing::Return;

NegExpSumCostTest::NegExpSumCostTest() : neg_exp_sum_cost(inner_cost, 1.0) {}

TEST_F(NegExpSumCostTest, ComputeCost) {
    EXPECT_CALL(*inner_cost, compute_cost(reach_nodes.node11, 0)).WillOnce(Return(1.0));
    EXPECT_CALL(*inner_cost, compute_cost(reach_nodes.node12, 0)).WillOnce(Return(2.0));
    EXPECT_CALL(*inner_cost, compute_cost(reach_nodes.node13, 0)).WillOnce(Return(3.0));

    const auto cost = neg_exp_sum_cost.compute_cost({reach_nodes.node11, reach_nodes.node12, reach_nodes.node13}, 0);
    EXPECT_DOUBLE_EQ(cost, std::exp(-6.0));
}
