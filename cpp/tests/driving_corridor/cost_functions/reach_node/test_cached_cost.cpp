#include "test_cached_cost.hpp"

using namespace reach_flow::driving_corridor::cost_functions::connected_component;
using testing::Return;
using testing::UnorderedElementsAre;

CachedCostTest::CachedCostTest() : cached_cost(inner_cost) {}

TEST_F(CachedCostTest, ComputeCost) {
    EXPECT_CALL(*inner_cost, compute_cost(reach_nodes.node11, 0)).WillOnce(Return(1.0));
    const auto cost11 = cached_cost.compute_cost(reach_nodes.node11, 0);
    EXPECT_DOUBLE_EQ(cost11, 1.0);

    EXPECT_CALL(*inner_cost, compute_cost(reach_nodes.node12, 0)).WillOnce(Return(2.0));
    const auto cost12 = cached_cost.compute_cost(reach_nodes.node12, 0);
    EXPECT_DOUBLE_EQ(cost12, 2.0);

    // now all costs for time step 0 should be cached
    EXPECT_CALL(*inner_cost, compute_cost(reach_nodes.node11, 0)).Times(0);
    const auto cost11_cached = cached_cost.compute_cost(reach_nodes.node11, 0);
    EXPECT_DOUBLE_EQ(cost11_cached, 1.0);

    EXPECT_CALL(*inner_cost, compute_cost(reach_nodes.node12, 0)).Times(0);
    const auto cost12_cached = cached_cost.compute_cost(reach_nodes.node12, 0);
    EXPECT_DOUBLE_EQ(cost12_cached, 2.0);

    // however, the costs for time step 1 should not be cached
    EXPECT_CALL(*inner_cost, compute_cost(reach_nodes.node11, 1)).WillOnce(Return(4.0));
    const auto cost11_t1 = cached_cost.compute_cost(reach_nodes.node11, 1);
    EXPECT_DOUBLE_EQ(cost11_t1, 4.0);

    EXPECT_CALL(*inner_cost, compute_cost(reach_nodes.node12, 1)).WillOnce(Return(5.0));
    const auto cost12_t1 = cached_cost.compute_cost(reach_nodes.node12, 1);
    EXPECT_DOUBLE_EQ(cost12_t1, 5.0);
}
