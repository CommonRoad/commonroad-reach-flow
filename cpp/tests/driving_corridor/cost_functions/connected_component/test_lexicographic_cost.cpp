#include "test_lexicographic_cost.hpp"

using namespace reach_flow::driving_corridor::cost_functions::connected_component;
using testing::Return;
using testing::UnorderedElementsAre;

LexicographicCostTest::LexicographicCostTest() : lexicographic_cost(cost1, cost2) {}

TEST_F(LexicographicCostTest, ComputeCost) {
    EXPECT_CALL(*cost1,
                compute_cost(UnorderedElementsAre(reach_nodes.node11, reach_nodes.node12, reach_nodes.node13), 0))
        .WillOnce(Return(1));
    EXPECT_CALL(*cost2,
                compute_cost(UnorderedElementsAre(reach_nodes.node11, reach_nodes.node12, reach_nodes.node13), 0))
        .WillOnce(Return(2.0));

    const auto cost = lexicographic_cost.compute_cost({reach_nodes.node11, reach_nodes.node12, reach_nodes.node13}, 0);
    const auto &[first, second] = cost;
    EXPECT_EQ(first, 1);
    EXPECT_DOUBLE_EQ(second, 2.0);
}
