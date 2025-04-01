#include "test_area_cost.hpp"

using namespace reach_flow::driving_corridor::cost_functions::connected_component;

AreaCostTest::AreaCostTest() : area_cost_overlap_free(1.0, false), area_cost_overlap(1.0, true) {}

TEST_F(AreaCostTest, ComputeCostOverlapFree) {
    const auto cost1 =
        area_cost_overlap_free.compute_cost({reach_nodes.node11, reach_nodes.node12, reach_nodes.node13}, 0);
    EXPECT_DOUBLE_EQ(cost1, std::exp(-3.375));

    auto overlapping_node = std::make_shared<reach_flow::nodes::DynamicReachNode>(*reach_nodes.node11);
    const auto cost2 = area_cost_overlap_free.compute_cost(
        {reach_nodes.node11, reach_nodes.node12, reach_nodes.node13, overlapping_node}, 0);
    EXPECT_DOUBLE_EQ(cost2, std::exp(-3.375));
}

TEST_F(AreaCostTest, ComputeCostOverlap) {
    const auto cost1 = area_cost_overlap.compute_cost({reach_nodes.node11, reach_nodes.node12, reach_nodes.node13}, 0);
    EXPECT_DOUBLE_EQ(cost1, std::exp(-3.375));

    // If we claim that all nodes are overlap free, but provide an overlapping node, we get a lower cost
    auto overlapping_node = std::make_shared<reach_flow::nodes::DynamicReachNode>(*reach_nodes.node11);
    const auto cost2 = area_cost_overlap.compute_cost(
        {reach_nodes.node11, reach_nodes.node12, reach_nodes.node13, overlapping_node}, 0);
    EXPECT_LT(cost2, std::exp(-3.375));
}
