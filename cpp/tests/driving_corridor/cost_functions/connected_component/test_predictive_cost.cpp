#include "test_predictive_cost.hpp"

using namespace reach_flow::driving_corridor::cost_functions::connected_component;
using reach_flow::graphs::ComponentGraph;
using reach_flow::graphs::ReachGraph;
using reach_flow::nodes::DynamicReachNode;
using reach_flow::sets::BaseSet;
using testing::Return;
using testing::UnorderedPointwise;

MATCHER(DrivableArea, "") {
    auto node = std::get<0>(arg);
    auto base_set = std::get<1>(arg);
    return node->get_set().position_rectangle() == base_set.position_rectangle();
}

PredictiveCostTest::PredictiveCostTest()
    : predictive_cost(
          inner_cost,
          std::make_shared<ComponentGraph<DynamicReachNode>>(ReachGraph<DynamicReachNode>::from_reach_nodes({
              {2,
               {
                   // Connected component 1
                   std::make_shared<DynamicReachNode>(base_sets.base_set11, std::unordered_set<size_t>{}),
                   std::make_shared<DynamicReachNode>(base_sets.base_set12, std::unordered_set<size_t>{}),
                   std::make_shared<DynamicReachNode>(base_sets.base_set13, std::unordered_set<size_t>{}),
                   // Connected component 2
                   std::make_shared<DynamicReachNode>(base_sets.base_set2, std::unordered_set<size_t>{}),
                   // Connected component 3
                   std::make_shared<DynamicReachNode>(base_sets.base_set3, std::unordered_set<size_t>{}),
               }},
              {3,
               {
                   // Connected component 1
                   std::make_shared<DynamicReachNode>(base_sets.base_set12, std::unordered_set<size_t>{0, 1, 2}),
                   // Connected component 2
                   std::make_shared<DynamicReachNode>(base_sets.base_set13, std::unordered_set<size_t>{1, 3}),
                   // Connected component 3
                   std::make_shared<DynamicReachNode>(base_sets.base_set2, std::unordered_set<size_t>{3}),
                   // Connected component 4
                   std::make_shared<DynamicReachNode>(base_sets.base_set3, std::unordered_set<size_t>{4}),
               }},
              {4,
               {
                   // Connected component 1
                   std::make_shared<DynamicReachNode>(base_sets.base_set12, std::unordered_set<size_t>{0, 1}),
                   // Connected component 2
                   std::make_shared<DynamicReachNode>(base_sets.base_set3, std::unordered_set<size_t>{2, 3}),
               }},
          })),
          2, clamp) {
    ON_CALL(*inner_cost, compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set12}), 3))
        .WillByDefault(Return(6.0));
    ON_CALL(*inner_cost, compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set13}), 3))
        .WillByDefault(Return(7.0));
    ON_CALL(*inner_cost, compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set2}), 3))
        .WillByDefault(Return(5.0));
    ON_CALL(*inner_cost, compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set3}), 3))
        .WillByDefault(Return(1.0));
    ON_CALL(*inner_cost, compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set12}), 4))
        .WillByDefault(Return(3.0));
    ON_CALL(*inner_cost, compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set3}), 4))
        .WillByDefault(Return(5.0));
}

TEST_F(PredictiveCostTest, ComputeCostIntersecting12) {
    const auto cost = predictive_cost.compute_cost({node_intersecting_1, node_intersecting_2}, 0);
    EXPECT_DOUBLE_EQ(cost, 9.0);
}

TEST_F(PredictiveCostTest, ComputeCostIntersecting1) {
    const auto cost = predictive_cost.compute_cost({node_intersecting_1}, 0);
    EXPECT_DOUBLE_EQ(cost, 9.0);
}

TEST_F(PredictiveCostTest, ComputeCostIntersecting2) {
    const auto cost = predictive_cost.compute_cost({node_intersecting_2}, 0);
    EXPECT_DOUBLE_EQ(cost, 10.0);
}

TEST_F(PredictiveCostTest, ComputeCostSmallIntersection) {
    const auto cost = predictive_cost.compute_cost({node_intersecting_1_small}, 0);
    // We expect the cost to be zero here, since the intersecting part is so small that it is not considered as a proper
    // intersection
    EXPECT_DOUBLE_EQ(cost, 0.0);
}

TEST_F(PredictiveCostTest, ComputeCostUnmatchedTimeStep) {
    const auto cost = predictive_cost.compute_cost({node_intersecting_1}, 3);
    // We expect the cost to be zero here, since there are no matching nodes after applying the time shift
    EXPECT_DOUBLE_EQ(cost, 0.0);
}

TEST_F(PredictiveCostTest, ComputeCostVelocityDoesNotMatch) {
    const auto cost = predictive_cost.compute_cost({node_intersecting_1_velocity_does_not_match}, 0);
    // We expect the cost to be zero here, since the velocities are also considered for the intersection check
    EXPECT_DOUBLE_EQ(cost, 0.0);
}
