#include "test_center_to_rear_shifter.hpp"

#include "cr_reach_flow/reach_graph/reach_graph.hpp"

using namespace reach_flow::post_processors;

using reach_flow::nodes::DynamicReachNode;
using reach_flow::reach_graph::ReachGraph;

TEST_F(CenterToRearShifterTest, Process) {
    auto reach_graph = ReachGraph<DynamicReachNode>::from_reach_nodes({
        {0, {std::make_shared<DynamicReachNode>(base_set_0, std::unordered_set<size_t>{})}},
        {1, {std::make_shared<DynamicReachNode>(base_set_1, std::unordered_set<size_t>{0})}},
    });

    center_to_rear_shifter.process(reach_graph);

    constexpr double expected_shift = rear_wheelbase;
    constexpr double eps = 1e-6;

    auto nodes_0 = reach_graph.get_nodes_at_step(0);
    ASSERT_EQ(nodes_0.size(), 1);
    const auto &actual_0 = nodes_0[0]->get_set();
    EXPECT_NEAR(actual_0.p_lon_min(), base_set_0.p_lon_min() - expected_shift, eps);
    EXPECT_NEAR(actual_0.p_lon_max(), base_set_0.p_lon_max() - expected_shift, eps);
    EXPECT_EQ(actual_0.p_lat_min(), base_set_0.p_lat_min());
    EXPECT_EQ(actual_0.p_lat_max(), base_set_0.p_lat_max());
    EXPECT_EQ(actual_0.v_lon_min(), base_set_0.v_lon_min());
    EXPECT_EQ(actual_0.v_lon_max(), base_set_0.v_lon_max());
    EXPECT_EQ(actual_0.v_lat_min(), base_set_0.v_lat_min());
    EXPECT_EQ(actual_0.v_lat_max(), base_set_0.v_lat_max());

    auto nodes_1 = reach_graph.get_nodes_at_step(1);
    ASSERT_EQ(nodes_1.size(), 1);
    const auto &actual_1 = nodes_1[0]->get_set();
    EXPECT_NEAR(actual_1.p_lon_min(), base_set_1.p_lon_min() - expected_shift, eps);
    EXPECT_NEAR(actual_1.p_lon_max(), base_set_1.p_lon_max() - expected_shift, eps);
    EXPECT_EQ(actual_1.p_lat_min(), base_set_1.p_lat_min());
    EXPECT_EQ(actual_1.p_lat_max(), base_set_1.p_lat_max());
    EXPECT_EQ(actual_1.v_lon_min(), base_set_1.v_lon_min());
    EXPECT_EQ(actual_1.v_lon_max(), base_set_1.v_lon_max());
    EXPECT_EQ(actual_1.v_lat_min(), base_set_1.v_lat_min());
    EXPECT_EQ(actual_1.v_lat_max(), base_set_1.v_lat_max());
}
