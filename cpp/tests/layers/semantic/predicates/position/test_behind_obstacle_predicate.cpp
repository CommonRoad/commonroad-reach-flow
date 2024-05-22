#include "test_behind_obstacle_predicate.hpp"

using namespace reach_flow::layers::semantic::predicates::position;

using reach_flow::sets::BaseSet;

void BehindObstaclePredicateTest::SetUp() {
    test_envs.set_up_environments();
    positive_pred = std::make_unique<BehindObstaclePredicate>(false, TestEnvironments::id_obstacle_one, ego_length);
    negative_pred = std::make_unique<BehindObstaclePredicate>(true, TestEnvironments::id_obstacle_one, ego_length);

    base_set_one = BaseSet{{0, 0, 50, 5}, {0, 0, 4, 1}};
}

TEST_F(BehindObstaclePredicateTest, Positive) {
    auto restricted = positive_pred->restrict_reach_node(TestEnvironments::time_step, base_set_one, test_envs.world_one,
                                                         test_envs.ccs_one);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    auto restricted_node = restricted.at(0);
    // expect lon max set to obstacle rear inflated by ego length
    double expected_lon_max = 20.0 - (5.0 / 2.0) - ego_length / 2.0;
    EXPECT_NEAR(restricted_node.p_lon_max(), expected_lon_max, tolerance);
    // expect other bounds to be unchanged
    EXPECT_EQ(restricted_node.p_lon_min(), base_set_one.p_lon_min());
    EXPECT_EQ(restricted_node.v_lon_min(), base_set_one.v_lon_min());
    EXPECT_EQ(restricted_node.v_lon_max(), base_set_one.v_lon_max());
    EXPECT_EQ(restricted_node.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());
}

TEST_F(BehindObstaclePredicateTest, Negative) {
    auto restricted = negative_pred->restrict_reach_node(TestEnvironments::time_step, base_set_one, test_envs.world_one,
                                                         test_envs.ccs_one);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    auto restricted_node = restricted.at(0);
    // expect lon min set to obstacle rear inflated by ego length
    double expected_lon_min = 20.0 - (5.0 / 2.0) - ego_length / 2.0;
    EXPECT_NEAR(restricted_node.p_lon_min(), expected_lon_min, tolerance);
    // expect other bounds to be unchanged
    EXPECT_EQ(restricted_node.p_lon_max(), base_set_one.p_lon_max());
    EXPECT_EQ(restricted_node.v_lon_min(), base_set_one.v_lon_min());
    EXPECT_EQ(restricted_node.v_lon_max(), base_set_one.v_lon_max());
    EXPECT_EQ(restricted_node.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());
}
