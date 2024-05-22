#include "test_right_of_obstacle_predicate.hpp"

using namespace reach_flow::layers::semantic::predicates::position;

using reach_flow::sets::BaseSet;

void RightOfObstaclePredicateTest::SetUp() {
    test_envs.set_up_environments();
    positive_pred = std::make_unique<RightOfObstaclePredicate>(false, TestEnvironments::id_obstacle_one, ego_width);
    negative_pred = std::make_unique<RightOfObstaclePredicate>(true, TestEnvironments::id_obstacle_one, ego_width);

    base_set_one = BaseSet{{0, 0, 50, 5}, {0, 0, 4, 1}};
}

TEST_F(RightOfObstaclePredicateTest, Positive) {
    auto restricted = positive_pred->restrict_reach_node(TestEnvironments::time_step, base_set_one, test_envs.world_one,
                                                         test_envs.ccs_one);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    auto restricted_node = restricted.at(0);
    // expect lat max set to obstacle right inflated by ego width
    double expected_lat_max = 2.0 - (2.0 / 2.0) - ego_width / 2.0;
    EXPECT_NEAR(restricted_node.p_lat_max(), expected_lat_max, tolerance);
    // expect other bounds to be unchanged
    EXPECT_EQ(restricted_node.p_lat_min(), base_set_one.p_lat_min());
    EXPECT_EQ(restricted_node.v_lat_min(), base_set_one.v_lat_min());
    EXPECT_EQ(restricted_node.v_lat_max(), base_set_one.v_lat_max());
    EXPECT_EQ(restricted_node.lon_polygon().bounding_box(), base_set_one.lon_polygon().bounding_box());
}

TEST_F(RightOfObstaclePredicateTest, Negative) {
    auto restricted = negative_pred->restrict_reach_node(TestEnvironments::time_step, base_set_one, test_envs.world_one,
                                                         test_envs.ccs_one);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    auto restricted_node = restricted.at(0);
    // expect lat min set to obstacle right inflated by ego width
    double expected_lat_min = 2.0 - (2.0 / 2.0) - ego_width / 2.0;
    EXPECT_NEAR(restricted_node.p_lat_min(), expected_lat_min, tolerance);
    // expect other bounds to be unchanged
    EXPECT_EQ(restricted_node.p_lat_max(), base_set_one.p_lat_max());
    EXPECT_EQ(restricted_node.v_lat_min(), base_set_one.v_lat_min());
    EXPECT_EQ(restricted_node.v_lat_max(), base_set_one.v_lat_max());
    EXPECT_EQ(restricted_node.lon_polygon().bounding_box(), base_set_one.lon_polygon().bounding_box());
}
