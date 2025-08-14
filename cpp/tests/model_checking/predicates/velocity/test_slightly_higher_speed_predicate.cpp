#include "test_slightly_higher_speed_predicate.hpp"

#include <gtest/gtest.h>

using namespace reach_flow::model_checking::predicates::velocity;

using reach_flow::sets::BaseSet;

SlightlyHigherSpeedPredicateTest::SlightlyHigherSpeedPredicateTest()
    : positive_pred(std::make_unique<SlightlyHigherSpeedPredicate>(false, TestEnvironments::id_obstacle_one, v_so)),
      negative_pred(std::make_unique<SlightlyHigherSpeedPredicate>(true, TestEnvironments::id_obstacle_one, v_so)),
      base_set_one{{0, 0, 50, 15}, {0, 0, 4, 1}} {}

TEST_F(SlightlyHigherSpeedPredicateTest, Positive) {
    auto restricted = positive_pred->restrict_base_set(TestEnvironments::time_step, base_set_one, test_envs.world_one,
                                                       test_envs.ccs_one);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    auto restricted_node = restricted.at(0);

    double expected_v_lon_min = 5.0;
    EXPECT_NEAR(restricted_node.v_lon_min(), expected_v_lon_min, tolerance);

    double expected_v_lon_max = 5.0 + v_so;
    EXPECT_NEAR(restricted_node.v_lon_max(), expected_v_lon_max, tolerance);
    // expect other bounds to be unchanged
    EXPECT_EQ(restricted_node.p_lon_min(), base_set_one.p_lon_min());
    EXPECT_EQ(restricted_node.p_lon_max(), base_set_one.p_lon_max());
    EXPECT_EQ(restricted_node.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());
}

TEST_F(SlightlyHigherSpeedPredicateTest, Negative) {
    auto restricted = negative_pred->restrict_base_set(TestEnvironments::time_step, base_set_one, test_envs.world_one,
                                                       test_envs.ccs_one);

    // Splitting is necessary for this predicate
    ASSERT_EQ(restricted.size(), 2);
    auto restricted_node = restricted.at(0);

    double expected_v_lon_max = 5.0;
    EXPECT_NEAR(restricted_node.v_lon_max(), expected_v_lon_max, tolerance);

    // expect other bounds to be unchanged
    EXPECT_EQ(restricted_node.v_lon_min(), base_set_one.v_lon_min());
    EXPECT_EQ(restricted_node.p_lon_min(), base_set_one.p_lon_min());
    EXPECT_EQ(restricted_node.p_lon_max(), base_set_one.p_lon_max());
    EXPECT_EQ(restricted_node.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());

    auto restricted_node2 = restricted.at(1);

    double expected_v_lon_min = 5.0 + v_so;
    EXPECT_NEAR(restricted_node2.v_lon_min(), expected_v_lon_min, tolerance);
    // expect other bounds to be unchanged
    EXPECT_EQ(restricted_node2.v_lon_max(), base_set_one.v_lon_max());
    EXPECT_EQ(restricted_node2.p_lon_min(), base_set_one.p_lon_min());
    EXPECT_EQ(restricted_node2.p_lon_max(), base_set_one.p_lon_max());
    EXPECT_EQ(restricted_node2.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());
}
