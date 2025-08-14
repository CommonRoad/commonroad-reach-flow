#include "test_drives_faster_predicate.hpp"

#include <gtest/gtest.h>

using namespace reach_flow::model_checking::predicates::velocity;

using reach_flow::sets::BaseSet;

DrivesFasterPredicateTest::DrivesFasterPredicateTest()
    : positive_pred(std::make_unique<DrivesFasterPredicate>(false, TestEnvironments::id_obstacle_one)),
      negative_pred(std::make_unique<DrivesFasterPredicate>(true, TestEnvironments::id_obstacle_one)),
      base_set_one{{0, 0, 50, 6}, {0, 0, 4, 1}} {}

TEST_F(DrivesFasterPredicateTest, Positive) {
    auto restricted = positive_pred->restrict_base_set(TestEnvironments::time_step, base_set_one, test_envs.world_one,
                                                       test_envs.ccs_one);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    auto restricted_node = restricted.at(0);

    double expected_v_lon_min = 5.0;
    EXPECT_NEAR(restricted_node.v_lon_min(), expected_v_lon_min, tolerance);
    // expect other bounds to be unchanged
    EXPECT_EQ(restricted_node.p_lon_min(), base_set_one.p_lon_min());
    EXPECT_EQ(restricted_node.p_lon_max(), base_set_one.p_lon_max());
    EXPECT_EQ(restricted_node.v_lon_max(), base_set_one.v_lon_max());
    EXPECT_EQ(restricted_node.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());
}

TEST_F(DrivesFasterPredicateTest, Negative) {
    auto restricted = negative_pred->restrict_base_set(TestEnvironments::time_step, base_set_one, test_envs.world_one,
                                                       test_envs.ccs_one);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    auto restricted_node = restricted.at(0);

    double expected_v_lon_max = 5.0;
    EXPECT_NEAR(restricted_node.v_lon_max(), expected_v_lon_max, tolerance);

    // expect velocity greater equal
    EXPECT_EQ(restricted_node.p_lon_min(), base_set_one.p_lon_min());
    EXPECT_EQ(restricted_node.p_lon_max(), base_set_one.p_lon_max());
    EXPECT_EQ(restricted_node.v_lon_min(), base_set_one.v_lon_min());
    EXPECT_EQ(restricted_node.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());
}
