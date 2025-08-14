#include "test_reverses_predicate.hpp"

#include <gtest/gtest.h>

using namespace reach_flow::model_checking::predicates::velocity;

using reach_flow::sets::BaseSet;

ReversesPredicateTest::ReversesPredicateTest()
    : positive_pred(std::make_unique<ReversesPredicate>(false, v_err)),
      negative_pred(std::make_unique<ReversesPredicate>(true, v_err)), base_set_one{{-5, -5, 50, 6}, {0, 0, 4, 1}} {}

TEST_F(ReversesPredicateTest, Positive) {
    auto restricted = positive_pred->restrict_base_set(TestEnvironments::time_step, base_set_one, test_envs.world_one,
                                                       test_envs.ccs_one);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    auto restricted_node = restricted.at(0);

    double expected_v_lon_max = -v_err;
    EXPECT_NEAR(restricted_node.v_lon_max(), expected_v_lon_max, tolerance);
    // expect other bounds to be unchanged
    EXPECT_EQ(restricted_node.p_lon_min(), base_set_one.p_lon_min());
    EXPECT_EQ(restricted_node.p_lon_max(), base_set_one.p_lon_max());
    EXPECT_EQ(restricted_node.v_lon_min(), base_set_one.v_lon_min());
    EXPECT_EQ(restricted_node.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());
}

TEST_F(ReversesPredicateTest, Negative) {
    auto restricted = negative_pred->restrict_base_set(TestEnvironments::time_step, base_set_one, test_envs.world_one,
                                                       test_envs.ccs_one);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    auto restricted_node = restricted.at(0);

    double expected_v_lon_min = -v_err;
    EXPECT_NEAR(restricted_node.v_lon_min(), expected_v_lon_min, tolerance);

    // expect velocity greater equal
    EXPECT_EQ(restricted_node.p_lon_min(), base_set_one.p_lon_min());
    EXPECT_EQ(restricted_node.p_lon_max(), base_set_one.p_lon_max());
    EXPECT_EQ(restricted_node.v_lon_max(), base_set_one.v_lon_max());
    EXPECT_EQ(restricted_node.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());
}
