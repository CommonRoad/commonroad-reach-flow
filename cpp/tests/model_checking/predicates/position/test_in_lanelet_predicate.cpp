#include "test_in_lanelet_predicate.hpp"

using namespace reach_flow::model_checking::predicates::position;

using reach_flow::sets::BaseSet;

InLaneletPredicateTest::InLaneletPredicateTest()
    : positive_pred(std::make_unique<InLaneletPredicate>(false, TestEnvironments::id_lanelet_one)),
      negative_pred(std::make_unique<InLaneletPredicate>(true, TestEnvironments::id_lanelet_one)),
      base_set_one{{0, 0, 50, 5}, {0, 0, 4, 1}} {}

TEST_F(InLaneletPredicateTest, Positive) {
    auto restricted = positive_pred->restrict_base_set(TestEnvironments::time_step, base_set_one, test_envs.world_one,
                                                       test_envs.ccs_one, {TestEnvironments::id_lanelet_one});
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    auto restricted_node = restricted.at(0);
    // Restricted node should be unchanged
    EXPECT_EQ(restricted_node.position_rectangle(), base_set_one.position_rectangle());
    EXPECT_EQ(restricted_node.v_lon_min(), base_set_one.v_lon_min());
    EXPECT_EQ(restricted_node.v_lon_max(), base_set_one.v_lon_max());
    EXPECT_EQ(restricted_node.v_lat_min(), base_set_one.v_lat_min());
    EXPECT_EQ(restricted_node.v_lat_max(), base_set_one.v_lat_max());

    auto restricted2 = positive_pred->restrict_base_set(TestEnvironments::time_step, base_set_one, test_envs.world_one,
                                                        test_envs.ccs_one, {TestEnvironments::id_lanelet_one + 1});
    EXPECT_TRUE(restricted2.empty());
}

TEST_F(InLaneletPredicateTest, Negative) {
    auto restricted = negative_pred->restrict_base_set(TestEnvironments::time_step, base_set_one, test_envs.world_one,
                                                       test_envs.ccs_one, {TestEnvironments::id_lanelet_one + 1});
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    auto restricted_node = restricted.at(0);
    // Restricted node should be unchanged
    EXPECT_EQ(restricted_node.position_rectangle(), base_set_one.position_rectangle());
    EXPECT_EQ(restricted_node.v_lon_min(), base_set_one.v_lon_min());
    EXPECT_EQ(restricted_node.v_lon_max(), base_set_one.v_lon_max());
    EXPECT_EQ(restricted_node.v_lat_min(), base_set_one.v_lat_min());
    EXPECT_EQ(restricted_node.v_lat_max(), base_set_one.v_lat_max());

    auto restricted2 = negative_pred->restrict_base_set(TestEnvironments::time_step, base_set_one, test_envs.world_one,
                                                        test_envs.ccs_one, {TestEnvironments::id_lanelet_one});
    EXPECT_TRUE(restricted2.empty());
}
