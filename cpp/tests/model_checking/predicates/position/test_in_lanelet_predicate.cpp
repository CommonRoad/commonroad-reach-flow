#include "test_in_lanelet_predicate.hpp"

#include <commonroad_cpp/roadNetwork/road_network.h>

using namespace reach_flow::model_checking::predicates::position;

using reach_flow::layers::semantic::regions::Region;
using reach_flow::sets::BaseSet;
using reach_flow::sets::Polygon;

InLaneletPredicateTest::InLaneletPredicateTest()
    : positive_pred(std::make_unique<InLaneletPredicate>(false, TestEnvironments::two_id_lb)),
      negative_pred(std::make_unique<InLaneletPredicate>(true, TestEnvironments::two_id_lb)),
      base_set{{0, 0, 50, 5}, {0, 0, 4, 1}},
      region_lb(std::make_shared<Region>(
          Region{{{TestEnvironments::two_id_lb,
                   test_envs.world_two->getRoadNetwork()->findLaneletById(TestEnvironments::two_id_lb)}},
                 polygon_type{{{1, 2}, {3, 2}, {3, 4}, {1, 4}}}})),
      region_lt(std::make_shared<Region>(
          Region{{{TestEnvironments::two_id_lt,
                   test_envs.world_two->getRoadNetwork()->findLaneletById(TestEnvironments::two_id_lt)}},
                 polygon_type{{{1, 2}, {3, 2}, {3, 4}, {1, 4}}}})) {}

TEST_F(InLaneletPredicateTest, Positive) {
    auto restricted = positive_pred->restrict_base_set(TestEnvironments::time_step, base_set, test_envs.world_two,
                                                       test_envs.ccs_two, region_lb);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    const auto &restricted_node = restricted.at(0);
    // Restricted node should be unchanged
    EXPECT_EQ(restricted_node.position_rectangle(), base_set.position_rectangle());
    EXPECT_EQ(restricted_node.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(restricted_node.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(restricted_node.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(restricted_node.v_lat_max(), base_set.v_lat_max());

    auto restricted2 = positive_pred->restrict_base_set(TestEnvironments::time_step, base_set, test_envs.world_two,
                                                        test_envs.ccs_two, region_lt);
    EXPECT_TRUE(restricted2.empty());
}

TEST_F(InLaneletPredicateTest, Negative) {
    auto restricted = negative_pred->restrict_base_set(TestEnvironments::time_step, base_set, test_envs.world_two,
                                                       test_envs.ccs_two, region_lt);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    const auto &restricted_node = restricted.at(0);
    // Restricted node should be unchanged
    EXPECT_EQ(restricted_node.position_rectangle(), base_set.position_rectangle());
    EXPECT_EQ(restricted_node.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(restricted_node.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(restricted_node.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(restricted_node.v_lat_max(), base_set.v_lat_max());

    auto restricted2 = negative_pred->restrict_base_set(TestEnvironments::time_step, base_set, test_envs.world_two,
                                                        test_envs.ccs_two, region_lb);
    EXPECT_TRUE(restricted2.empty());
}
