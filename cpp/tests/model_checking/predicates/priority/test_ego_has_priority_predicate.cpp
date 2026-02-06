#include "test_ego_has_priority_predicate.hpp"

#include <commonroad_cpp/roadNetwork/road_network.h>

using namespace reach_flow::model_checking::predicates::priority;
using reach_flow::layers::semantic::regions::Region;

using reach_flow::sets::BaseSet;

EgoHasPriorityPredicateTest::EgoHasPriorityPredicateTest()
    : positive_pred_straight_straight(std::make_unique<EgoHasPriorityPredicate>(
          false, TestEnvironments::scenario_yield_id_obstacle_38, Direction::straight, Direction::straight)),
      negative_pred_straight_straight(std::make_unique<EgoHasPriorityPredicate>(
          true, TestEnvironments::scenario_yield_id_obstacle_38, Direction::straight, Direction::straight)),
      positive_pred_left_straight(std::make_unique<EgoHasPriorityPredicate>(
          false, TestEnvironments::scenario_yield_id_obstacle_38, Direction::left, Direction::straight)),
      negative_pred_left_straight(std::make_unique<EgoHasPriorityPredicate>(
          true, TestEnvironments::scenario_yield_id_obstacle_38, Direction::left, Direction::straight)),
      positive_pred_right_straight(std::make_unique<EgoHasPriorityPredicate>(
          false, TestEnvironments::scenario_yield_id_obstacle_38, Direction::right, Direction::straight)),
      negative_pred_right_straight(std::make_unique<EgoHasPriorityPredicate>(
          true, TestEnvironments::scenario_yield_id_obstacle_38, Direction::right, Direction::straight)),
      base_set_one{{0, 0, 50, 6}, {0, 0, 4, 1}},
      region(std::make_shared<Region>(Region{
          {{16, test_envs.world_scenario_yield->getRoadNetwork()->findLaneletById(16)},
           {15, test_envs.world_scenario_yield->getRoadNetwork()->findLaneletById(15)},
           {14, test_envs.world_scenario_yield->getRoadNetwork()->findLaneletById(14)},
           {13, test_envs.world_scenario_yield->getRoadNetwork()->findLaneletById(13)}},
          polygon_type{{{1, 2}, {3, 2}, {3, 4}, {1, 4}}} // polygon irrelevant
      })) {}

TEST_F(EgoHasPriorityPredicateTest, Positive) {
    auto restricted = positive_pred_straight_straight->restrict_base_set(TestEnvironments::time_step, base_set_one,
                                                                         test_envs.world_scenario_yield,
                                                                         test_envs.ccs_scenario_yield, region);
    EXPECT_TRUE(restricted.empty());

    auto restricted2 = positive_pred_left_straight->restrict_base_set(TestEnvironments::time_step, base_set_one,
                                                                      test_envs.world_scenario_yield,
                                                                      test_envs.ccs_scenario_yield, region);
    EXPECT_TRUE(restricted2.empty());

    auto restricted3 = positive_pred_right_straight->restrict_base_set(TestEnvironments::time_step, base_set_one,
                                                                       test_envs.world_scenario_yield,
                                                                       test_envs.ccs_scenario_yield, region);
    EXPECT_TRUE(restricted3.empty());
}

TEST_F(EgoHasPriorityPredicateTest, Negative) {
    auto restricted = negative_pred_straight_straight->restrict_base_set(TestEnvironments::time_step, base_set_one,
                                                                         test_envs.world_scenario_yield,
                                                                         test_envs.ccs_scenario_yield, region);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    auto restricted_node = restricted.at(0);
    // expect all bounds to be unchanged
    EXPECT_EQ(restricted_node.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());
    EXPECT_EQ(restricted_node.lon_polygon().bounding_box(), base_set_one.lon_polygon().bounding_box());

    auto restricted2 = negative_pred_left_straight->restrict_base_set(TestEnvironments::time_step, base_set_one,
                                                                      test_envs.world_scenario_yield,
                                                                      test_envs.ccs_scenario_yield, region);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted2.size(), 1);
    auto restricted_node2 = restricted2.at(0);
    // expect all bounds to be unchanged
    EXPECT_EQ(restricted_node2.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());
    EXPECT_EQ(restricted_node2.lon_polygon().bounding_box(), base_set_one.lon_polygon().bounding_box());

    auto restricted3 = negative_pred_right_straight->restrict_base_set(TestEnvironments::time_step, base_set_one,
                                                                       test_envs.world_scenario_yield,
                                                                       test_envs.ccs_scenario_yield, region);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted3.size(), 1);
    auto restricted_node3 = restricted3.at(0);
    // expect all bounds to be unchanged
    EXPECT_EQ(restricted_node3.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());
    EXPECT_EQ(restricted_node3.lon_polygon().bounding_box(), base_set_one.lon_polygon().bounding_box());
}
