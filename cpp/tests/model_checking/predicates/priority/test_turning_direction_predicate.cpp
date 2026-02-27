#include "test_turning_direction_predicate.hpp"

#include <commonroad_cpp/roadNetwork/road_network.h>

using namespace reach_flow::model_checking::predicates::priority;
using reach_flow::layers::semantic::regions::Region;

using reach_flow::sets::BaseSet;

TurningDirectionPredicateTest::TurningDirectionPredicateTest()
    : positive_pred_straight(std::make_unique<TurningDirectionPredicate>(
          false, TestEnvironments::scenario_yield_id_obstacle_38, Direction::straight)),
      negative_pred_straight(std::make_unique<TurningDirectionPredicate>(
          true, TestEnvironments::scenario_yield_id_obstacle_38, Direction::straight)),
      positive_pred_left(std::make_unique<TurningDirectionPredicate>(
          false, TestEnvironments::scenario_yield_id_obstacle_38, Direction::left)),
      negative_pred_left(std::make_unique<TurningDirectionPredicate>(
          true, TestEnvironments::scenario_yield_id_obstacle_38, Direction::left)),
      positive_pred_right(std::make_unique<TurningDirectionPredicate>(
          false, TestEnvironments::scenario_yield_id_obstacle_38, Direction::right)),
      negative_pred_right(std::make_unique<TurningDirectionPredicate>(
          true, TestEnvironments::scenario_yield_id_obstacle_38, Direction::right)),
      base_set_one{{0, 0, 50, 6}, {0, 0, 4, 1}} {}

TEST_F(TurningDirectionPredicateTest, Positive) {
    auto restricted = positive_pred_straight->restrict_base_set(
        TestEnvironments::time_step, base_set_one, test_envs.world_scenario_yield, test_envs.ccs_scenario_yield);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    auto restricted_node = restricted.at(0);
    // expect all bounds to be unchanged
    EXPECT_EQ(restricted_node.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());
    EXPECT_EQ(restricted_node.lon_polygon().bounding_box(), base_set_one.lon_polygon().bounding_box());

    auto restricted2 = positive_pred_left->restrict_base_set(
        TestEnvironments::time_step, base_set_one, test_envs.world_scenario_yield, test_envs.ccs_scenario_yield);
    EXPECT_TRUE(restricted2.empty());

    auto restricted3 = positive_pred_right->restrict_base_set(
        TestEnvironments::time_step, base_set_one, test_envs.world_scenario_yield, test_envs.ccs_scenario_yield);
    EXPECT_TRUE(restricted3.empty());
}

TEST_F(TurningDirectionPredicateTest, Negative) {
    auto restricted = negative_pred_straight->restrict_base_set(
        TestEnvironments::time_step, base_set_one, test_envs.world_scenario_yield, test_envs.ccs_scenario_yield);
    EXPECT_TRUE(restricted.empty());

    auto restricted2 = negative_pred_left->restrict_base_set(
        TestEnvironments::time_step, base_set_one, test_envs.world_scenario_yield, test_envs.ccs_scenario_yield);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted2.size(), 1);
    auto restricted_node2 = restricted2.at(0);
    // expect all bounds to be unchanged
    EXPECT_EQ(restricted_node2.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());
    EXPECT_EQ(restricted_node2.lon_polygon().bounding_box(), base_set_one.lon_polygon().bounding_box());

    auto restricted3 = negative_pred_right->restrict_base_set(
        TestEnvironments::time_step, base_set_one, test_envs.world_scenario_yield, test_envs.ccs_scenario_yield);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted3.size(), 1);
    auto restricted_node3 = restricted3.at(0);
    // expect all bounds to be unchanged
    EXPECT_EQ(restricted_node3.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());
    EXPECT_EQ(restricted_node3.lon_polygon().bounding_box(), base_set_one.lon_polygon().bounding_box());
}
