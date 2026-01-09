#include "test_in_intersection_conflict_area_of_ego_predicate.hpp"

#include <commonroad_cpp/roadNetwork/road_network.h>

using namespace reach_flow::model_checking::predicates::position;
using reach_flow::layers::semantic::regions::Region;

using reach_flow::sets::BaseSet;

InIntersectionConflictAreaOfEgoPredicateTest::InIntersectionConflictAreaOfEgoPredicateTest()
    : route_lanelet_ids{TestEnvironments::intersection_conflict_area_id_ego_lane},
      positive_pred_no_intersection(std::make_unique<InIntersectionConflictAreaOfEgoPredicate>(
          false, TestEnvironments::intersection_conflict_area_id_obstacle, route_lanelet_ids)),
      negative_pred_no_intersection(std::make_unique<InIntersectionConflictAreaOfEgoPredicate>(
          true, TestEnvironments::intersection_conflict_area_id_obstacle, route_lanelet_ids)),
      positive_pred_with_intersection(std::make_unique<InIntersectionConflictAreaOfEgoPredicate>(
          false, TestEnvironments::intersection_conflict_area_id_obstacle_intersecting, route_lanelet_ids)),
      negative_pred_with_intersection(std::make_unique<InIntersectionConflictAreaOfEgoPredicate>(
          true, TestEnvironments::intersection_conflict_area_id_obstacle_intersecting, route_lanelet_ids)),
      base_set_one{{0, 0, 30, 5}, {-3, 0, 3, 1}} {}

TEST_F(InIntersectionConflictAreaOfEgoPredicateTest, Positive) {
    auto restricted = positive_pred_no_intersection->restrict_base_set(TestEnvironments::time_step, base_set_one,
                                                                       test_envs.world_intersection_conflict_area,
                                                                       test_envs.ccs_intersection_conflict_area);
    EXPECT_TRUE(restricted.empty());

    auto restricted2 = positive_pred_with_intersection->restrict_base_set(TestEnvironments::time_step, base_set_one,
                                                                          test_envs.world_intersection_conflict_area,
                                                                          test_envs.ccs_intersection_conflict_area);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted2.size(), 1);
    auto restricted_node2 = restricted2.at(0);
    // expect all bounds to be unchanged
    EXPECT_EQ(restricted_node2.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());
    EXPECT_EQ(restricted_node2.lon_polygon().bounding_box(), base_set_one.lon_polygon().bounding_box());
}

TEST_F(InIntersectionConflictAreaOfEgoPredicateTest, Negative) {
    auto restricted = negative_pred_no_intersection->restrict_base_set(TestEnvironments::time_step, base_set_one,
                                                                       test_envs.world_intersection_conflict_area,
                                                                       test_envs.ccs_intersection_conflict_area);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    auto restricted_node = restricted.at(0);
    // expect all bounds to be unchanged
    EXPECT_EQ(restricted_node.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());
    EXPECT_EQ(restricted_node.lon_polygon().bounding_box(), base_set_one.lon_polygon().bounding_box());

    auto restricted2 = negative_pred_with_intersection->restrict_base_set(TestEnvironments::time_step, base_set_one,
                                                                          test_envs.world_intersection_conflict_area,
                                                                          test_envs.ccs_intersection_conflict_area);
    EXPECT_TRUE(restricted2.empty());
}
