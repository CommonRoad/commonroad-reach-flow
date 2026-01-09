#include "test_ego_in_intersection_conflict_area_of_predicate.hpp"

#include <commonroad_cpp/roadNetwork/road_network.h>

using namespace reach_flow::model_checking::predicates::position;
using reach_flow::layers::semantic::regions::Region;

using reach_flow::sets::BaseSet;

EgoInIntersectionConflictAreaOfPredicateTest::EgoInIntersectionConflictAreaOfPredicateTest()
    : positive_pred(std::make_unique<EgoInIntersectionConflictAreaOfPredicate>(
          false, TestEnvironments::intersection_conflict_area_id_obstacle)),
      negative_pred(std::make_unique<EgoInIntersectionConflictAreaOfPredicate>(
          true, TestEnvironments::intersection_conflict_area_id_obstacle)),
      base_set_one{{0, 0, 30, 5}, {-3, 0, 3, 1}},
      region(std::make_shared<Region>(Region{
          {{TestEnvironments::intersection_conflict_area_id_ego_lane,
            test_envs.world_intersection_conflict_area->getRoadNetwork()->findLaneletById(
                TestEnvironments::intersection_conflict_area_id_ego_lane)}},
          polygon_type{{{1, 2}, {3, 2}, {3, 4}, {1, 4}}} // polygon irrelevant
      })) {}

TEST_F(EgoInIntersectionConflictAreaOfPredicateTest, Positive) {
    auto restricted = positive_pred->restrict_base_set(TestEnvironments::time_step, base_set_one,
                                                       test_envs.world_intersection_conflict_area,
                                                       test_envs.ccs_intersection_conflict_area, region);

    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    auto restricted_node = restricted.at(0);

    double expected_p_lon_min = 10.0;
    double expected_p_lon_max = 14.0;
    double expected_p_lat_min = -2.0;
    double expected_p_lat_max = 2.0;

    EXPECT_NEAR(restricted_node.p_lon_min(), expected_p_lon_min, tolerance);
    EXPECT_NEAR(restricted_node.p_lon_max(), expected_p_lon_max, tolerance);
    EXPECT_NEAR(restricted_node.p_lat_min(), expected_p_lat_min, tolerance);
    EXPECT_NEAR(restricted_node.p_lat_max(), expected_p_lat_max, tolerance);

    // expect other bounds to be unchanged
    EXPECT_EQ(restricted_node.v_lon_min(), base_set_one.v_lon_min());
    EXPECT_EQ(restricted_node.v_lon_max(), base_set_one.v_lon_max());
    EXPECT_EQ(restricted_node.v_lat_min(), base_set_one.v_lat_min());
    EXPECT_EQ(restricted_node.v_lat_max(), base_set_one.v_lat_max());
}

TEST_F(EgoInIntersectionConflictAreaOfPredicateTest, Negative) {
    auto restricted = negative_pred->restrict_base_set(TestEnvironments::time_step, base_set_one,
                                                       test_envs.world_intersection_conflict_area,
                                                       test_envs.ccs_intersection_conflict_area, region);

    // Splitting is necessary for this predicate
    ASSERT_EQ(restricted.size(), 4);
    auto restricted_node = restricted.at(0);

    double expected_p_lon_max = 10.0;
    EXPECT_NEAR(restricted_node.p_lon_max(), expected_p_lon_max, tolerance);

    // expect other bounds to be unchanged
    EXPECT_EQ(restricted_node.p_lon_min(), base_set_one.p_lon_min());
    EXPECT_EQ(restricted_node.v_lon_min(), base_set_one.v_lon_min());
    EXPECT_EQ(restricted_node.v_lon_max(), base_set_one.v_lon_max());
    EXPECT_EQ(restricted_node.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());

    auto restricted_node2 = restricted.at(1);

    double expected_p_lon_min = 14.0;
    EXPECT_NEAR(restricted_node2.p_lon_min(), expected_p_lon_min, tolerance);

    // expect other bounds to be unchanged
    EXPECT_EQ(restricted_node2.p_lon_max(), base_set_one.p_lon_max());
    EXPECT_EQ(restricted_node2.v_lon_min(), base_set_one.v_lon_min());
    EXPECT_EQ(restricted_node2.v_lon_max(), base_set_one.v_lon_max());
    EXPECT_EQ(restricted_node2.lat_polygon().bounding_box(), base_set_one.lat_polygon().bounding_box());

    auto restricted_node3 = restricted.at(2);

    double expected_p_lat_max = -2.0;
    EXPECT_NEAR(restricted_node3.p_lon_max(), expected_p_lon_min, tolerance);
    EXPECT_NEAR(restricted_node3.p_lon_min(), expected_p_lon_max, tolerance);
    EXPECT_NEAR(restricted_node3.p_lat_max(), expected_p_lat_max, tolerance);

    // expect other bounds to be unchanged
    EXPECT_EQ(restricted_node3.v_lon_min(), base_set_one.v_lon_min());
    EXPECT_EQ(restricted_node3.v_lon_max(), base_set_one.v_lon_max());
    EXPECT_EQ(restricted_node3.v_lat_min(), base_set_one.v_lat_min());
    EXPECT_EQ(restricted_node3.v_lat_max(), base_set_one.v_lat_max());
    EXPECT_EQ(restricted_node3.p_lat_min(), base_set_one.p_lat_min());

    auto restricted_node4 = restricted.at(3);

    double expected_p_lat_min = 2.0;
    EXPECT_NEAR(restricted_node4.p_lon_max(), expected_p_lon_min, tolerance);
    EXPECT_NEAR(restricted_node4.p_lon_min(), expected_p_lon_max, tolerance);
    EXPECT_NEAR(restricted_node4.p_lat_min(), expected_p_lat_min, tolerance);

    // expect other bounds to be unchanged
    EXPECT_EQ(restricted_node4.v_lon_min(), base_set_one.v_lon_min());
    EXPECT_EQ(restricted_node4.v_lon_max(), base_set_one.v_lon_max());
    EXPECT_EQ(restricted_node4.v_lat_min(), base_set_one.v_lat_min());
    EXPECT_EQ(restricted_node4.v_lat_max(), base_set_one.v_lat_max());
    EXPECT_EQ(restricted_node4.p_lat_max(), base_set_one.p_lat_max());
}
