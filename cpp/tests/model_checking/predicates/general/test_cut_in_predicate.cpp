#include "test_cut_in_predicate.hpp"

#include <commonroad_cpp/roadNetwork/road_network.h>

using namespace reach_flow::model_checking::predicates::general;

using reach_flow::layers::semantic::regions::Region;
using reach_flow::sets::BaseSet;
using reach_flow::sets::Polygon;

CutInPredicateTest::CutInPredicateTest()
    : positive_pred_cutting(std::make_unique<CutInPredicate>(false, TestEnvironments::cut_in_id_obs_cutting)),
      negative_pred_cutting(std::make_unique<CutInPredicate>(true, TestEnvironments::cut_in_id_obs_cutting)),
      positive_pred_not_cutting(std::make_unique<CutInPredicate>(false, TestEnvironments::cut_in_id_obs_not_cutting)),
      negative_pred_not_cutting(std::make_unique<CutInPredicate>(true, TestEnvironments::cut_in_id_obs_not_cutting)),
      base_set{{12, 0, 18, 5}, {0, 0, 4, 1}},
      region(std::make_shared<Region>(
          Region{{{TestEnvironments::cut_in_id_l,
                   test_envs.world_two->getRoadNetwork()->findLaneletById(TestEnvironments::cut_in_id_l)},
                  {TestEnvironments::cut_in_id_r,
                   test_envs.world_two->getRoadNetwork()->findLaneletById(TestEnvironments::cut_in_id_r)}},
                 polygon_type{{{1, 2}, {3, 2}, {3, 4}, {1, 4}}}})) {}

TEST_F(CutInPredicateTest, Positive) {
    auto restricted = positive_pred_not_cutting->restrict_base_set(
        TestEnvironments::time_step, base_set, test_envs.world_cut_in, test_envs.ccs_cut_in, region);
    EXPECT_TRUE(restricted.empty());

    auto restricted2 = positive_pred_cutting->restrict_base_set(TestEnvironments::time_step, base_set,
                                                                test_envs.world_cut_in, test_envs.ccs_cut_in, region);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted2.size(), 1);
    const auto &restricted_node = restricted2.at(0);
    EXPECT_EQ(restricted_node.position_rectangle(), reach_flow::sets::Rectangle(12, 2, 18, 4));
    // Velocities should be unchanged
    EXPECT_EQ(restricted_node.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(restricted_node.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(restricted_node.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(restricted_node.v_lat_max(), base_set.v_lat_max());
}

TEST_F(CutInPredicateTest, Negative) {
    auto restricted = negative_pred_not_cutting->restrict_base_set(
        TestEnvironments::time_step, base_set, test_envs.world_cut_in, test_envs.ccs_cut_in, region);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    const auto &restricted_node = restricted.at(0);
    // Restricted node should be unchanged
    EXPECT_EQ(restricted_node.position_rectangle(), base_set.position_rectangle());
    EXPECT_EQ(restricted_node.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(restricted_node.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(restricted_node.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(restricted_node.v_lat_max(), base_set.v_lat_max());

    auto restricted2 = negative_pred_cutting->restrict_base_set(TestEnvironments::time_step, base_set,
                                                                test_envs.world_cut_in, test_envs.ccs_cut_in, region);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted2.size(), 1);
    const auto &restricted_node2 = restricted2.at(0);
    EXPECT_EQ(restricted_node2.position_rectangle(), reach_flow::sets::Rectangle(12, 0, 18, 2));
    // Velocities should be unchanged
    EXPECT_EQ(restricted_node2.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(restricted_node2.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(restricted_node2.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(restricted_node2.v_lat_max(), base_set.v_lat_max());
}
