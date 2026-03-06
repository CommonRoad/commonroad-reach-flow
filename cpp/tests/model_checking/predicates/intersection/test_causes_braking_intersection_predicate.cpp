#include "test_causes_braking_intersection_predicate.hpp"

#include "cr_reach_flow/sets/conversion.hpp"

using namespace reach_flow::model_checking::predicates::intersection;

#include <commonroad_cpp/roadNetwork/road_network.h>

#include <gmock/gmock.h>

TEST_F(CausesBrakingIntersectionPredicateTest, ObstacleNotBrakingHard_PositivePredicateReturnsEmptySet) {
    // under the modified acceleration threshold, obstacle is not considered to be braking hard
    CausesBrakingIntersectionPredicate pos_pred_a_threshold_mod{false, 200, 4.5, 2, 9.5, -10, line_sample_dist};
    const auto &res_simple =
        pos_pred_a_threshold_mod.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                                   test_envs.ccs_causes_braking_intersection_simple);
    const auto &res_2parts = pos_pred_a_threshold_mod.restrict_base_set(
        0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
        test_envs.ccs_causes_braking_intersection_2parts);
    const auto &res_3parts = pos_pred_a_threshold_mod.restrict_base_set(
        0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
        test_envs.ccs_causes_braking_intersection_3parts);
    EXPECT_EQ(res_simple.size(), 0);
    EXPECT_EQ(res_2parts.size(), 0);
    EXPECT_EQ(res_3parts.size(), 0);
}

TEST_F(CausesBrakingIntersectionPredicateTest, ObstacleNotBrakingHard_NegativePredicateReturnsWholeSet) {
    // under the modified acceleration threshold, obstacle is not considered to be braking hard
    CausesBrakingIntersectionPredicate neg_pred_a_threshold_mod{true, 200, 4.5, 2, 9.5, -10, line_sample_dist};
    const auto &res_simple =
        neg_pred_a_threshold_mod.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                                   test_envs.ccs_causes_braking_intersection_simple);
    const auto &res_2parts = neg_pred_a_threshold_mod.restrict_base_set(
        0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
        test_envs.ccs_causes_braking_intersection_2parts);
    const auto &res_3parts = neg_pred_a_threshold_mod.restrict_base_set(
        0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
        test_envs.ccs_causes_braking_intersection_3parts);
    EXPECT_EQ(res_simple.size(), 1);
    const auto &node_simple = res_simple[0];
    EXPECT_EQ(node_simple.p_lat_min(), base_set.p_lat_min());
    EXPECT_EQ(node_simple.p_lat_max(), base_set.p_lat_max());
    EXPECT_EQ(node_simple.p_lon_min(), base_set.p_lon_min());
    EXPECT_EQ(node_simple.p_lon_max(), base_set.p_lon_max());
    EXPECT_EQ(node_simple.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(node_simple.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(node_simple.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(node_simple.v_lat_max(), base_set.v_lat_max());

    EXPECT_EQ(res_2parts.size(), 1);
    const auto &node_2parts = res_2parts[0];
    EXPECT_EQ(node_2parts.p_lat_min(), base_set_2parts.p_lat_min());
    EXPECT_EQ(node_2parts.p_lat_max(), base_set_2parts.p_lat_max());
    EXPECT_EQ(node_2parts.p_lon_min(), base_set_2parts.p_lon_min());
    EXPECT_EQ(node_2parts.p_lon_max(), base_set_2parts.p_lon_max());
    EXPECT_EQ(node_2parts.v_lon_min(), base_set_2parts.v_lon_min());
    EXPECT_EQ(node_2parts.v_lon_max(), base_set_2parts.v_lon_max());
    EXPECT_EQ(node_2parts.v_lat_min(), base_set_2parts.v_lat_min());
    EXPECT_EQ(node_2parts.v_lat_max(), base_set_2parts.v_lat_max());

    EXPECT_EQ(res_3parts.size(), 1);
    const auto &node_3parts = res_3parts[0];
    EXPECT_EQ(node_3parts.p_lat_min(), base_set_3parts.p_lat_min());
    EXPECT_EQ(node_3parts.p_lat_max(), base_set_3parts.p_lat_max());
    EXPECT_EQ(node_3parts.p_lon_min(), base_set_3parts.p_lon_min());
    EXPECT_EQ(node_3parts.p_lon_max(), base_set_3parts.p_lon_max());
    EXPECT_EQ(node_3parts.v_lon_min(), base_set_3parts.v_lon_min());
    EXPECT_EQ(node_3parts.v_lon_max(), base_set_3parts.v_lon_max());
    EXPECT_EQ(node_3parts.v_lat_min(), base_set_3parts.v_lat_min());
    EXPECT_EQ(node_3parts.v_lat_max(), base_set_3parts.v_lat_max());
}

TEST_F(CausesBrakingIntersectionPredicateTest, BaseSetFarFromObstacle_PositivePredicateReturnsEmptySet) {
    // under the modified distance threshold, the whole set lies on the far side of the separating line
    CausesBrakingIntersectionPredicate pos_pred_d_threshold_mod{false, 200, 4, 3, 1, -1, line_sample_dist};
    const auto &res_simple =
        pos_pred_d_threshold_mod.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                                   test_envs.ccs_causes_braking_intersection_simple);
    const auto &res_2parts = pos_pred_d_threshold_mod.restrict_base_set(
        0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
        test_envs.ccs_causes_braking_intersection_2parts);
    const auto &res_3parts = pos_pred_d_threshold_mod.restrict_base_set(
        0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
        test_envs.ccs_causes_braking_intersection_3parts);
    EXPECT_EQ(res_simple.size(), 0);
    EXPECT_EQ(res_2parts.size(), 0);
    EXPECT_EQ(res_3parts.size(), 0);
}

TEST_F(CausesBrakingIntersectionPredicateTest, BaseSetFarFromObstacle_NegativePredicateReturnsWholeSet) {
    // under the modified distance threshold, the whole set lies on the far side of the separating line
    CausesBrakingIntersectionPredicate neg_pred_a_threshold_mod{true, 200, 4.5, 2, 1, -1, line_sample_dist};
    const auto &res_simple =
        neg_pred_a_threshold_mod.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                                   test_envs.ccs_causes_braking_intersection_simple);
    const auto &res_2parts = neg_pred_a_threshold_mod.restrict_base_set(
        0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
        test_envs.ccs_causes_braking_intersection_2parts);
    const auto &res_3parts = neg_pred_a_threshold_mod.restrict_base_set(
        0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
        test_envs.ccs_causes_braking_intersection_3parts);
    EXPECT_EQ(res_simple.size(), 1);
    const auto &node_simple = res_simple[0];
    EXPECT_EQ(node_simple.p_lat_min(), base_set.p_lat_min());
    EXPECT_EQ(node_simple.p_lat_max(), base_set.p_lat_max());
    EXPECT_EQ(node_simple.p_lon_min(), base_set.p_lon_min());
    EXPECT_EQ(node_simple.p_lon_max(), base_set.p_lon_max());
    EXPECT_EQ(node_simple.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(node_simple.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(node_simple.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(node_simple.v_lat_max(), base_set.v_lat_max());

    EXPECT_EQ(res_2parts.size(), 1);
    const auto &node_2parts = res_2parts[0];
    EXPECT_EQ(node_2parts.p_lat_min(), base_set_2parts.p_lat_min());
    EXPECT_EQ(node_2parts.p_lat_max(), base_set_2parts.p_lat_max());
    EXPECT_EQ(node_2parts.p_lon_min(), base_set_2parts.p_lon_min());
    EXPECT_EQ(node_2parts.p_lon_max(), base_set_2parts.p_lon_max());
    EXPECT_EQ(node_2parts.v_lon_min(), base_set_2parts.v_lon_min());
    EXPECT_EQ(node_2parts.v_lon_max(), base_set_2parts.v_lon_max());
    EXPECT_EQ(node_2parts.v_lat_min(), base_set_2parts.v_lat_min());
    EXPECT_EQ(node_2parts.v_lat_max(), base_set_2parts.v_lat_max());

    EXPECT_EQ(res_3parts.size(), 1);
    const auto &node_3parts = res_3parts[0];
    EXPECT_EQ(node_3parts.p_lat_min(), base_set_3parts.p_lat_min());
    EXPECT_EQ(node_3parts.p_lat_max(), base_set_3parts.p_lat_max());
    EXPECT_EQ(node_3parts.p_lon_min(), base_set_3parts.p_lon_min());
    EXPECT_EQ(node_3parts.p_lon_max(), base_set_3parts.p_lon_max());
    EXPECT_EQ(node_3parts.v_lon_min(), base_set_3parts.v_lon_min());
    EXPECT_EQ(node_3parts.v_lon_max(), base_set_3parts.v_lon_max());
    EXPECT_EQ(node_3parts.v_lat_min(), base_set_3parts.v_lat_min());
    EXPECT_EQ(node_3parts.v_lat_max(), base_set_3parts.v_lat_max());
}

TEST_F(CausesBrakingIntersectionPredicateTest, BaseSetNearObstacle_PositivePredicateReturnsWholeSet) {
    // under the modified distance threshold, the whole set lies on the near side of the separating line
    CausesBrakingIntersectionPredicate pos_pred_a_threshold_mod{false, 200, 4, 3, 20, -1, line_sample_dist};
    const auto &res_simple =
        pos_pred_a_threshold_mod.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                                   test_envs.ccs_causes_braking_intersection_simple);
    const auto &res_2parts = pos_pred_a_threshold_mod.restrict_base_set(
        0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
        test_envs.ccs_causes_braking_intersection_2parts);
    const auto &res_3parts = pos_pred_a_threshold_mod.restrict_base_set(
        0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
        test_envs.ccs_causes_braking_intersection_3parts);
    EXPECT_EQ(res_simple.size(), 1);
    const auto &node_simple = res_simple[0];
    EXPECT_EQ(node_simple.p_lat_min(), base_set.p_lat_min());
    EXPECT_EQ(node_simple.p_lat_max(), base_set.p_lat_max());
    EXPECT_EQ(node_simple.p_lon_min(), base_set.p_lon_min());
    EXPECT_EQ(node_simple.p_lon_max(), base_set.p_lon_max());
    EXPECT_EQ(node_simple.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(node_simple.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(node_simple.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(node_simple.v_lat_max(), base_set.v_lat_max());

    EXPECT_EQ(res_2parts.size(), 1);
    const auto &node_2parts = res_2parts[0];
    EXPECT_EQ(node_2parts.p_lat_min(), base_set_2parts.p_lat_min());
    EXPECT_EQ(node_2parts.p_lat_max(), base_set_2parts.p_lat_max());
    EXPECT_EQ(node_2parts.p_lon_min(), base_set_2parts.p_lon_min());
    EXPECT_EQ(node_2parts.p_lon_max(), base_set_2parts.p_lon_max());
    EXPECT_EQ(node_2parts.v_lon_min(), base_set_2parts.v_lon_min());
    EXPECT_EQ(node_2parts.v_lon_max(), base_set_2parts.v_lon_max());
    EXPECT_EQ(node_2parts.v_lat_min(), base_set_2parts.v_lat_min());
    EXPECT_EQ(node_2parts.v_lat_max(), base_set_2parts.v_lat_max());

    EXPECT_EQ(res_3parts.size(), 1);
    const auto &node_3parts = res_3parts[0];
    EXPECT_EQ(node_3parts.p_lat_min(), base_set_3parts.p_lat_min());
    EXPECT_EQ(node_3parts.p_lat_max(), base_set_3parts.p_lat_max());
    EXPECT_EQ(node_3parts.p_lon_min(), base_set_3parts.p_lon_min());
    EXPECT_EQ(node_3parts.p_lon_max(), base_set_3parts.p_lon_max());
    EXPECT_EQ(node_3parts.v_lon_min(), base_set_3parts.v_lon_min());
    EXPECT_EQ(node_3parts.v_lon_max(), base_set_3parts.v_lon_max());
    EXPECT_EQ(node_3parts.v_lat_min(), base_set_3parts.v_lat_min());
    EXPECT_EQ(node_3parts.v_lat_max(), base_set_3parts.v_lat_max());
}

TEST_F(CausesBrakingIntersectionPredicateTest, BaseSetNearObstacle_NegativePredicateReturnsEmptySet) {
    // under the modified distance threshold, the whole set lies on the near side of the separating line
    CausesBrakingIntersectionPredicate neg_pred_d_threshold_mod{true, 200, 4.5, 2, 20, -1, line_sample_dist};
    const auto &res_simple =
        neg_pred_d_threshold_mod.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                                   test_envs.ccs_causes_braking_intersection_simple);
    const auto &res_2parts = neg_pred_d_threshold_mod.restrict_base_set(
        0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
        test_envs.ccs_causes_braking_intersection_2parts);
    const auto &res_3parts = neg_pred_d_threshold_mod.restrict_base_set(
        0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
        test_envs.ccs_causes_braking_intersection_3parts);
    EXPECT_EQ(res_simple.size(), 0);
    EXPECT_EQ(res_2parts.size(), 0);
    EXPECT_EQ(res_3parts.size(), 0);
}

TEST_F(CausesBrakingIntersectionPredicateTest, Simple_Positive) {
    const auto &res_pos = pos_pred.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                                     test_envs.ccs_causes_braking_intersection_simple);
    EXPECT_EQ(res_pos.size(), 1);
    const auto &pos_node = res_pos[0];
    EXPECT_NEAR(pos_node.p_lat_min(), 1, line_sample_dist);
    EXPECT_EQ(pos_node.p_lat_max(), base_set.p_lat_max());
    EXPECT_EQ(pos_node.p_lon_min(), base_set.p_lon_min());
    EXPECT_EQ(pos_node.p_lon_max(), base_set.p_lon_max());
    EXPECT_EQ(pos_node.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(pos_node.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(pos_node.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(pos_node.v_lat_max(), base_set.v_lat_max());
}

TEST_F(CausesBrakingIntersectionPredicateTest, Simple_Negative) {
    const auto &res_neg = neg_pred.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                                     test_envs.ccs_causes_braking_intersection_simple);
    EXPECT_EQ(res_neg.size(), 1);
    const auto &neg_node = res_neg[0];
    EXPECT_NEAR(neg_node.p_lat_max(), 1, line_sample_dist);
    EXPECT_EQ(neg_node.p_lat_min(), base_set.p_lat_min());
    EXPECT_EQ(neg_node.p_lon_min(), base_set.p_lon_min());
    EXPECT_EQ(neg_node.p_lon_max(), base_set.p_lon_max());
    EXPECT_EQ(neg_node.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(neg_node.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(neg_node.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(neg_node.v_lat_max(), base_set.v_lat_max());
}

TEST_F(CausesBrakingIntersectionPredicateTest, Curve_TwoParts_Positive) {
    const auto &res_pos =
        pos_pred.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                   test_envs.ccs_causes_braking_intersection_2parts);
    EXPECT_EQ(res_pos.size(), 1);
    const auto &pos_node = res_pos[0];
    // positional x and y ranges are not tested because calculation of them is not trivial...
    EXPECT_EQ(pos_node.v_lon_min(), base_set_2parts.v_lon_min());
    EXPECT_EQ(pos_node.v_lon_max(), base_set_2parts.v_lon_max());
    EXPECT_EQ(pos_node.v_lat_min(), base_set_2parts.v_lat_min());
    EXPECT_EQ(pos_node.v_lat_max(), base_set_2parts.v_lat_max());
}

TEST_F(CausesBrakingIntersectionPredicateTest, Curve_TwoParts_Negative) {
    const auto &res_neg =
        neg_pred.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                   test_envs.ccs_causes_braking_intersection_2parts);
    EXPECT_EQ(res_neg.size(), 1);
    const auto &neg_node = res_neg[0];
    EXPECT_EQ(neg_node.p_lat_max(), base_set_2parts.p_lat_max());
    EXPECT_EQ(neg_node.p_lat_min(), base_set_2parts.p_lat_min());
    EXPECT_EQ(neg_node.p_lon_min(), base_set_2parts.p_lon_min());
    EXPECT_EQ(neg_node.p_lon_max(), base_set_2parts.p_lon_max());
    EXPECT_EQ(neg_node.v_lon_min(), base_set_2parts.v_lon_min());
    EXPECT_EQ(neg_node.v_lon_max(), base_set_2parts.v_lon_max());
    EXPECT_EQ(neg_node.v_lat_min(), base_set_2parts.v_lat_min());
    EXPECT_EQ(neg_node.v_lat_max(), base_set_2parts.v_lat_max());
}

TEST_F(CausesBrakingIntersectionPredicateTest, Curve_ThreeParts_Positive) {
    const auto &res_pos =
        pos_pred.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
                                   test_envs.ccs_causes_braking_intersection_3parts);
    EXPECT_EQ(res_pos.size(), 1);
    const auto &pos_node = res_pos[0];
    EXPECT_NEAR(pos_node.p_lon_min(), 1.5 * std::numbers::sqrt2, line_sample_dist);
    EXPECT_NEAR(pos_node.p_lon_max(), 6.5 * std::numbers::sqrt2, line_sample_dist);
    EXPECT_EQ(pos_node.p_lat_min(), base_set_3parts.p_lat_min());
    EXPECT_NEAR(pos_node.p_lat_max(), base_set_3parts.p_lat_max(), tolerance); // this comes from computation
    EXPECT_EQ(pos_node.v_lon_min(), base_set_3parts.v_lon_min());
    EXPECT_EQ(pos_node.v_lon_max(), base_set_3parts.v_lon_max());
    EXPECT_EQ(pos_node.v_lat_min(), base_set_3parts.v_lat_min());
    EXPECT_EQ(pos_node.v_lat_max(), base_set_3parts.v_lat_max());
}

TEST_F(CausesBrakingIntersectionPredicateTest, Curve_ThreeParts_Negative) {
    const auto &res_neg =
        neg_pred.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
                                   test_envs.ccs_causes_braking_intersection_3parts);
    EXPECT_EQ(res_neg.size(), 2);
    const auto &neg_node_1 = res_neg[0];
    EXPECT_NEAR(neg_node_1.p_lon_max(), 2.5 * std::numbers::sqrt2, line_sample_dist);
    EXPECT_EQ(neg_node_1.p_lat_max(), base_set_3parts.p_lat_max());
    EXPECT_EQ(neg_node_1.p_lat_min(), base_set_3parts.p_lat_min());
    EXPECT_EQ(neg_node_1.p_lon_min(), base_set_3parts.p_lon_min());
    EXPECT_EQ(neg_node_1.v_lon_min(), base_set_3parts.v_lon_min());
    EXPECT_EQ(neg_node_1.v_lon_max(), base_set_3parts.v_lon_max());
    EXPECT_EQ(neg_node_1.v_lat_min(), base_set_3parts.v_lat_min());
    EXPECT_EQ(neg_node_1.v_lat_max(), base_set_3parts.v_lat_max());
    const auto &neg_node_2 = res_neg[1];
    EXPECT_NEAR(neg_node_2.p_lon_min(), 5.5 * std::numbers::sqrt2, line_sample_dist);
    EXPECT_EQ(neg_node_2.p_lat_max(), base_set_3parts.p_lat_max());
    EXPECT_EQ(neg_node_2.p_lat_min(), base_set_3parts.p_lat_min());
    EXPECT_EQ(neg_node_2.p_lon_max(), base_set_3parts.p_lon_max());
    EXPECT_EQ(neg_node_2.v_lon_min(), base_set_3parts.v_lon_min());
    EXPECT_EQ(neg_node_2.v_lon_max(), base_set_3parts.v_lon_max());
    EXPECT_EQ(neg_node_2.v_lat_min(), base_set_3parts.v_lat_min());
    EXPECT_EQ(neg_node_2.v_lat_max(), base_set_3parts.v_lat_max());
}
