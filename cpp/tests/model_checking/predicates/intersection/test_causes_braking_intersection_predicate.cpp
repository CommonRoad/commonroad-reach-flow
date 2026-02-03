#include "test_causes_braking_intersection_predicate.hpp"

#include "cr_reach_flow/sets/conversion.hpp"

using namespace reach_flow::model_checking::predicates::intersection;

#include <commonroad_cpp/roadNetwork/road_network.h>

#include <gmock/gmock.h>

TEST_F(CausesBrakingIntersectionPredicateTest, Simple_ApproxLineInCartesianCoords) {
    const auto &res_pos_cart =
        pos_pred_cartesian.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                             test_envs.ccs_causes_braking_intersection_simple);
    EXPECT_EQ(res_pos_cart.size(), 1);
    const auto &pos_node = res_pos_cart[0];
    EXPECT_NEAR(pos_node.p_lat_min(), 1, line_sample_dist);
    EXPECT_EQ(pos_node.p_lat_max(), base_set.p_lat_max());
    EXPECT_EQ(pos_node.p_lon_min(), base_set.p_lon_min());
    EXPECT_EQ(pos_node.p_lon_max(), base_set.p_lon_max());
    EXPECT_EQ(pos_node.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(pos_node.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(pos_node.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(pos_node.v_lat_max(), base_set.v_lat_max());

    const auto &res_neg_cart =
        neg_pred_cartesian.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                             test_envs.ccs_causes_braking_intersection_simple);
    EXPECT_EQ(res_neg_cart.size(), 1);
    const auto &neg_node = res_neg_cart[0];
    EXPECT_NEAR(neg_node.p_lat_max(), 1, line_sample_dist);
    EXPECT_EQ(neg_node.p_lat_min(), base_set.p_lat_min());
    EXPECT_EQ(neg_node.p_lon_min(), base_set.p_lon_min());
    EXPECT_EQ(neg_node.p_lon_max(), base_set.p_lon_max());
    EXPECT_EQ(neg_node.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(neg_node.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(neg_node.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(neg_node.v_lat_max(), base_set.v_lat_max());
}

TEST_F(CausesBrakingIntersectionPredicateTest, Curve_TwoParts_ApproxLineInCartesianCoords) {
    const auto &res_pos_cart =
        pos_pred_cartesian.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                             test_envs.ccs_causes_braking_intersection_2parts);
    EXPECT_EQ(res_pos_cart.size(), 1);
    const auto &pos_node = res_pos_cart[0];
    // positional x and y ranges are not tested because calculation of them is not trivial...
    EXPECT_EQ(pos_node.v_lon_min(), base_set_2parts.v_lon_min());
    EXPECT_EQ(pos_node.v_lon_max(), base_set_2parts.v_lon_max());
    EXPECT_EQ(pos_node.v_lat_min(), base_set_2parts.v_lat_min());
    EXPECT_EQ(pos_node.v_lat_max(), base_set_2parts.v_lat_max());

    const auto &res_neg_cart =
        neg_pred_cartesian.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                             test_envs.ccs_causes_braking_intersection_2parts);
    EXPECT_EQ(res_neg_cart.size(), 1);
    const auto &neg_node = res_neg_cart[0];
    EXPECT_EQ(neg_node.p_lat_max(), base_set_2parts.p_lat_max());
    EXPECT_EQ(neg_node.p_lat_min(), base_set_2parts.p_lat_min());
    EXPECT_EQ(neg_node.p_lon_min(), base_set_2parts.p_lon_min());
    EXPECT_EQ(neg_node.p_lon_max(), base_set_2parts.p_lon_max());
    EXPECT_EQ(neg_node.v_lon_min(), base_set_2parts.v_lon_min());
    EXPECT_EQ(neg_node.v_lon_max(), base_set_2parts.v_lon_max());
    EXPECT_EQ(neg_node.v_lat_min(), base_set_2parts.v_lat_min());
    EXPECT_EQ(neg_node.v_lat_max(), base_set_2parts.v_lat_max());
}

TEST_F(CausesBrakingIntersectionPredicateTest, Curve_ThreeParts_ApproxLineInCartesianCoords) {
    const auto &res_pos_cart =
        pos_pred_cartesian.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
                                             test_envs.ccs_causes_braking_intersection_3parts);
    EXPECT_EQ(res_pos_cart.size(), 1);
    const auto &pos_node = res_pos_cart[0];
    EXPECT_NEAR(pos_node.p_lon_min(), 1.5 * std::numbers::sqrt2, line_sample_dist);
    EXPECT_NEAR(pos_node.p_lon_max(), 6.5 * std::numbers::sqrt2, line_sample_dist);
    EXPECT_EQ(pos_node.p_lat_min(), base_set_3parts.p_lat_min());
    EXPECT_NEAR(pos_node.p_lat_max(), base_set_3parts.p_lat_max(), tolerance); // this comes from computation
    EXPECT_EQ(pos_node.v_lon_min(), base_set_3parts.v_lon_min());
    EXPECT_EQ(pos_node.v_lon_max(), base_set_3parts.v_lon_max());
    EXPECT_EQ(pos_node.v_lat_min(), base_set_3parts.v_lat_min());
    EXPECT_EQ(pos_node.v_lat_max(), base_set_3parts.v_lat_max());

    const auto &res_neg_cart =
        neg_pred_cartesian.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
                                             test_envs.ccs_causes_braking_intersection_3parts);
    EXPECT_EQ(res_neg_cart.size(), 2);
    const auto &neg_node_1 = res_neg_cart[0];
    EXPECT_NEAR(neg_node_1.p_lon_max(), 2.5 * std::numbers::sqrt2, line_sample_dist);
    EXPECT_EQ(neg_node_1.p_lat_max(), base_set_3parts.p_lat_max());
    EXPECT_EQ(neg_node_1.p_lat_min(), base_set_3parts.p_lat_min());
    EXPECT_EQ(neg_node_1.p_lon_min(), base_set_3parts.p_lon_min());
    EXPECT_EQ(neg_node_1.v_lon_min(), base_set_3parts.v_lon_min());
    EXPECT_EQ(neg_node_1.v_lon_max(), base_set_3parts.v_lon_max());
    EXPECT_EQ(neg_node_1.v_lat_min(), base_set_3parts.v_lat_min());
    EXPECT_EQ(neg_node_1.v_lat_max(), base_set_3parts.v_lat_max());
    const auto &neg_node_2 = res_neg_cart[1];
    EXPECT_NEAR(neg_node_2.p_lon_min(), 5.5 * std::numbers::sqrt2, line_sample_dist);
    EXPECT_EQ(neg_node_2.p_lat_max(), base_set_3parts.p_lat_max());
    EXPECT_EQ(neg_node_2.p_lat_min(), base_set_3parts.p_lat_min());
    EXPECT_EQ(neg_node_2.p_lon_max(), base_set_3parts.p_lon_max());
    EXPECT_EQ(neg_node_2.v_lon_min(), base_set_3parts.v_lon_min());
    EXPECT_EQ(neg_node_2.v_lon_max(), base_set_3parts.v_lon_max());
    EXPECT_EQ(neg_node_2.v_lat_min(), base_set_3parts.v_lat_min());
    EXPECT_EQ(neg_node_2.v_lat_max(), base_set_3parts.v_lat_max());
}

TEST_F(CausesBrakingIntersectionPredicateTest, Simple_SeparatingLineInOtherCCS) {
    const auto &res_pos_cart =
        pos_pred_ccs.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                       test_envs.ccs_causes_braking_intersection_simple);
    EXPECT_EQ(res_pos_cart.size(), 1);
    const auto &pos_node = res_pos_cart[0];
    EXPECT_NEAR(pos_node.p_lat_min(), 1, line_sample_dist);
    EXPECT_EQ(pos_node.p_lat_max(), base_set.p_lat_max());
    EXPECT_EQ(pos_node.p_lon_min(), base_set.p_lon_min());
    EXPECT_EQ(pos_node.p_lon_max(), base_set.p_lon_max());
    EXPECT_EQ(pos_node.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(pos_node.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(pos_node.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(pos_node.v_lat_max(), base_set.v_lat_max());

    const auto &res_neg_cart =
        neg_pred_ccs.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                       test_envs.ccs_causes_braking_intersection_simple);
    EXPECT_EQ(res_neg_cart.size(), 1);
    const auto &neg_node = res_neg_cart[0];
    EXPECT_NEAR(neg_node.p_lat_max(), 1, line_sample_dist);
    EXPECT_EQ(neg_node.p_lat_min(), base_set.p_lat_min());
    EXPECT_EQ(neg_node.p_lon_min(), base_set.p_lon_min());
    EXPECT_EQ(neg_node.p_lon_max(), base_set.p_lon_max());
    EXPECT_EQ(neg_node.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(neg_node.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(neg_node.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(neg_node.v_lat_max(), base_set.v_lat_max());
}

TEST_F(CausesBrakingIntersectionPredicateTest, Curve_TwoParts_SeparatingLineInOtherCCS) {
    const auto &res_pos_cart =
        pos_pred_ccs.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                       test_envs.ccs_causes_braking_intersection_2parts);
    EXPECT_EQ(res_pos_cart.size(), 1);
    const auto &pos_node = res_pos_cart[0];
    // positional x and y ranges are not tested because calculation of them is not trivial...
    EXPECT_EQ(pos_node.v_lon_min(), base_set_2parts.v_lon_min());
    EXPECT_EQ(pos_node.v_lon_max(), base_set_2parts.v_lon_max());
    EXPECT_EQ(pos_node.v_lat_min(), base_set_2parts.v_lat_min());
    EXPECT_EQ(pos_node.v_lat_max(), base_set_2parts.v_lat_max());

    const auto &res_neg_cart =
        neg_pred_ccs.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                       test_envs.ccs_causes_braking_intersection_2parts);
    EXPECT_EQ(res_neg_cart.size(), 1);
    const auto &neg_node = res_neg_cart[0];
    EXPECT_EQ(neg_node.p_lat_max(), base_set_2parts.p_lat_max());
    EXPECT_EQ(neg_node.p_lat_min(), base_set_2parts.p_lat_min());
    EXPECT_EQ(neg_node.p_lon_min(), base_set_2parts.p_lon_min());
    EXPECT_EQ(neg_node.p_lon_max(), base_set_2parts.p_lon_max());
    EXPECT_EQ(neg_node.v_lon_min(), base_set_2parts.v_lon_min());
    EXPECT_EQ(neg_node.v_lon_max(), base_set_2parts.v_lon_max());
    EXPECT_EQ(neg_node.v_lat_min(), base_set_2parts.v_lat_min());
    EXPECT_EQ(neg_node.v_lat_max(), base_set_2parts.v_lat_max());
}

TEST_F(CausesBrakingIntersectionPredicateTest, Curve_ThreeParts_SeparatingLineInOtherCCS) {
    const auto &res_pos_cart =
        pos_pred_ccs.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
                                       test_envs.ccs_causes_braking_intersection_3parts);
    EXPECT_EQ(res_pos_cart.size(), 1);
    const auto &pos_node = res_pos_cart[0];
    EXPECT_NEAR(pos_node.p_lon_min(), 1.5 * std::numbers::sqrt2, line_sample_dist);
    EXPECT_NEAR(pos_node.p_lon_max(), 6.5 * std::numbers::sqrt2, line_sample_dist);
    EXPECT_EQ(pos_node.p_lat_min(), base_set_3parts.p_lat_min());
    EXPECT_NEAR(pos_node.p_lat_max(), base_set_3parts.p_lat_max(), tolerance); // this comes from computation
    EXPECT_EQ(pos_node.v_lon_min(), base_set_3parts.v_lon_min());
    EXPECT_EQ(pos_node.v_lon_max(), base_set_3parts.v_lon_max());
    EXPECT_EQ(pos_node.v_lat_min(), base_set_3parts.v_lat_min());
    EXPECT_EQ(pos_node.v_lat_max(), base_set_3parts.v_lat_max());

    const auto &res_neg_cart =
        neg_pred_ccs.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
                                       test_envs.ccs_causes_braking_intersection_3parts);
    EXPECT_EQ(res_neg_cart.size(), 2);
    const auto &neg_node_1 = res_neg_cart[0];
    EXPECT_NEAR(neg_node_1.p_lon_max(), 2.5 * std::numbers::sqrt2, line_sample_dist);
    EXPECT_EQ(neg_node_1.p_lat_max(), base_set_3parts.p_lat_max());
    EXPECT_EQ(neg_node_1.p_lat_min(), base_set_3parts.p_lat_min());
    EXPECT_EQ(neg_node_1.p_lon_min(), base_set_3parts.p_lon_min());
    EXPECT_EQ(neg_node_1.v_lon_min(), base_set_3parts.v_lon_min());
    EXPECT_EQ(neg_node_1.v_lon_max(), base_set_3parts.v_lon_max());
    EXPECT_EQ(neg_node_1.v_lat_min(), base_set_3parts.v_lat_min());
    EXPECT_EQ(neg_node_1.v_lat_max(), base_set_3parts.v_lat_max());
    const auto &neg_node_2 = res_neg_cart[1];
    EXPECT_NEAR(neg_node_2.p_lon_min(), 5.5 * std::numbers::sqrt2, line_sample_dist);
    EXPECT_EQ(neg_node_2.p_lat_max(), base_set_3parts.p_lat_max());
    EXPECT_EQ(neg_node_2.p_lat_min(), base_set_3parts.p_lat_min());
    EXPECT_EQ(neg_node_2.p_lon_max(), base_set_3parts.p_lon_max());
    EXPECT_EQ(neg_node_2.v_lon_min(), base_set_3parts.v_lon_min());
    EXPECT_EQ(neg_node_2.v_lon_max(), base_set_3parts.v_lon_max());
    EXPECT_EQ(neg_node_2.v_lat_min(), base_set_3parts.v_lat_min());
    EXPECT_EQ(neg_node_2.v_lat_max(), base_set_3parts.v_lat_max());
}
