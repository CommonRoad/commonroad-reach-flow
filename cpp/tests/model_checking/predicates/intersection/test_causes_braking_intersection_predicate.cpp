#include "test_causes_braking_intersection_predicate.hpp"

#include <gmock/gmock.h>

using namespace reach_flow::model_checking::predicates::intersection;

#include <commonroad_cpp/roadNetwork/road_network.h>

using reach_flow::layers::semantic::regions::Region;

TEST_F(CausesBrakingIntersectionPredicateTest, testest) {
    std::cout << "test: no bends" << std::endl;
    std::cout << base_set << std::endl;
    std::cout << "......positive, cartesian........" << std::endl;
    auto res_pos_cart =
        pos_pred_cartesian.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                             test_envs.ccs_causes_braking_intersection_simple);
    for (auto s : res_pos_cart) {
        std::cout << s.position_rectangle() << std::endl;
    }
    std::cout << "......positive, ccs........" << std::endl;
    auto res_pos_ccs = pos_pred_ccs.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                                      test_envs.ccs_causes_braking_intersection_simple);
    for (auto s : res_pos_ccs) {
        std::cout << s.position_rectangle() << std::endl;
    }
    std::cout << "......negative, cartesian........" << std::endl;
    auto res_neg_cart =
        neg_pred_cartesian.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                             test_envs.ccs_causes_braking_intersection_simple);
    for (auto s : res_neg_cart) {
        std::cout << s.position_rectangle() << std::endl;
    }
    std::cout << "......negative, ccs........" << std::endl;
    auto res_neg_ccs = neg_pred_ccs.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                                      test_envs.ccs_causes_braking_intersection_simple);
    for (auto s : res_neg_ccs) {
        std::cout << s.position_rectangle() << std::endl;
    }
}

TEST_F(CausesBrakingIntersectionPredicateTest, two_parts) {
    std::cout << "test: 2 parts" << std::endl;
    std::cout << base_set_2parts << std::endl;
    std::cout << "......positive, cartesian........" << std::endl;
    auto res_pos_cart =
        pos_pred_cartesian.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                             test_envs.ccs_causes_braking_intersection_2parts);
    for (auto s : res_pos_cart) {
        std::cout << s.position_rectangle() << std::endl;
    }
    std::cout << "......positive, ccs........" << std::endl;
    auto res_pos_ccs =
        pos_pred_ccs.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                       test_envs.ccs_causes_braking_intersection_2parts);
    for (auto s : res_pos_ccs) {
        std::cout << s.position_rectangle() << std::endl;
    }
    std::cout << "......negative, cartesian........" << std::endl;
    auto res_neg_cart =
        neg_pred_cartesian.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                             test_envs.ccs_causes_braking_intersection_2parts);
    for (auto s : res_neg_cart) {
        std::cout << s.position_rectangle() << std::endl;
    }
    std::cout << "......negative, ccs........" << std::endl;
    auto res_neg_ccs =
        neg_pred_ccs.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                       test_envs.ccs_causes_braking_intersection_2parts);
    for (auto s : res_neg_ccs) {
        std::cout << s.position_rectangle() << std::endl;
    }
}

TEST_F(CausesBrakingIntersectionPredicateTest, three_parts) {
    std::cout << "test: 3 parts" << std::endl;
    std::cout << base_set_3parts << std::endl;
    std::cout << "......positive, cartesian........" << std::endl;
    auto res_pos_cart =
        pos_pred_cartesian.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_2parts,
                                             test_envs.ccs_causes_braking_intersection_3parts);
    for (auto s : res_pos_cart) {
        std::cout << s.position_rectangle() << std::endl;
    }
    std::cout << "......positive, ccs........" << std::endl;
    auto res_pos_ccs =
        pos_pred_ccs.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_2parts,
                                       test_envs.ccs_causes_braking_intersection_3parts);
    for (auto s : res_pos_ccs) {
        std::cout << s.position_rectangle() << std::endl;
    }
    std::cout << "......negative, cartesian........" << std::endl;
    auto res_neg_cart =
        neg_pred_cartesian.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_2parts,
                                             test_envs.ccs_causes_braking_intersection_3parts);
    for (auto s : res_neg_cart) {
        std::cout << s.position_rectangle() << std::endl;
    }
    std::cout << "......negative, ccs........" << std::endl;
    auto res_neg_ccs =
        neg_pred_ccs.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_2parts,
                                       test_envs.ccs_causes_braking_intersection_3parts);
    for (auto s : res_neg_ccs) {
        std::cout << s.position_rectangle() << std::endl;
    }
}
