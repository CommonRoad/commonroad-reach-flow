#include "test_causes_braking_intersection_predicate.hpp"

#include <gmock/gmock.h>

using namespace reach_flow::model_checking::predicates::intersection;

#include <commonroad_cpp/roadNetwork/road_network.h>

using reach_flow::layers::semantic::regions::Region;

CausesBrakingIntersectionPredicateTest::CausesBrakingIntersectionPredicateTest()
    // : base_set{{0, 0, 20, 5}, {-3, 0, 3, 1}} This is problematic when converting the rectangle to CCS: s_lo = 0,
    // Assertion `idx_slow == idx_fast' failed.
    : base_set{{1, 0, 20, 5}, {-3, 0, 3, 1}} {}

TEST_F(CausesBrakingIntersectionPredicateTest, testest) {
    CausesBrakingIntersectionPredicate pred_pos(false, 100, 2.0, 2.0, 1.0);
    std::cout << "test: no bends" << std::endl;
    std::cout << base_set << std::endl;
    std::cout << "......positive........" << std::endl;
    auto res_pos = pred_pos.restrict_base_set(0, base_set, test_envs.world_intersection_conflict_area,
                                              test_envs.ccs_intersection_conflict_area);
    for (auto s : res_pos) {
        std::cout << s << std::endl;
    }
    std::cout << "......negative........" << std::endl;
    CausesBrakingIntersectionPredicate pred_neg(true, 100, 2.0, 2.0, 1.0);
    auto res_neg = pred_neg.restrict_base_set(0, base_set, test_envs.world_intersection_conflict_area,
                                              test_envs.ccs_intersection_conflict_area);
    for (auto s : res_neg) {
        std::cout << s << std::endl;
    }
}

TEST_F(CausesBrakingIntersectionPredicateTest, two_parts) {
    CausesBrakingIntersectionPredicate pred_pos(false, 100, 2.0, 2.5, 1.0);
    std::cout << "test: 2 parts" << std::endl;
    std::cout << base_set_2parts << std::endl;
    std::cout << "......positive........" << std::endl;
    auto res_pos = pred_pos.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                              test_envs.ccs_causes_braking_intersection_2parts);
    for (auto s : res_pos) {
        std::cout << s << std::endl;
    }
    std::cout << "......negative........" << std::endl;
    CausesBrakingIntersectionPredicate pred_neg(true, 100, 2.0, 2.5, 1.0);
    auto res_neg = pred_neg.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                              test_envs.ccs_causes_braking_intersection_2parts);
    for (auto s : res_neg) {
        std::cout << s << std::endl;
    }
}

TEST_F(CausesBrakingIntersectionPredicateTest, three_parts) {
    CausesBrakingIntersectionPredicate pred_pos(false, 100, 2.0, 2.5, 1.0);
    std::cout << "test: 3 parts" << std::endl;
    std::cout << base_set_3parts << std::endl;
    std::cout << "......positive........" << std::endl;
    auto res_pos = pred_pos.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
                                              test_envs.ccs_causes_braking_intersection_3parts);
    for (auto s : res_pos) {
        std::cout << s << std::endl;
    }
    std::cout << "......negative........" << std::endl;
    CausesBrakingIntersectionPredicate pred_neg(true, 100, 2.0, 2.5, 1.0);
    auto res_neg = pred_neg.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
                                              test_envs.ccs_causes_braking_intersection_3parts);
    for (auto s : res_neg) {
        std::cout << s << std::endl;
    }
}
