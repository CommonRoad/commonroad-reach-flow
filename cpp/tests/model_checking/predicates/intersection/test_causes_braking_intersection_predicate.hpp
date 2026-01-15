#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/model_checking/predicates/intersection/causes_braking_intersection_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>
#include <numbers>

using namespace reach_flow::model_checking::predicates::intersection;

class CausesBrakingIntersectionPredicateTest : public testing::Test {
  protected:
    CausesBrakingIntersectionPredicateTest();

    TestEnvironments test_envs;

    reach_flow::sets::BaseSet base_set{{0, 0, 30, 5}, {-3, 0, 3, 1}};
    reach_flow::sets::BaseSet base_set_2parts{{std::numbers::sqrt2, 0, 7 * std::numbers::sqrt2, 5},
                                              {-std::numbers::sqrt2 / 2, 0, std::numbers::sqrt2 / 2, 1}};
    reach_flow::sets::BaseSet base_set_3parts{{std::numbers::sqrt2, 0, 7 * std::numbers::sqrt2, 5},
                                              {-std::numbers::sqrt2 / 2, 0, std::numbers::sqrt2 / 2, 1}};

    CausesBrakingIntersectionPredicate pos_pred_cartesian{false, 100, 4.5, 15.0, -1, 0.5, true};
    CausesBrakingIntersectionPredicate neg_pred_cartesian{true, 100, 4.5, 15.0, -1, 0.5, true};
    CausesBrakingIntersectionPredicate pos_pred_ccs{false, 100, 4.5, 15.0, -1, 0.5, false};
    CausesBrakingIntersectionPredicate neg_pred_ccs{true, 100, 4.5, 15.0, -1, 0.5, false};
};

inline std::ostream &operator<<(std::ostream &os, const reach_flow::sets::BaseSet &baseset) {
    os << "position rect of BaseSet:" << baseset.position_rectangle() << "}";
    return os;
}
