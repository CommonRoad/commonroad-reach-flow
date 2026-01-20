#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/model_checking/predicates/intersection/causes_braking_intersection_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>
#include <numbers>

using namespace reach_flow::model_checking::predicates::intersection;

class CausesBrakingIntersectionPredicateTest : public testing::Test {
  protected:
    TestEnvironments test_envs;

    // base_set{{0, 0, 20, 5}, {-3, 0, 3, 1}} This is problematic when converting the rectangle to CCS: s_lo = 0,
    // Assertion `idx_slow == idx_fast' failed.
    reach_flow::sets::BaseSet base_set{{1, 0, 20, 5}, {-3, 0, 3, 1}};
    reach_flow::sets::BaseSet base_set_2parts{{std::numbers::sqrt2, 0, 7 * std::numbers::sqrt2, 5},
                                              {-std::numbers::sqrt2 / 2, 0, std::numbers::sqrt2 / 2, 1}};
    reach_flow::sets::BaseSet base_set_3parts{{std::numbers::sqrt2, 0, 7 * std::numbers::sqrt2, 5},
                                              {-std::numbers::sqrt2 / 2, 0, std::numbers::sqrt2 / 2, 1}};

    CausesBrakingIntersectionPredicate pos_pred_cartesian{false, 200, 4.5, 9.5, -1, 0.5, true};
    CausesBrakingIntersectionPredicate neg_pred_cartesian{true, 200, 4.5, 9.5, -1, 0.5, true};
    CausesBrakingIntersectionPredicate pos_pred_ccs{false, 200, 4.5, 18.5, -1, 0.5, false};
    CausesBrakingIntersectionPredicate neg_pred_ccs{true, 200, 4.5, 18.5, -1, 0.5, false};
};

inline std::ostream &operator<<(std::ostream &os, const reach_flow::sets::BaseSet &baseset) {
    os << "position rect of BaseSet:" << baseset.position_rectangle() << "}";
    return os;
}
