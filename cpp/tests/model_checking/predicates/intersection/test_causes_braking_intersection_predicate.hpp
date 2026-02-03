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

    reach_flow::sets::BaseSet base_set{{1, 0, 20, 5}, {-3, 0, 3, 1}};
    reach_flow::sets::BaseSet base_set_2parts{{std::numbers::sqrt2, 0, 7 * std::numbers::sqrt2, 5},
                                              {-std::numbers::sqrt2 / 2, 0, std::numbers::sqrt2 / 2, 1}};
    reach_flow::sets::BaseSet base_set_3parts{{std::numbers::sqrt2, 0, 7 * std::numbers::sqrt2, 5},
                                              {-std::numbers::sqrt2 / 2, 0, std::numbers::sqrt2 / 2, 1}};

    static constexpr double line_sample_dist = 0.1;
    static constexpr double tolerance = 1e-5; // less than the default value for eps2 in CLCS

    // the separating line is y=1
    CausesBrakingIntersectionPredicate pos_pred_cartesian{false, 200, 4.5, 9.5, -1, line_sample_dist, true};
    CausesBrakingIntersectionPredicate neg_pred_cartesian{true, 200, 4.5, 9.5, -1, line_sample_dist, true};
    CausesBrakingIntersectionPredicate pos_pred_ccs{false, 200, 4.5, 9.5, -1, line_sample_dist, false};
    CausesBrakingIntersectionPredicate neg_pred_ccs{true, 200, 4.5, 9.5, -1, line_sample_dist, false};
};

inline std::ostream &operator<<(std::ostream &os, const reach_flow::sets::BaseSet &baseset) {
    os << "position rect of BaseSet:" << baseset.position_rectangle() << "}";
    return os;
}
