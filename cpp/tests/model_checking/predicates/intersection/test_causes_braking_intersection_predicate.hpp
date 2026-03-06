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

    /**
     * With the arguments specified below:
     * the separating line is y=1; cutoff longitude in obstacle ccs is s_cutoff=11 (corrected; see
     * environment-model#140) 11 = s_cutoff = obstacle_front_local + distance_threshold +
     * offset_between_ego_front_and_center where obstacle_front_local = 1.5 (due to length of obstacle set to 3 in
     * predicate_test_setup.cpp) For positive predicate, offset_between_ego_front_and_center approx. eq
     * sqrt(ego_length^2 + ego_width^2) / 2 = 2.5, given that the reference path of the obstacle is straight; For
     * negative predicate, offset_between_ego_front_and_center = min(ego_length, ego_width) / 2 = 1.
     */
    CausesBrakingIntersectionPredicate pos_pred{false, 200, 4, 3, 7, -1, line_sample_dist};
    CausesBrakingIntersectionPredicate neg_pred{true, 200, 4.5, 2, 8.5, -1, line_sample_dist};
};

inline std::ostream &operator<<(std::ostream &os, const reach_flow::sets::BaseSet &baseset) {
    os << "position rect of BaseSet:" << baseset.position_rectangle() << "}";
    return os;
}
