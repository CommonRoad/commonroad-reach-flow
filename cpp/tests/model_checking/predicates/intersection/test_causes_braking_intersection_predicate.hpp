#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/model_checking/predicates/intersection/causes_braking_intersection_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>
#include <numbers>

class CausesBrakingIntersectionPredicateTest : public testing::Test {
  protected:
    CausesBrakingIntersectionPredicateTest();

    TestEnvironments test_envs;

    reach_flow::sets::BaseSet base_set{{0, 0, 30, 5}, {-3, 0, 3, 1}};
    reach_flow::sets::BaseSet base_set_2parts{{std::numbers::sqrt2, 0, 7 * std::numbers::sqrt2, 5},
                                              {-std::numbers::sqrt2 / 2, 0, std::numbers::sqrt2 / 2, 1}};
    reach_flow::sets::BaseSet base_set_3parts{{std::numbers::sqrt2, 0, 7 * std::numbers::sqrt2, 5},
                                              {-std::numbers::sqrt2 / 2, 0, std::numbers::sqrt2 / 2, 1}};
};

inline std::ostream &operator<<(std::ostream &os, const reach_flow::sets::BaseSet &baseset) {
    os << "position rect of BaseSet:" << baseset.position_rectangle() << "}";
    return os;
}
