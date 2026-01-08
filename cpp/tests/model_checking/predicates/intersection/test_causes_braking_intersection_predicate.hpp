#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/model_checking/predicates/intersection/causes_braking_intersection_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class CausesBrakingIntersectionPredicateTest : public testing::Test {
  protected:
    CausesBrakingIntersectionPredicateTest();

    TestEnvironments test_envs;

    reach_flow::sets::BaseSet base_set{{0, 0, 30, 5}, {-3, 0, 3, 1}};
};

inline std::ostream &operator<<(std::ostream &os, const reach_flow::sets::BaseSet &baseset) {
    os << "position rect of BaseSet:" << baseset.position_rectangle() << "}";
    return os;
}
