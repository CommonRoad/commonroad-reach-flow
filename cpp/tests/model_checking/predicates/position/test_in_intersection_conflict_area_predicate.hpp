#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/model_checking/predicates/position/in_intersection_conflict_area_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class InIntersectionConflictAreaPredicateTest : public testing::Test {
  protected:
    InIntersectionConflictAreaPredicateTest();

    static constexpr double tolerance = 0.001;

    TestEnvironments test_envs;

    std::unique_ptr<reach_flow::model_checking::predicates::position::InIntersectionConflictAreaPredicate>
        positive_pred;
    std::unique_ptr<reach_flow::model_checking::predicates::position::InIntersectionConflictAreaPredicate>
        negative_pred;

    reach_flow::sets::BaseSet base_set_one;

    std::shared_ptr<reach_flow::layers::semantic::regions::Region> region;
};
