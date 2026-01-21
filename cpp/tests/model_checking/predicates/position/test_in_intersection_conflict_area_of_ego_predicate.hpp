#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/model_checking/predicates/position/in_intersection_conflict_area_of_ego_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class InIntersectionConflictAreaOfEgoPredicateTest : public testing::Test {
  protected:
    InIntersectionConflictAreaOfEgoPredicateTest();

    const std::unordered_set<size_t> route_lanelet_ids;

    TestEnvironments test_envs;

    std::unique_ptr<reach_flow::model_checking::predicates::position::InIntersectionConflictAreaOfEgoPredicate>
        positive_pred_no_intersection;
    std::unique_ptr<reach_flow::model_checking::predicates::position::InIntersectionConflictAreaOfEgoPredicate>
        negative_pred_no_intersection;
    std::unique_ptr<reach_flow::model_checking::predicates::position::InIntersectionConflictAreaOfEgoPredicate>
        positive_pred_with_intersection;
    std::unique_ptr<reach_flow::model_checking::predicates::position::InIntersectionConflictAreaOfEgoPredicate>
        negative_pred_with_intersection;

    reach_flow::sets::BaseSet base_set_one;
};
