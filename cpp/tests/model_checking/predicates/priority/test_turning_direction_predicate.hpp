#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "commonroad_cpp/interfaces/commonroad/input_utils.h"
#include "cr_reach_flow/model_checking/predicates/priority/turning_direction_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class TurningDirectionPredicateTest : public testing::Test {
  protected:
    TurningDirectionPredicateTest();

    TestEnvironments test_envs;

    std::unique_ptr<reach_flow::model_checking::predicates::priority::TurningDirectionPredicate> positive_pred_straight;
    std::unique_ptr<reach_flow::model_checking::predicates::priority::TurningDirectionPredicate> negative_pred_straight;
    std::unique_ptr<reach_flow::model_checking::predicates::priority::TurningDirectionPredicate> positive_pred_left;
    std::unique_ptr<reach_flow::model_checking::predicates::priority::TurningDirectionPredicate> negative_pred_left;
    std::unique_ptr<reach_flow::model_checking::predicates::priority::TurningDirectionPredicate> positive_pred_right;
    std::unique_ptr<reach_flow::model_checking::predicates::priority::TurningDirectionPredicate> negative_pred_right;

    reach_flow::sets::BaseSet base_set_one;
};
