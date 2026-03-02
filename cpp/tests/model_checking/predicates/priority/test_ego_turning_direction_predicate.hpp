#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "commonroad_cpp/interfaces/commonroad/input_utils.h"
#include "cr_reach_flow/model_checking/predicates/priority/ego_turning_direction_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class EgoTurningDirectionPredicateTest : public testing::Test {
  protected:
    EgoTurningDirectionPredicateTest();

    TestEnvironments test_envs;

    const std::vector<size_t> route_lanelet_ids;

    std::unique_ptr<reach_flow::model_checking::predicates::priority::EgoTurningDirectionPredicate>
        positive_pred_straight;
    std::unique_ptr<reach_flow::model_checking::predicates::priority::EgoTurningDirectionPredicate>
        negative_pred_straight;
    std::unique_ptr<reach_flow::model_checking::predicates::priority::EgoTurningDirectionPredicate> positive_pred_left;
    std::unique_ptr<reach_flow::model_checking::predicates::priority::EgoTurningDirectionPredicate> negative_pred_left;
    std::unique_ptr<reach_flow::model_checking::predicates::priority::EgoTurningDirectionPredicate> positive_pred_right;
    std::unique_ptr<reach_flow::model_checking::predicates::priority::EgoTurningDirectionPredicate> negative_pred_right;

    reach_flow::sets::BaseSet base_set_one;
};
