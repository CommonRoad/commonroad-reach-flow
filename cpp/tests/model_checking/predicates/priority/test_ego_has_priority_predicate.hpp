#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "commonroad_cpp/interfaces/commonroad/input_utils.h"
#include "cr_reach_flow/model_checking/predicates/priority/ego_has_priority_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class EgoHasPriorityPredicateTest : public testing::Test {
  protected:
    EgoHasPriorityPredicateTest();

    TestEnvironments test_envs;

    const std::vector<size_t> route_lanelet_ids;

    std::unique_ptr<reach_flow::model_checking::predicates::priority::EgoHasPriorityPredicate>
        positive_pred_straight_straight;
    std::unique_ptr<reach_flow::model_checking::predicates::priority::EgoHasPriorityPredicate>
        negative_pred_straight_straight;
    std::unique_ptr<reach_flow::model_checking::predicates::priority::EgoHasPriorityPredicate>
        positive_pred_left_straight;
    std::unique_ptr<reach_flow::model_checking::predicates::priority::EgoHasPriorityPredicate>
        negative_pred_left_straight;
    std::unique_ptr<reach_flow::model_checking::predicates::priority::EgoHasPriorityPredicate>
        positive_pred_right_straight;
    std::unique_ptr<reach_flow::model_checking::predicates::priority::EgoHasPriorityPredicate>
        negative_pred_right_straight;

    reach_flow::sets::BaseSet base_set_one;
    std::shared_ptr<reach_flow::layers::semantic::regions::Region> region;
};
