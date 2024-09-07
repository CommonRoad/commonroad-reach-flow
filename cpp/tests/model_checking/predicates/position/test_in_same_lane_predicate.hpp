#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/model_checking/predicates/position/in_same_lane_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class InSameLanePredicateTest : public testing::Test {
  protected:
    InSameLanePredicateTest();

    TestEnvironments test_envs;

    std::unique_ptr<reach_flow::model_checking::predicates::position::InSameLanePredicate> positive_pred;
    std::unique_ptr<reach_flow::model_checking::predicates::position::InSameLanePredicate> negative_pred;

    reach_flow::sets::BaseSet base_set;

    std::shared_ptr<reach_flow::layers::semantic::regions::Region> region_obs_lane;
    std::shared_ptr<reach_flow::layers::semantic::regions::Region> region_no_obs_lane;
};
