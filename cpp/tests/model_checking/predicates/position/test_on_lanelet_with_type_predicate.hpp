#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/model_checking/predicates/position/on_lanelet_with_type_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class OnLaneletWithTypePredicateTest : public testing::Test {
  protected:
    OnLaneletWithTypePredicateTest();

    TestEnvironments test_envs;

    std::unique_ptr<reach_flow::model_checking::predicates::position::OnLaneletWithTypePredicate> positive_pred;
    std::unique_ptr<reach_flow::model_checking::predicates::position::OnLaneletWithTypePredicate> negative_pred;

    reach_flow::sets::BaseSet base_set;

    std::shared_ptr<reach_flow::layers::semantic::regions::Region> region_mcw;
    std::shared_ptr<reach_flow::layers::semantic::regions::Region> region_no_mcw;
};
