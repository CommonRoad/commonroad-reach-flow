#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/model_checking/predicates/general/cut_in_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class CutInPredicateTest : public testing::Test {
  protected:
    CutInPredicateTest();

    TestEnvironments test_envs;

    std::unique_ptr<reach_flow::model_checking::predicates::general::CutInPredicate> positive_pred_cutting;
    std::unique_ptr<reach_flow::model_checking::predicates::general::CutInPredicate> negative_pred_cutting;

    std::unique_ptr<reach_flow::model_checking::predicates::general::CutInPredicate> positive_pred_not_cutting;
    std::unique_ptr<reach_flow::model_checking::predicates::general::CutInPredicate> negative_pred_not_cutting;

    reach_flow::sets::BaseSet base_set;

    std::shared_ptr<reach_flow::layers::semantic::regions::Region> region;
};
