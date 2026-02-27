#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/model_checking/predicates/velocity/slightly_higher_speed_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class SlightlyHigherSpeedPredicateTest : public testing::Test {
  protected:
    SlightlyHigherSpeedPredicateTest();

    TestEnvironments test_envs;

    double v_so = 5.55;

    static constexpr double tolerance = 1e-6;

    std::unique_ptr<reach_flow::model_checking::predicates::velocity::SlightlyHigherSpeedPredicate> positive_pred;
    std::unique_ptr<reach_flow::model_checking::predicates::velocity::SlightlyHigherSpeedPredicate> negative_pred;

    reach_flow::sets::BaseSet base_set_one;
};
