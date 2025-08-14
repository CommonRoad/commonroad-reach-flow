#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/model_checking/predicates/velocity/drives_faster_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class DrivesFasterPredicateTest : public testing::Test {
  protected:
    DrivesFasterPredicateTest();

    TestEnvironments test_envs;

    static constexpr double tolerance = 1e-6;

    std::unique_ptr<reach_flow::model_checking::predicates::velocity::DrivesFasterPredicate> positive_pred;
    std::unique_ptr<reach_flow::model_checking::predicates::velocity::DrivesFasterPredicate> negative_pred;

    reach_flow::sets::BaseSet base_set_one;
};
