#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/model_checking/predicates/position/in_lanelet_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class InLaneletPredicateTest : public testing::Test {
  protected:
    InLaneletPredicateTest();

    static constexpr double tolerance = 1e-6;

    static constexpr double ego_length = 4.5;

    TestEnvironments test_envs;

    std::unique_ptr<reach_flow::model_checking::predicates::position::InLaneletPredicate> positive_pred;
    std::unique_ptr<reach_flow::model_checking::predicates::position::InLaneletPredicate> negative_pred;

    reach_flow::sets::BaseSet base_set;

    std::shared_ptr<reach_flow::layers::semantic::regions::Region> region_lb;
    std::shared_ptr<reach_flow::layers::semantic::regions::Region> region_lt;
};
