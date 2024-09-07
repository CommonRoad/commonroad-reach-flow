#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/model_checking/predicates/ego_independent/ego_independent_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class EgoIndependentPredicateTest : public testing::Test {
  protected:
    EgoIndependentPredicateTest();

    TestEnvironments test_envs;

    std::vector<std::string> additional_params{"foo"};

    reach_flow::sets::BaseSet base_set;
};
