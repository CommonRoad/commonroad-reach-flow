#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/layers/semantic/regions/regionizer.hpp"

#include <gtest/gtest.h>

class RegionizerTest : public testing::Test {
  protected:
    RegionizerTest();

    TestEnvironments test_envs;

    reach_flow::layers::semantic::regions::Regionizer regionizer{test_envs.world_two, test_envs.ccs_two, 1.0, 0.01, {}};
};
