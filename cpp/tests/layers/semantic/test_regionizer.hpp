#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/layers/semantic/regionizer.hpp"

#include <gtest/gtest.h>

class RegionizerTest : public testing::Test {
  protected:
    RegionizerTest();

    TestEnvironments test_envs;
};
