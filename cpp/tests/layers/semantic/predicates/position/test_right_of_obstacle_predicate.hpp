#pragma once

#include "layers/semantic/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/layers/semantic/predicates/position/right_of_obstacle_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class RightOfObstaclePredicateTest : public testing::Test {
  private:
    void SetUp() override;

  protected:
    static constexpr double tolerance = 1e-6;

    static constexpr double ego_width = 1.8;

    TestEnvironments test_envs;

    std::unique_ptr<reach_flow::layers::semantic::predicates::position::RightOfObstaclePredicate> positive_pred;
    std::unique_ptr<reach_flow::layers::semantic::predicates::position::RightOfObstaclePredicate> negative_pred;

    reach_flow::sets::BaseSet base_set_one;
};
