#pragma once

#include "layers/semantic/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/layers/semantic/predicates/braking/keeps_safe_distance_prec_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"
#include "cr_reach_flow/sets/polygon.hpp"

#include <gtest/gtest.h>

class KeepsSafeDistancePrecPredicateTest : public testing::Test {
  protected:
    KeepsSafeDistancePrecPredicateTest();

    static constexpr double tolerance = 1e-6;
    static constexpr double overapprox_tolerance = 0.5;

    static constexpr double ego_length = 4.5;
    static constexpr double ego_reaction_time = 0.3;
    static constexpr double ego_deceleration = -10.0;
    static constexpr double other_deceleration = -10.5;

    TestEnvironments test_envs;

    std::unique_ptr<reach_flow::layers::semantic::predicates::braking::KeepsSafeDistancePrecPredicate> positive_pred;
    std::unique_ptr<reach_flow::layers::semantic::predicates::braking::KeepsSafeDistancePrecPredicate> negative_pred;

    reach_flow::sets::BaseSet base_set_one;

    static double safe_position_world_one(double ego_velocity);

    static bool contains_point(const reach_flow::sets::Polygon &polygon, double position, double velocity);
};
