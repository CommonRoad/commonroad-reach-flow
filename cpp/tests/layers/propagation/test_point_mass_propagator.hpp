#pragma once

#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <gtest/gtest.h>

class PointMassPropagatorTest : public testing::Test {
  protected:
    PointMassPropagatorTest();

    static constexpr double dt{2};
    static constexpr reach_flow::layers::propagation::PointMassParameters params{-2, 2, -1, 1, -20, 20, -10, 10};

    reach_flow::layers::propagation::PointMassPropagatorBase propagator_base;
    reach_flow::layers::propagation::PointMassPropagator<reach_flow::nodes::SemanticReachNode> propagator;

    reach_flow::sets::BaseSet base_set_unlimited;
    reach_flow::sets::BaseSet base_set_velocity_limited;
};
