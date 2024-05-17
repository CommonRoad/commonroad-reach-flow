#pragma once

#include "cr_reach_flow/initializers/base_set/cartesian_uncertainty_initializer.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <commonroad_cpp/obstacle/state.h>
#include <gtest/gtest.h>

#include <numbers>

class CartesianUncertaintyInitializerTest : public testing::Test {
  protected:
    static constexpr double pos_uncertainty{1};
    static constexpr double v_uncertainty{2};

    static constexpr double x_pos{10};
    static constexpr double y_pos{20};
    static constexpr double velocity{30};
    static constexpr double orientation{std::numbers::pi / 4};

    const State initial_state{0, x_pos, y_pos, velocity, 0, orientation};

    const reach_flow::initializers::base_set::CartesianUncertaintyInitializerBase initializer_base{
        pos_uncertainty, v_uncertainty, pos_uncertainty, v_uncertainty};
    reach_flow::initializers::base_set::CartesianUncertaintyInitializer<reach_flow::nodes::SemanticReachNode>
        initializer{pos_uncertainty, v_uncertainty, pos_uncertainty, v_uncertainty};
};
