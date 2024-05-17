#pragma once

#include "cr_reach_flow/initializers/base_set/curvilinear_uncertainty_initializer.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <commonroad_cpp/obstacle/state.h>
#include <geometry/curvilinear_coordinate_system.h>
#include <gtest/gtest.h>

#include <numbers>

class CurvilinearUncertaintyInitializerTest : public testing::Test {
  protected:
    static constexpr double tolerance{1e-3};

    static constexpr double pos_uncertainty{1};
    static constexpr double v_uncertainty{2};

    static constexpr double x_pos{10};
    static constexpr double y_pos{20};
    static constexpr double velocity{30};
    static constexpr double orientation{std::numbers::pi / 4};

    const State initial_state{0, x_pos, y_pos, velocity, 0, orientation};

    // This CCS rotates the coordinate system by 90 degrees counter-clockwise
    const std::shared_ptr<const geometry::CurvilinearCoordinateSystem> ccs{
        std::make_shared<geometry::CurvilinearCoordinateSystem>(geometry::EigenPolyline{{0, 0}, {0, 50}, {0, 100}})};

    const reach_flow::initializers::base_set::CurvilinearUncertaintyInitializerBase initializer_base{
        ccs, pos_uncertainty, v_uncertainty, pos_uncertainty, v_uncertainty};
    reach_flow::initializers::base_set::CurvilinearUncertaintyInitializer<reach_flow::nodes::SemanticReachNode>
        initializer{ccs, pos_uncertainty, v_uncertainty, pos_uncertainty, v_uncertainty};
};
