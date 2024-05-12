#pragma once

#include "cr_reach_flow/layers/collision/collision_filter.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"
#include "cr_reach_flow/sets/base_set.hpp"
#include "cr_reach_flow/sets/rectangle.hpp"

#include <collision/collision_checker.h>
#include <gtest/gtest.h>

#include <memory>

class CollisionFilterTest : public testing::Test {
  protected:
    CollisionFilterTest();

    static constexpr double terminal_radius{1.5}; // larger than sqrt(2)
    static constexpr double static_obstacle_center{0};
    static constexpr double dynamic_obstacle_center{10};
    static constexpr double obstacle_radius{1};
    static constexpr int dynamic_obstacle_time_step{1};

    static constexpr double base_set_static_center{static_obstacle_center - 1.5 * obstacle_radius};
    static constexpr double base_set_dynamic_center{dynamic_obstacle_center - 1.5 * obstacle_radius};

    std::unique_ptr<reach_flow::layers::collision::CollisionFilterBase> collision_filter_base;
    std::unique_ptr<reach_flow::layers::collision::CollisionFilter<reach_flow::nodes::SemanticReachNode>>
        collision_filter;

    reach_flow::sets::BaseSet base_set_static;
    std::vector<reach_flow::sets::BaseSet> filtered_static;

    reach_flow::sets::BaseSet base_set_dynamic;
    std::vector<reach_flow::sets::BaseSet> filtered_dynamic;

    std::vector<reach_flow::nodes::SemanticReachNode> nodes;
};
