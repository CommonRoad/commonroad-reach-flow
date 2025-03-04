#pragma once

#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/post_processors/pruning/goal_region_pruner.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <commonroad_cpp/geometry/circle.h>

#include <gtest/gtest.h>

class GoalRegionPrunerTest : public testing::Test {
  protected:
    const reach_flow::sets::BaseSet base_set_goal{{1, 0, 3, 1}, {1, 2, 3, 3}};
    const reach_flow::sets::BaseSet base_set_not_goal{{3, 0, 5, 1}, {1, 2, 3, 3}};

    // Circle implicitly has center (0, 0)
    const reach_flow::post_processors::pruning::GoalRegionPruner<reach_flow::nodes::DynamicReachNode>
        goal_region_pruner{std::make_shared<Circle>(2)};
};
