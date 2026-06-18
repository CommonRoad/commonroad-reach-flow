#pragma once

#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/post_processors/pruning/dangling_node_pruner.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class DanglingNodePrunerTest : public testing::Test {
  protected:
    const reach_flow::sets::BaseSet base_set{{0, 0, 1, 1}, {2, 2, 3, 3}};

    const reach_flow::post_processors::pruning::DanglingNodePruner<reach_flow::nodes::DynamicReachNode>
        dangling_node_pruner{};
};
