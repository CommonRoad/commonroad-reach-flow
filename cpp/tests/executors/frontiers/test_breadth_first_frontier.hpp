#pragma once

#include "executors/reach_node_trackers.hpp"

#include "cr_reach_flow/executors/frontiers/breadth_first_frontier.hpp"

#include <gtest/gtest.h>

class BreadthFirstFrontierTest : public testing::Test {
  protected:
    static constexpr int time_step{1};

    const ReachNodeTrackers trackers{};

    reach_flow::executors::frontiers::BreadthFirstFrontier<reach_flow::nodes::DynamicReachNode> breadth_first_frontier;
};
