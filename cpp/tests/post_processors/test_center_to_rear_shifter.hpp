#pragma once

#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/post_processors/center_to_rear_shifter.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class CenterToRearShifterTest : public testing::Test {
  protected:
    static constexpr double rear_wheelbase = 1.5;

    const reach_flow::sets::BaseSet base_set_0{{0, 0, 1, 1}, {2, 2, 3, 3}};
    const reach_flow::sets::BaseSet base_set_1{{3, 2, 6, 4}, {5, 5, 6, 6}};

    const reach_flow::post_processors::CenterToRearShifter<reach_flow::nodes::DynamicReachNode> center_to_rear_shifter{
        rear_wheelbase};
};
