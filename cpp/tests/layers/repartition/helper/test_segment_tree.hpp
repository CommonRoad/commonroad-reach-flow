#pragma once

#include "cr_reach_flow/layers/repartition/helper/segment_tree.hpp"

#include <gtest/gtest.h>

class SegmentTreeTest : public testing::Test {
  protected:
    reach_flow::layers::repartition::helper::CounterSegmentTree counter_tree{0, 20};
    reach_flow::layers::repartition::helper::ToggleSegmentTree toggle_tree{0, 20};
};
