#pragma once

#include "cr_reach_flow/layers/repartition/helper/segment_tree.hpp"

#include <gtest/gtest.h>

class SegmentTreeTest : public testing::Test {
  private:
    void SetUp() override;

  protected:
    reach_flow::layers::repartition::helper::CounterSegmentTree counter_tree;
    reach_flow::layers::repartition::helper::ToggleSegmentTree toggle_tree;
};
