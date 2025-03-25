#pragma once

#include "layers/mock_layer.hpp"

#include "cr_reach_flow/layers/meta/timed.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <gtest/gtest.h>

class TimedLayerTest : public testing::Test {
  protected:
    static constexpr int time_step{1};

    TimedLayerTest();

    std::unique_ptr<MockLayer<reach_flow::nodes::SemanticReachNode>> inner_layer;

    reach_flow::layers::meta::Timed<reach_flow::nodes::SemanticReachNode> make_timed();
};
