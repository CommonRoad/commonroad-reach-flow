#pragma once

#include "layers/mock_layer.hpp"

#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/layers/meta/grouped.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <gtest/gtest.h>

class GroupedTest : public testing::Test {
  protected:
    static constexpr int time_step{1};

    GroupedTest();

    std::unique_ptr<MockLayer<reach_flow::nodes::SemanticReachNode>> inner_layer;

    reach_flow::layers::meta::Grouped<reach_flow::nodes::SemanticReachNode, 0> make_grouped();
};
