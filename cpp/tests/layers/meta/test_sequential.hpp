#pragma once

#include "layers/mock_layer.hpp"

#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/layers/meta/sequential.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <gtest/gtest.h>

class SequentialTest : public testing::Test {
  protected:
    static constexpr int time_step{1};

    SequentialTest();

    std::unique_ptr<MockLayer<reach_flow::nodes::SemanticReachNode>> layer1;
    std::unique_ptr<MockLayer<reach_flow::nodes::SemanticReachNode>> layer2;
    std::unique_ptr<MockLayer<reach_flow::nodes::SemanticReachNode>> layer3;

    reach_flow::layers::meta::Sequential<reach_flow::nodes::SemanticReachNode> make_sequential();
};
