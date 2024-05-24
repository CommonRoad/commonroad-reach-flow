#pragma once

#include "post_processors/mock_post_processor.hpp"

#include "cr_reach_flow/nodes/semantic_reach_node.hpp"
#include "cr_reach_flow/post_processors/meta/sequential.hpp"

#include <gtest/gtest.h>

class SequentialPostProcessorTest : public testing::Test {
  protected:
    SequentialPostProcessorTest();

    std::unique_ptr<MockPostProcessor<reach_flow::nodes::SemanticReachNode>> pp1;
    std::unique_ptr<MockPostProcessor<reach_flow::nodes::SemanticReachNode>> pp2;
    std::unique_ptr<MockPostProcessor<reach_flow::nodes::SemanticReachNode>> pp3;

    reach_flow::post_processors::meta::Sequential<reach_flow::nodes::SemanticReachNode> make_sequential();
};
