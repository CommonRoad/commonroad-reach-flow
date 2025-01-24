#pragma once

#include "initializers/mock_initializer.hpp"
#include "layers/mock_layer.hpp"
#include "post_processors/mock_post_processor.hpp"

#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"

#include <gtest/gtest.h>

class ReachExecutorTest : public testing::Test {
  protected:
    static constexpr int initial_time_step{1};
    static constexpr int final_time_step{initial_time_step + 3};

    void initialize_executor();

    std::shared_ptr<testing::NiceMock<MockInitializer<reach_flow::nodes::DynamicReachNode>>> initializer =
        std::make_shared<testing::NiceMock<MockInitializer<reach_flow::nodes::DynamicReachNode>>>();

    std::shared_ptr<testing::NiceMock<MockLayer<reach_flow::nodes::DynamicReachNode>>> processing_layer =
        std::make_shared<testing::NiceMock<MockLayer<reach_flow::nodes::DynamicReachNode>>>();

    std::shared_ptr<MockPostProcessor<reach_flow::nodes::DynamicReachNode>> post_processor =
        std::make_shared<MockPostProcessor<reach_flow::nodes::DynamicReachNode>>();

    reach_flow::executors::ReachExecutor<reach_flow::nodes::DynamicReachNode> reach_executor{
        initial_time_step, final_time_step, initializer, processing_layer, post_processor};
};
