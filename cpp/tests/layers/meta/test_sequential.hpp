#pragma once

#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/layers/meta/sequential.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <gtest/gtest.h>

#include <gmock/gmock.h>

template <typename T> class MockLayer : public reach_flow::layers::Layer<T> {
  public:
    MOCK_METHOD(std::vector<T>, process, (int time_step, T &node, bool initialize), (override));
    MOCK_METHOD(std::vector<T>, process_all, (int time_step, std::vector<T> &nodes, bool initialize), (override));
};

class SequentialTest : public testing::Test {
  protected:
    static constexpr int time_step{1};

    SequentialTest();

    std::unique_ptr<MockLayer<reach_flow::nodes::SemanticReachNode>> layer1;
    std::unique_ptr<MockLayer<reach_flow::nodes::SemanticReachNode>> layer2;
    std::unique_ptr<MockLayer<reach_flow::nodes::SemanticReachNode>> layer3;

    reach_flow::layers::meta::Sequential<reach_flow::nodes::SemanticReachNode> make_sequential();
};
