#pragma once

#include "cr_reach_flow/layers/layer.hpp"

#include <gmock/gmock.h>

template <typename T> class MockLayer : public reach_flow::layers::Layer<T> {
  public:
    MOCK_METHOD(std::vector<T>, process, (int time_step, T &node, bool initialize), (override));
    MOCK_METHOD(std::vector<T>, process_all, (int time_step, std::vector<T> &nodes, bool initialize), (override));
};
