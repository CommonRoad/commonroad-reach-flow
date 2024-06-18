#pragma once

#include "cr_reach_flow/post_processors/post_processor.hpp"
#include "cr_reach_flow/reach_graph/reach_graph.hpp"

#include <gmock/gmock.h>

template <typename T> class MockPostProcessor : public reach_flow::post_processors::PostProcessor<T> {
  public:
    MOCK_METHOD(void, process, (reach_flow::reach_graph::ReachGraph<T> &), (const override));
};
