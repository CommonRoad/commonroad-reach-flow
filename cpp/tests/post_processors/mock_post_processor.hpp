#pragma once

#include "cr_reach_flow/data_structure/reach_graph.hpp"
#include "cr_reach_flow/post_processors/post_processor.hpp"

#include <gmock/gmock.h>

template <typename T> class MockPostProcessor : public reach_flow::post_processors::PostProcessor<T> {
  public:
    MOCK_METHOD(void, process, (reach_flow::data_structure::ReachGraph<T> &), (const override));
};
