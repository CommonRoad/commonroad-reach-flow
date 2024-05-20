#pragma once

#include "cr_reach_flow/initializers/node_initializer.hpp"

#include <gmock/gmock.h>

template <typename T> class MockInitializer : public reach_flow::initializers::NodeInitializer<T> {
  public:
    MOCK_METHOD(std::vector<T>, initialize, (const State &initial_state), (override));
};
