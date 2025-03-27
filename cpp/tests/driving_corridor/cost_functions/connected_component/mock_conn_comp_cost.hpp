#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"

#include <gmock/gmock.h>

template <typename T, typename U> class MockConnCompCost
    : public reach_flow::driving_corridor::cost_functions::connected_component::ConnectedComponentCost<T, U> {
  public:
    MOCK_METHOD(U, compute_cost, (const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step), (override));
};
