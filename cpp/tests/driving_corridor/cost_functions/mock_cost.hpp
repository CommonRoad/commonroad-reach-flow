#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/reach_node_cost.hpp"

#include <gmock/gmock.h>

template <typename T, typename U> class MockConnectedComponentCost final
    : public reach_flow::driving_corridor::cost_functions::connected_component::ConnectedComponentCost<T, U> {
  public:
    MOCK_METHOD(U, compute_cost, (const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step), (override));
};

template <typename T> class MockReachNodeCost final
    : public reach_flow::driving_corridor::cost_functions::reach_node::ReachNodeCost<T> {
  public:
    MOCK_METHOD(double, compute_cost, (const std::shared_ptr<T> &reach_node, int time_step), (override));
};
