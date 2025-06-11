#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"

#include <pybind11/pybind11.h>

template <typename T, std::totally_ordered U> class PyConnectedComponentCost
    : public reach_flow::driving_corridor::cost_functions::connected_component::ConnectedComponentCost<T, U> {
  private:
    using Base = reach_flow::driving_corridor::cost_functions::connected_component::ConnectedComponentCost<T, U>;

  public:
    using Base::ConnectedComponentCost;

    U compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) override;
};

template <typename T, std::totally_ordered U>
U PyConnectedComponentCost<T, U>::compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) {
    PYBIND11_OVERRIDE_PURE(U, Base, compute_cost, conn_comp, time_step);
}
