#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"

#include <nanobind/trampoline.h>

template <typename T, std::totally_ordered U> class PyConnectedComponentCost
    : public reach_flow::driving_corridor::cost_functions::connected_component::ConnectedComponentCost<T, U> {
  private:
    using Base = reach_flow::driving_corridor::cost_functions::connected_component::ConnectedComponentCost<T, U>;
    NB_TRAMPOLINE(Base, 1);

  public:
    U compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) override;
};

template <typename T, std::totally_ordered U>
U PyConnectedComponentCost<T, U>::compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) {
    NB_OVERRIDE_PURE(compute_cost, conn_comp, time_step);
}
