#pragma once

#include <concepts>
#include <memory>
#include <unordered_set>

namespace reach_flow::driving_corridor::cost_functions::connected_component {
template <typename T, std::totally_ordered U> class ConnectedComponentCost {
  public:
    virtual ~ConnectedComponentCost() = default;

    /**
     * Compute the cost of the given connected component at the current time step.
     *
     * @param conn_comp The connected component.
     * @param time_step The current time step.
     * @return The cost of the connected component.
     */
    virtual U compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) = 0;
};
} // namespace reach_flow::driving_corridor::cost_functions::connected_component
