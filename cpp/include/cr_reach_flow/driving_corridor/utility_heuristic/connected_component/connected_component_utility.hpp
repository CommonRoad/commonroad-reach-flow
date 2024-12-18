#pragma once

#include <concepts>
#include <memory>
#include <unordered_set>

namespace reach_flow::driving_corridor::utility_heuristic::connected_component {
template <typename T, std::totally_ordered U> class ConnectedComponentUtility {
  public:
    virtual ~ConnectedComponentUtility() = default;

    /**
     * Compute the utility of the given connected component at the current time step.
     *
     * @param conn_comp The connected component.
     * @param time_step The current time step.
     * @return The utility of the connected component.
     */
    virtual U compute_utility(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) = 0;
};
} // namespace reach_flow::driving_corridor::utility_heuristic::connected_component
