#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/reach_node_cost.hpp"

#include <numeric>

namespace reach_flow::driving_corridor::cost_functions::connected_component {
template <typename T> class SumCost : public ConnectedComponentCost<T, double> {
  private:
    std::shared_ptr<reach_node::ReachNodeCost<T>> reach_node_cost;

  public:
    /**
     * Construct a sum cost configured with the given reach node cost.
     *
     * @param reach_node_cost The reach node cost to apply to each reach node.
     */
    explicit SumCost(std::shared_ptr<reach_node::ReachNodeCost<T>> reach_node_cost)
        : reach_node_cost(std::move(reach_node_cost)) {}

    /**
     * Compute the cost of the given connected component at the current time step.
     *
     * Applies the reach node cost to each reach node in the connected component
     * and computes the sum.
     *
     * @param conn_comp The connected component.
     * @param time_step The current time step.
     * @return The cost of the connected component.
     */
    double compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) override;
};

template <typename T>
double SumCost<T>::compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) {
    return std::transform_reduce(
        conn_comp.begin(), conn_comp.end(), 0.0, std::plus(),
        [this, &time_step](const auto &reach_node) { return reach_node_cost->compute_cost(reach_node, time_step); });
}

} // namespace reach_flow::driving_corridor::cost_functions::connected_component
