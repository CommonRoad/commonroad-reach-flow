#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/sum_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/reach_node_cost.hpp"

#include <cmath>
#include <numeric>

namespace reach_flow::driving_corridor::cost_functions::connected_component {
template <typename T> class NegExpSumCost : public SumCost<T> {
  private:
    const double weight = 1.0;

  public:
    /**
     * Construct a negative exponential sum cost configured with the given reach node cost.
     *
     * The cost is computed as $\exp(-w\sum_{r \in C} u_r)$ where $u_r$ is the cost of the reach node $r$ in the
     * connected component as given by reach_node_cost.
     *
     * @param reach_node_cost The reach node cost to apply to each reach node.
     * @param weight The weight $w$.
     */
    explicit NegExpSumCost(std::shared_ptr<reach_node::ReachNodeCost<T>> reach_node_cost, const double weight = 1.0)
        : SumCost<T>(std::move(reach_node_cost)), weight(weight) {}

    /**
     * Compute the cost of the given connected component at the current time step.
     *
     * @param conn_comp The connected component.
     * @param time_step The current time step.
     * @return The cost of the connected component.
     */
    double compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) override;
};

template <typename T>
double NegExpSumCost<T>::compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) {
    return std::exp(-weight * SumCost<T>::compute_cost(conn_comp, time_step));
}

} // namespace reach_flow::driving_corridor::cost_functions::connected_component
