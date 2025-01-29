#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/sum_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node/reach_node_utility.hpp"

#include <cmath>
#include <numeric>

namespace reach_flow::driving_corridor::utility_heuristic::connected_component {
template <typename T> class NegExpSumUtility : public SumUtility<T> {
  private:
    const double weight = 1.0;

  public:
    /**
     * Construct a negative exponential sum utility configured with the given reach node utility.
     *
     * The utility is computed as $\exp(-w\sum_{r \in C} u_r)$ where $u_r$ is the utility of the reach node $r$ in the
     * connected component as given by reach_node_utility.
     *
     * @param reach_node_utility The reach node utility to apply to each reach node.
     * @param weight The weight $w$.
     */
    explicit NegExpSumUtility(std::shared_ptr<reach_node::ReachNodeUtility<T>> reach_node_utility,
                              const double weight = 1.0)
        : SumUtility<T>(std::move(reach_node_utility)), weight(weight) {}

    /**
     * Compute the utility of the given connected component at the current time step.
     *
     * @param conn_comp The connected component.
     * @param time_step The current time step.
     * @return The utility of the connected component.
     */
    double compute_utility(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) override;
};

template <typename T>
double NegExpSumUtility<T>::compute_utility(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) {
    return std::exp(-weight * SumUtility<T>::compute_utility(conn_comp, time_step));
}

} // namespace reach_flow::driving_corridor::utility_heuristic::connected_component
