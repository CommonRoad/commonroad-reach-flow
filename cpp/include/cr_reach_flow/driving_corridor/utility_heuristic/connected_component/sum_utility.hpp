#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node/reach_node_utility.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"

#include <numeric>

namespace reach_flow::driving_corridor::utility_heuristic::connected_component {
template <nodes::BaseSetRepresented T> class SumUtility : public ConnectedComponentUtility<T, double> {
  private:
    std::shared_ptr<reach_node::ReachNodeUtility<T>> reach_node_utility;

  public:
    /**
     * Construct a sum utility configured with the given reach node utility.
     *
     * @param reach_node_utility The reach node utility to apply to each reach node.
     */
    explicit SumUtility(std::shared_ptr<reach_node::ReachNodeUtility<T>> reach_node_utility)
        : reach_node_utility(std::move(reach_node_utility)) {}

    /**
     * Compute the utility of the given connected component at the current time step.
     *
     * Applies the reach node utility to each reach node in the connected component
     * and computes the sum.
     *
     * @param conn_comp The connected component.
     * @param time_step The current time step.
     * @return The utility of the connected component.
     */
    double compute_utility(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) override;
};

template <nodes::BaseSetRepresented T>
double SumUtility<T>::compute_utility(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) {
    return std::transform_reduce(conn_comp.begin(), conn_comp.end(), 0.0, std::plus(),
                                 [this, &time_step](const auto &reach_node) {
                                     return reach_node_utility->compute_utility(reach_node, time_step);
                                 });
}

} // namespace reach_flow::driving_corridor::utility_heuristic::connected_component
