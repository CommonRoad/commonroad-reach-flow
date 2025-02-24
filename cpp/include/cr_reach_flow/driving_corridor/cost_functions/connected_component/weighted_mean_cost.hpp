#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/reach_node_cost.hpp"
#include "cr_reach_flow/nodes/concepts/base_set_represented.hpp"

#include <Eigen/Dense>

#include <numeric>

namespace reach_flow::driving_corridor::cost_functions::connected_component {
template <nodes::concepts::BaseSetRepresented T> class WeightedMeanCost : public ConnectedComponentCost<T, double> {
  private:
    std::shared_ptr<reach_node::ReachNodeCost<T>> reach_node_cost;

  public:
    /**
     * Construct a weighted mean cost configured with the given reach node cost.
     *
     * @param reach_node_cost The reach node cost to apply to each reach node.
     */
    explicit WeightedMeanCost(std::shared_ptr<reach_node::ReachNodeCost<T>> reach_node_cost)
        : reach_node_cost(std::move(reach_node_cost)) {}

    /**
     * Compute the cost of the given connected component at the current time step.
     *
     * Applies the reach node cost to each reach node in the connected component
     * and computes the mean weighted by area.
     *
     * @param conn_comp The connected component.
     * @param time_step The current time step.
     * @return The cost of the connected component.
     */
    double compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) override;
};

template <nodes::concepts::BaseSetRepresented T>
double WeightedMeanCost<T>::compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) {
    const auto sums = std::transform_reduce(
        conn_comp.begin(), conn_comp.end(), Eigen::Vector2d{0, 0}, std::plus(),
        [this, &time_step](const auto &reach_node) {
            const auto area = reach_node->get_set().position_rectangle().area();
            return Eigen::Vector2d{reach_node_cost->compute_cost(reach_node, time_step) * area, area};
        });
    return sums(0) / sums(1);
}

} // namespace reach_flow::driving_corridor::cost_functions::connected_component
