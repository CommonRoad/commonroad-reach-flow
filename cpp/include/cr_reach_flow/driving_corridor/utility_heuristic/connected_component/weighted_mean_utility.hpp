#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node/reach_node_utility.hpp"
#include "cr_reach_flow/model_checking/predicates/position/behind_obstacle_predicate.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"

namespace reach_flow::driving_corridor::utility_heuristic::connected_component {
template <nodes::BaseSetRepresented T> class WeightedMeanUtility : public ConnectedComponentUtility<T, double> {
  private:
    std::shared_ptr<reach_node::ReachNodeUtility<T>> reach_node_utility;

  public:
    /**
     * Construct a weighted mean utility configured with the given reach node utility.
     *
     * @param reach_node_utility The reach node utility to apply to each reach node.
     */
    explicit WeightedMeanUtility(std::shared_ptr<reach_node::ReachNodeUtility<T>> reach_node_utility)
        : reach_node_utility(std::move(reach_node_utility)) {}

    /**
     * Compute the utility of the given connected component at the current time step.
     *
     * Applies the reach node utility to each reach node in the connected component
     * and computes the mean weighted by area.
     *
     * @param conn_comp The connected component.
     * @param time_step The current time step.
     * @return The utility of the connected component.
     */
    double compute_utility(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) override;
};

template <nodes::BaseSetRepresented T>
double WeightedMeanUtility<T>::compute_utility(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) {
    const auto sums = std::transform_reduce(
        conn_comp.begin(), conn_comp.end(), Eigen::Vector2d{0, 0}, std::plus(),
        [this, &time_step](const auto &reach_node) {
            const auto area = reach_node->get_set().position_rectangle().area();
            return Eigen::Vector2d{reach_node_utility->compute_utility(reach_node, time_step) * area, area};
        });
    return sums(0) / sums(1);
}

} // namespace reach_flow::driving_corridor::utility_heuristic::connected_component
