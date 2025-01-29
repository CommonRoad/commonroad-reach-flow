#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"
#include "cr_reach_flow/executors/frontiers/best_first_frontier.hpp"
#include "cr_reach_flow/executors/reach_node_tracker.hpp"

#include <memory>
#include <ranges>
#include <vector>

namespace reach_flow::executors::frontiers {

template <typename T, std::totally_ordered U> class NonAccumulatingBestFirstFrontier
    : public BestFirstFrontier<NonAccumulatingBestFirstFrontier<T, U>, T, U> {
    template <typename Derived, typename P, std::totally_ordered Q> friend class BestFirstFrontier;

  private:
    using CostPtr =
        std::shared_ptr<driving_corridor::cost_functions::connected_component::ConnectedComponentCost<T, U>>;
    using CostValue = U;

    const CostPtr cost_functions;

    /**
     * Get the connected components with costs for newly added nodes at the given time step.
     *
     * @param time_step The current time step.
     * @param nodes The newly added nodes.
     * @return The connected components with costs.
     */
    std::vector<std::pair<std::vector<ReachNodeTracker<T>>, U>>
    conn_comps_with_costs(int time_step, std::vector<ReachNodeTracker<T>> nodes) const;

    /**
     * Get the cost value of the given connected component at the current time step.
     *
     * @param time_step The current time step.
     * @param conn_comp The connected component.
     * @return The cost value.
     */
    CostValue get_connected_component_cost(int time_step, const std::vector<ReachNodeTracker<T>> &conn_comp) const;

  public:
    /**
     * Create a non-accumulating best-first frontier using the given cost function.
     *
     * @param cost_functions The cost function.
     */
    explicit NonAccumulatingBestFirstFrontier(CostPtr cost_functions) : cost_functions(cost_functions) {}
};

template <typename T, std::totally_ordered U> std::vector<std::pair<std::vector<ReachNodeTracker<T>>, U>>
NonAccumulatingBestFirstFrontier<T, U>::conn_comps_with_costs(int time_step,
                                                              std::vector<ReachNodeTracker<T>> nodes) const {
    if (this->connected_components.contains(time_step)) {
        nodes.reserve(nodes.size() + std::transform_reduce(this->connected_components.at(time_step).begin(),
                                                           this->connected_components.at(time_step).end(), 0,
                                                           std::plus{},
                                                           [](const auto &pair) { return pair.first.size(); }));
        for (auto &pair : this->connected_components.at(time_step)) {
            std::ranges::move(pair.first, std::back_inserter(nodes));
        }
    }

    auto reach_nodes = nodes | std::views::transform([](const auto &node) { return node.node; });
    auto conn_comps = driving_corridor::ConnectedComponentExtractor<T>::connected_components_by_annotation(
        {reach_nodes.begin(), reach_nodes.end()});

    auto conn_comps_cost =
        // Map the connected components to the corresponding frontier nodes and compute the cost
        conn_comps | std::views::transform([this, &nodes, &time_step](const auto &comp) {
            auto comp_nodes_ = comp | std::views::transform([&nodes](const auto &idx) { return nodes.at(idx); });
            std::vector<ReachNodeTracker<T>> comp_nodes{comp_nodes_.begin(), comp_nodes_.end()};
            auto cost = get_connected_component_cost(time_step, comp_nodes);
            return std::make_pair(std::move(comp_nodes), std::move(cost));
        });
    return {conn_comps_cost.begin(), conn_comps_cost.end()};
}

template <typename T, std::totally_ordered U> typename NonAccumulatingBestFirstFrontier<T, U>::CostValue
NonAccumulatingBestFirstFrontier<T, U>::get_connected_component_cost(
    int time_step, const std::vector<ReachNodeTracker<T>> &conn_comp) const {
    auto reach_nodes = conn_comp | std::views::transform([](const auto &node) { return node.node; });
    return cost_functions->compute_cost({reach_nodes.begin(), reach_nodes.end()}, time_step);
}

} // namespace reach_flow::executors::frontiers
