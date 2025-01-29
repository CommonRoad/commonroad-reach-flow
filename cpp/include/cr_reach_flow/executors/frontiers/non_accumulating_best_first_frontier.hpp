#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"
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
    using UtilityPtr =
        std::shared_ptr<driving_corridor::utility_heuristic::connected_component::ConnectedComponentUtility<T, U>>;
    using UtilityValue = U;

    const UtilityPtr utility_heuristic;

    /**
     * Get the connected components with utilities for newly added nodes at the given time step.
     *
     * @param time_step The current time step.
     * @param nodes The newly added nodes.
     * @return The connected components with utilities.
     */
    std::vector<std::pair<std::vector<ReachNodeTracker<T>>, U>>
    conn_comps_with_utilities(int time_step, std::vector<ReachNodeTracker<T>> nodes) const;

    /**
     * Get the utility value of the given connected component at the current time step.
     *
     * @param time_step The current time step.
     * @param conn_comp The connected component.
     * @return The utility value.
     */
    UtilityValue get_connected_component_utility(int time_step,
                                                 const std::vector<ReachNodeTracker<T>> &conn_comp) const;

  public:
    /**
     * Create a non-accumulating best-first frontier using the given utility heuristic.
     *
     * @param utility_heuristic The utility heuristic.
     */
    explicit NonAccumulatingBestFirstFrontier(UtilityPtr utility_heuristic) : utility_heuristic(utility_heuristic) {}
};

template <typename T, std::totally_ordered U> std::vector<std::pair<std::vector<ReachNodeTracker<T>>, U>>
NonAccumulatingBestFirstFrontier<T, U>::conn_comps_with_utilities(int time_step,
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

    auto reach_nodes_ = nodes | std::views::transform([](const auto &node) { return node.node; });
    std::vector<std::shared_ptr<T>> reach_nodes{reach_nodes_.begin(), reach_nodes_.end()};
    auto conn_comps = driving_corridor::ConnectedComponentExtractor<T>::connected_components_by_annotation(reach_nodes);

    auto conn_comps_utility =
        // Map the connected components to the corresponding frontier nodes and compute the utility
        conn_comps | std::views::transform([this, &nodes, &time_step](const auto &comp) {
            auto comp_nodes_ = comp | std::views::transform([&nodes](const auto &idx) { return nodes.at(idx); });
            std::vector<ReachNodeTracker<T>> comp_nodes{comp_nodes_.begin(), comp_nodes_.end()};
            auto utility = get_connected_component_utility(time_step, comp_nodes);
            return std::make_pair(std::move(comp_nodes), std::move(utility));
        });
    return {conn_comps_utility.begin(), conn_comps_utility.end()};
}

template <typename T, std::totally_ordered U> typename NonAccumulatingBestFirstFrontier<T, U>::UtilityValue
NonAccumulatingBestFirstFrontier<T, U>::get_connected_component_utility(
    int time_step, const std::vector<ReachNodeTracker<T>> &conn_comp) const {
    auto reach_nodes = conn_comp | std::views::transform([](const auto &node) { return node.node; });
    return utility_heuristic->compute_utility({reach_nodes.begin(), reach_nodes.end()}, time_step);
}

} // namespace reach_flow::executors::frontiers
