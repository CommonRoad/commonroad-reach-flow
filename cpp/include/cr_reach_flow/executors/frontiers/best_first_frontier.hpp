#pragma once

#include "cr_reach_flow/driving_corridor/connected_component_extractor.hpp"
#include "cr_reach_flow/executors/frontiers/frontier.hpp"
#include "cr_reach_flow/executors/reach_node_tracker.hpp"
#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/nodes/concepts/has_default_repartitioner.hpp"

#include <ranges>
#include <utility>
#include <vector>

namespace reach_flow::executors::frontiers {

template <typename T, typename U>
concept HasPopCostHook = requires(T t, U &u) {
    { t.pop_cost_hook(u) } -> std::same_as<void>;
};

template <typename Derived, nodes::concepts::HasDefaultRepartitioner T, std::totally_ordered U> class BestFirstFrontier
    : public Frontier<T> {
  private:
    using CostValue = U;

    // Vectors should be kept sorted by cost function in ascending order
    std::unordered_map<int, std::vector<std::pair<std::vector<ReachNodeTracker<T>>, CostValue>>> connected_components;

    std::shared_ptr<layers::Layer<T>> repartitioner{T::get_default_repartitioner()};

    // We want the compiler to emit an error if the derived class is not passed as template argument
    // So, all constructors are private ...
    BestFirstFrontier() = default;
    BestFirstFrontier(const BestFirstFrontier &) = default;
    BestFirstFrontier(BestFirstFrontier &&) = default;
    // ... but the template parameter Derived (which should be the derived class) is a friend, so it can access the
    // private constructors
    friend Derived;

    /**
     * Get the connected components with costs for the given nodes at the given time step.
     *
     * Uses the CRTP to call the derived class's implementation.
     *
     * @param time_step The current time step.
     * @param nodes_with_parents The nodes associated with the indices of the connected components they previously
     *      belonged to. All indices are shifted by 1 and index 0 indicates that a noe was newly added.
     * @return The connected components with costs.
     */
    std::vector<std::pair<std::vector<ReachNodeTracker<T>>, CostValue>> conn_comps_with_costs_crtp(
        int time_step,
        std::vector<std::pair<ReachNodeTracker<T>, std::unordered_set<size_t>>> nodes_with_parents) const {
        return static_cast<const Derived *>(this)->conn_comps_with_costs(time_step, std::move(nodes_with_parents));
    }

    /**
     * Called when a connected component is popped from the frontier.
     *
     * Allows the derived class to update its internal state.
     *
     * @param cost_of_popped The cost of the popped connected component.
     */
    void pop_cost_hook_crtp(CostValue &cost_of_popped) {
        if constexpr (HasPopCostHook<Derived, CostValue>) {
            static_cast<Derived *>(this)->pop_cost_hook(cost_of_popped);
        }
    }

    /**
     * Take the connected components at the given time steps, combine them with the newly added nodes, and repartition
     * the nodes in the position domain.
     *
     * This function moves the nodes out of connected_components.
     *
     * @param time_step The time step of the reach nodes.
     * @param nodes The newly added nodes.
     * @return The repartitioned nodes with the indices of the connected components they originated from.
     *      Here, index 0 refers to nodes that don't have a connected component, i.e., the newly added nodes.
     *      Thus, the other indices need to be shifted by 1.
     */
    std::vector<std::pair<ReachNodeTracker<T>, std::unordered_set<size_t>>>
    take_repartitioned_nodes(int time_step, std::vector<ReachNodeTracker<T>> nodes);

  public:
    size_t size() override {
        return std::accumulate(connected_components.begin(), connected_components.end(), 0UL,
                               [](const auto &sum, const auto &pair) { return sum + pair.second.size(); });
    }

    void add(int time_step, std::vector<ReachNodeTracker<T>> nodes) final;

    /**
     * Select the best reach nodes in the specified time range and remove them from the frontier.
     *
     * "Best" is determined according to the cost function.
     *
     * @param start The smallest time step to look for reach nodes.
     * @param end The largest time step to look for reach nodes.
     * @return The selected time step and reach nodes or std::nullopt if no reach nodes are available.
     */
    std::optional<std::pair<int, std::vector<ReachNodeTracker<T>>>> pop_next_nodes(int start, int end) final;
};

template <typename Derived, nodes::concepts::HasDefaultRepartitioner T, std::totally_ordered U>
void BestFirstFrontier<Derived, T, U>::add(int time_step, std::vector<ReachNodeTracker<T>> nodes) {
    // If there are no new nodes, we don't have to do any work
    if (nodes.empty()) {
        return;
    }

    auto repartitioned = take_repartitioned_nodes(time_step, std::move(nodes));

    connected_components[time_step] = conn_comps_with_costs_crtp(time_step, std::move(repartitioned));

    // Sort connected components by cost in descending order
    // We need to return a reference from the lambda to avoid copying LazyLexValues when comparing
    std::ranges::sort(connected_components[time_step], std::greater{}, [](auto &pair) -> U & { return pair.second; });
}

template <typename Derived, nodes::concepts::HasDefaultRepartitioner T, std::totally_ordered U>
std::optional<std::pair<int, std::vector<ReachNodeTracker<T>>>>
BestFirstFrontier<Derived, T, U>::pop_next_nodes(int start, int end) {
    // Consider every time step with open connected components ...
    auto open_time_steps = connected_components | std::views::filter([&start, &end](const auto &kv_pair) {
                               return start <= kv_pair.first && kv_pair.first <= end && !kv_pair.second.empty();
                           }) |
                           std::views::keys;
    // ... and select the one where the best connected component has the lowest cost
    // We need to return a reference from the lambda to avoid copying LazyLexValues when comparing
    const auto best_time_step = std::ranges::min_element(
        open_time_steps, {}, [this](const auto &step) -> U & { return connected_components.at(step).back().second; });
    if (best_time_step == open_time_steps.end()) {
        return std::nullopt;
    }
    auto &best_conn_comp = connected_components[*best_time_step].back();
    auto result = std::make_pair(*best_time_step, std::move(best_conn_comp.first));
    pop_cost_hook_crtp(best_conn_comp.second);

    // Remove the selected connected component from the frontier
    connected_components[*best_time_step].pop_back();

    return result;
}

template <typename Derived, nodes::concepts::HasDefaultRepartitioner T, std::totally_ordered U>
std::vector<std::pair<ReachNodeTracker<T>, std::unordered_set<size_t>>>
BestFirstFrontier<Derived, T, U>::take_repartitioned_nodes(int time_step, std::vector<ReachNodeTracker<T>> nodes) {
    // We assume that the added nodes are already repartitioned
    if (!connected_components.contains(time_step) || connected_components.at(time_step).empty()) {
        std::vector<std::pair<ReachNodeTracker<T>, std::unordered_set<size_t>>> results;
        for (auto &node : nodes) {
            results.emplace_back(std::move(node), std::unordered_set<size_t>{0});
        }
        return results;
    }

    // Lowest index of each connected component into nodes
    // Thus, if idx is an index into nodes, the corresponding connected component is at
    // std::distance(conn_comp_indices.begin(), conn_comp_indices.upper_bound(idx)) - 1,
    // where index -1 refers to nodes that don't have a connected component, i.e., the newly added nodes
    // (upper bound returns the first index that is greater than idx)
    std::set<size_t> conn_comp_indices{};
    const auto &conn_comps = connected_components.at(time_step);
    nodes.reserve(nodes.size() + std::transform_reduce(conn_comps.begin(), conn_comps.end(), 0, std::plus{},
                                                       [](const auto &pair) { return pair.first.size(); }));
    for (auto &pair : conn_comps) {
        conn_comp_indices.emplace(nodes.size());
        std::ranges::move(pair.first, std::back_inserter(nodes));
    }

    // Set up the parents
    std::vector<T> reach_nodes;
    reach_nodes.reserve(nodes.size());
    for (size_t i = 0; i < nodes.size(); ++i) {
        auto &parent_ids = nodes[i].node->get_parent_ids();
        parent_ids.clear();
        parent_ids.emplace(i);
        reach_nodes.emplace_back(std::move(*nodes[i].node));
        // Set pointer to null, since we moved its contents
        nodes[i].node = nullptr;
    }

    // Repartition nodes
    auto repartitioned = repartitioner->process_all(time_step, reach_nodes);

    // Assign the parent connected components to the repartitioned nodes
    std::vector<std::pair<ReachNodeTracker<T>, std::unordered_set<size_t>>> results;
    for (auto &reach_node : repartitioned) {
        std::unordered_set<size_t> parent_conn_comps;
        decltype(ReachNodeTracker<T>::parent_vertices) parent_vertices;
        for (const auto &parent_id : reach_node.get_parent_ids()) {
            parent_conn_comps.insert(
                std::distance(conn_comp_indices.begin(), conn_comp_indices.upper_bound(parent_id)));
            parent_vertices.insert(nodes[parent_id].parent_vertices.begin(), nodes[parent_id].parent_vertices.end());
        }
        results.emplace_back(ReachNodeTracker<T>{.node = std::make_shared<T>(std::move(reach_node)),
                                                 .parent_vertices = std::move(parent_vertices)},
                             std::move(parent_conn_comps));
    }

    return results;
}

} // namespace reach_flow::executors::frontiers
