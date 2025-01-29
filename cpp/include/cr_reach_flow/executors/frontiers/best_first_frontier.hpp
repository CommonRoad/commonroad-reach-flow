#pragma once

#include "cr_reach_flow/driving_corridor/connected_component_extractor.hpp"
#include "cr_reach_flow/executors/frontiers/frontier.hpp"
#include "cr_reach_flow/executors/reach_node_tracker.hpp"

#include <numeric>
#include <ranges>
#include <utility>
#include <vector>

namespace reach_flow::executors::frontiers {

template <typename T, typename U>
concept HasPopUtilityHook = requires(T t, U &u) {
    { t.pop_utility_hook(u) } -> std::same_as<void>;
};

template <typename Derived, typename T, std::totally_ordered U> class BestFirstFrontier : public Frontier<T> {
  private:
    using UtilityValue = U;

    /**
     * Get the connected components with utilities for newly added nodes at the given time step.
     *
     * Uses the CRTP to call the derived class's implementation.
     *
     * @param time_step The current time step.
     * @param nodes The newly added nodes.
     * @return The connected components with utilities.
     */
    std::vector<std::pair<std::vector<ReachNodeTracker<T>>, UtilityValue>>
    conn_comps_with_utilities_crtp(int time_step, std::vector<ReachNodeTracker<T>> nodes) const {
        return static_cast<const Derived *>(this)->conn_comps_with_utilities(time_step, std::move(nodes));
    }

    void pop_utility_hook_crtp(UtilityValue &utility_of_popped) {
        if constexpr (HasPopUtilityHook<Derived, UtilityValue>) {
            static_cast<Derived *>(this)->pop_utility_hook(utility_of_popped);
        }
    }

  protected:
    // Vectors should be kept sorted by utility heuristic in ascending order
    std::unordered_map<int, std::vector<std::pair<std::vector<ReachNodeTracker<T>>, UtilityValue>>>
        connected_components;

    // This class cannot be instantiated directly due to CRTP usage
    BestFirstFrontier() = default;
    BestFirstFrontier(const BestFirstFrontier &) = default;
    BestFirstFrontier(BestFirstFrontier &&) = default;

  public:
    void add(int time_step, std::vector<ReachNodeTracker<T>> nodes) final;

    /**
     * Select the best reach nodes in the specified time range and remove them from the frontier.
     *
     * "Best" is determined according to the utility heuristic.
     *
     * @param start The smallest time step to look for reach nodes.
     * @param end The largest time step to look for reach nodes.
     * @return The selected time step and reach nodes or std::nullopt if no reach nodes are available.
     */
    std::optional<std::pair<int, std::vector<ReachNodeTracker<T>>>> pop_next_nodes(int start, int end) final;
};

template <typename Derived, typename T, std::totally_ordered U>
void BestFirstFrontier<Derived, T, U>::add(int time_step, std::vector<ReachNodeTracker<T>> nodes) {
    connected_components[time_step] = conn_comps_with_utilities_crtp(time_step, std::move(nodes));

    // Sort connected components by utility in descending order
    // We need to return a reference from the lambda to avoid copying LazyLexValues when comparing
    std::ranges::sort(connected_components[time_step], std::greater{}, [](auto &pair) -> U & { return pair.second; });
}

template <typename Derived, typename T, std::totally_ordered U>
std::optional<std::pair<int, std::vector<ReachNodeTracker<T>>>>
BestFirstFrontier<Derived, T, U>::pop_next_nodes(int start, int end) {
    // Consider every time step with open connected components ...
    auto open_time_steps = connected_components | std::views::filter([&start, &end](const auto &kv_pair) {
                               return start <= kv_pair.first && kv_pair.first <= end && !kv_pair.second.empty();
                           }) |
                           std::views::keys;
    // ... and select the one where the best connected component has the smallest utility
    // We need to return a reference from the lambda to avoid copying LazyLexValues when comparing
    const auto best_time_step = std::ranges::min_element(
        open_time_steps, {}, [this](const auto &step) -> U & { return connected_components.at(step).back().second; });
    if (best_time_step == open_time_steps.end()) {
        return std::nullopt;
    }
    auto &best_conn_comp = connected_components[*best_time_step].back();
    auto result = std::make_pair(*best_time_step, std::move(best_conn_comp.first));
    pop_utility_hook_crtp(best_conn_comp.second);

    // Remove the selected connected component from the frontier
    connected_components[*best_time_step].pop_back();

    return result;
}

} // namespace reach_flow::executors::frontiers
