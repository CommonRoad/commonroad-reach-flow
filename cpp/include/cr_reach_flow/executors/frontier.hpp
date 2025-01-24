#pragma once

#include "cr_reach_flow/driving_corridor/connected_component_extractor.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/lexicographic_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/utility_factory.hpp"
#include "cr_reach_flow/executors/reach_node_tracker.hpp"

#include <memory>
#include <ranges>
#include <utility>
#include <vector>

namespace reach_flow::executors {

template <typename T, bool MinViolation = false> class Frontier {
  private:
    using UtilityValue =
        std::conditional_t<MinViolation,
                           driving_corridor::utility_heuristic::connected_component::LazyLexValue<T, int, int, double>,
                           driving_corridor::utility_heuristic::connected_component::LazyLexValue<T, int, double>>;
    template <std::totally_ordered U> using UtilityPtr =
        std::shared_ptr<driving_corridor::utility_heuristic::connected_component::ConnectedComponentUtility<T, U>>;

    const UtilityPtr<UtilityValue> utility_heuristic;

    // Vectors should be kept sorted by utility heuristic in ascending order
    std::unordered_map<int, std::vector<std::pair<std::vector<ReachNodeTracker<T>>, UtilityValue>>>
        connected_components;

    const static inline driving_corridor::utility_heuristic::UtilityFactory<T> utility_factory{};

    /**
     * Get the utility value of the given connected component at the current time step.
     *
     * @param time_step The current time step.
     * @param conn_comp The connected component.
     * @return The utility value.
     */
    UtilityValue get_connected_component_utility(int time_step, const std::vector<ReachNodeTracker<T>> &conn_comp);

    /**
     * Create the default drivability heuristic (sum of drivable area).
     *
     * @return The default drivability heuristic.
     */
    static UtilityPtr<double> make_default_drivability_heuristic() {
        return utility_factory.make_sum_utility(utility_factory.make_area_utility());
    }

    /**
     * Create the utility heuristic to use for on-the-fly driving corridor extraction from a drivability heuristic.
     *
     * @param drivability_heuristic The drivability heuristic.
     * @return The utility heuristic for on-the-fly driving corridor extraction.
     */
    static UtilityPtr<UtilityValue> make_utility_heuristic(UtilityPtr<double> drivability_heuristic)
        requires(!MinViolation)
    {
        return utility_factory.make_lexicographic_utility(utility_factory.make_time_step_utility(),
                                                          std::move(drivability_heuristic));
    }

    /**
     * Create the utility heuristic to use for on-the-fly driving corridor extraction from a drivability heuristic when
     * minimum violation corridor extraction is enabled.
     *
     * @param drivability_heuristic The drivability heuristic.
     * @param automaton The specification automaton for minimum violation analysis.
     * @param final_time_step The final time step of the reachability analysis.
     * @return The utility heuristic for on-the-fly driving corridor extraction.
     */
    static UtilityPtr<UtilityValue> make_utility_heuristic(UtilityPtr<double> drivability_heuristic,
                                                           std::shared_ptr<model_checking::FiniteAutomaton> automaton,
                                                           int final_time_step)
        requires(MinViolation)
    {
        return utility_factory.make_lexicographic_utility(
            utility_factory.make_trap_state_utility(std::move(automaton), final_time_step),
            utility_factory.make_time_step_utility(), std::move(drivability_heuristic));
    }

  public:
    explicit Frontier(std::optional<UtilityPtr<double>> drivability_heuristic = std::nullopt)
        requires(!MinViolation)
        : utility_heuristic(
              make_utility_heuristic(std::move(drivability_heuristic.value_or(make_default_drivability_heuristic())))) {
    }

    Frontier(std::shared_ptr<model_checking::FiniteAutomaton> automaton, int final_time_step,
             std::optional<UtilityPtr<double>> drivability_heuristic = std::nullopt)
        requires(MinViolation)
        : utility_heuristic(
              make_utility_heuristic(std::move(drivability_heuristic.value_or(make_default_drivability_heuristic())),
                                     automaton, final_time_step)) {}

    void add(int time_step, std::vector<ReachNodeTracker<T>> nodes);

    // TODO: Update docs and rename to select_next() (?)
    /**
     * Select the vertices in the specified time range to process next.
     *
     * @param start The smallest time step to look for unprocessed vertices.
     * @param end The largest time step to look for unprocessed vertices.
     * @return The selected time step and vertices or std::nullopt if no unprocessed vertices are available.
     */
    std::optional<std::pair<int, std::vector<ReachNodeTracker<T>>>> pop_best(int start, int end);
};

template <typename T, bool MinViolation>
void Frontier<T, MinViolation>::add(int time_step, std::vector<ReachNodeTracker<T>> nodes) {
    nodes.reserve(nodes.size() + std::transform_reduce(connected_components[time_step].begin(),
                                                       connected_components[time_step].end(), 0, std::plus(),
                                                       [](const auto &pair) { return pair.first.size(); }));
    for (auto &pair : connected_components[time_step]) {
        std::ranges::move(pair.first, std::back_inserter(nodes));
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
    connected_components[time_step].clear();
    std::ranges::move(conn_comps_utility, std::back_inserter(connected_components[time_step]));

    // Sort connected components by utility in ascending order
    std::ranges::sort(connected_components[time_step], {}, [](const auto &pair) { return pair.second; });
}

template <typename T, bool MinViolation> std::optional<std::pair<int, std::vector<ReachNodeTracker<T>>>>
Frontier<T, MinViolation>::pop_best(int start, int end) {
    // Consider every time step with open connected components ...
    auto open_time_steps = connected_components | std::views::filter([&start, &end](const auto &kv_pair) {
                               return start <= kv_pair.first && kv_pair.first <= end && !kv_pair.second.empty();
                           }) |
                           std::views::keys;
    // ... and select the one where the best connected component has the largest utility
    const auto best_time_step = std::ranges::max_element(
        open_time_steps, {}, [this](const auto &step) { return connected_components.at(step).back().second; });
    if (best_time_step == open_time_steps.end()) {
        return std::nullopt;
    }
    auto result = std::make_pair(*best_time_step, std::move(connected_components[*best_time_step].back().first));

    // Remove the selected connected component from the frontier
    connected_components[*best_time_step].pop_back();

    return result;
}

template <typename T, bool MinViolation> typename Frontier<T, MinViolation>::UtilityValue
Frontier<T, MinViolation>::get_connected_component_utility(int time_step,
                                                           const std::vector<ReachNodeTracker<T>> &conn_comp) {
    auto reach_nodes = conn_comp | std::views::transform([](const auto &node) { return node.node; });
    return utility_heuristic->compute_utility({reach_nodes.begin(), reach_nodes.end()}, time_step);
}

} // namespace reach_flow::executors
