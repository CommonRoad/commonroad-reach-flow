#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/lazy_lex_value.hpp"
#include "cr_reach_flow/executors/frontiers/best_first_frontier.hpp"
#include "cr_reach_flow/executors/reach_node_tracker.hpp"

#include <memory>
#include <ranges>
#include <vector>

namespace reach_flow::executors::frontiers {

template <std::totally_ordered U> class AccumulatingLazyLexValue {
  private:
    std::shared_ptr<driving_corridor::utility_heuristic::LazyLexValue<U, double, double>> storage;
    driving_corridor::utility_heuristic::LazyLexValue<U, double> comparison;

  public:
    AccumulatingLazyLexValue(std::function<U()> closure, std::function<double()> compute_parent,
                             std::function<double()> compute_current)
        : storage(std::make_shared<driving_corridor::utility_heuristic::LazyLexValue<U, double, double>>(
              std::move(closure), std::move(compute_parent), std::move(compute_current))),
          comparison(
              std::function([store = this->storage] { return store->template get<0>(); }),
              std::function([store = this->storage] { return store->template get<1>() + store->template get<2>(); })) {}

    auto operator<=>(const AccumulatingLazyLexValue &other) const { return comparison <=> other.comparison; }

    auto operator==(const AccumulatingLazyLexValue &other) const { return comparison == other.comparison; }

    driving_corridor::utility_heuristic::LazyLexValue<double> get_parent() const {
        return driving_corridor::utility_heuristic::LazyLexValue{
            std::function([store = storage] { return store->template get<1>(); })};
    }

    driving_corridor::utility_heuristic::LazyLexValue<double> get_current() const {
        return driving_corridor::utility_heuristic::LazyLexValue{
            std::function([store = storage] { return store->template get<2>(); })};
    }

    driving_corridor::utility_heuristic::LazyLexValue<double> get_combined() const {
        return driving_corridor::utility_heuristic::LazyLexValue{
            std::function([store = storage] { return store->template get<1>() + store->template get<2>(); })};
    }
};

template <typename T, std::totally_ordered U> class AccumulatingBestFirstFrontier
    : public BestFirstFrontier<AccumulatingBestFirstFrontier<T, U>, T, AccumulatingLazyLexValue<U>> {
    template <typename Derived, typename P, std::totally_ordered Q> friend class BestFirstFrontier;

  private:
    template <std::totally_ordered Q> using UtilityPtr =
        std::shared_ptr<driving_corridor::utility_heuristic::connected_component::ConnectedComponentUtility<T, Q>>;
    using UtilityValue = AccumulatingLazyLexValue<U>;

    const UtilityPtr<U> non_accumulating_utility_heuristic;
    const UtilityPtr<double> accumulating_utility_heuristic;

    std::shared_ptr<UtilityValue> utility_of_popped = nullptr;

    std::vector<std::pair<std::vector<ReachNodeTracker<T>>, UtilityValue>>
    conn_comps_with_utilities(int time_step, std::vector<ReachNodeTracker<T>> nodes) const;

    /**
     * Get the utility value of the given connected component at the current time step.
     *
     * @param time_step The current time step.
     * @param conn_comp The connected component.
     * @return The utility value.
     */
    UtilityValue get_connected_component_utility(
        int time_step, const std::vector<ReachNodeTracker<T>> &conn_comp,
        const driving_corridor::utility_heuristic::LazyLexValue<double> &parent_utility) const;

    void pop_utility_hook(UtilityValue &utility_of_popped);
    static_assert(HasPopUtilityHook<AccumulatingBestFirstFrontier, UtilityValue>,
                  "AccumulatingBestFirstFrontier requires a pop utility hook");

  public:
    /**
     * Create an accumulating best-first frontier using the given utility heuristic.
     *
     * Considers the non-accumulating heuristic first and uses the accumulating heuristic to break ties.
     *
     * @param accumulating_utility_heuristic The part of the utility that accumulates along paths.
     * @param non_accumulating_utility_heuristic The part of the utility that does not accumulate along paths.
     */
    explicit AccumulatingBestFirstFrontier(UtilityPtr<double> accumulating_utility_heuristic,
                                           UtilityPtr<U> non_accumulating_utility_heuristic)
        : non_accumulating_utility_heuristic(std::move(non_accumulating_utility_heuristic)),
          accumulating_utility_heuristic(std::move(accumulating_utility_heuristic)) {}
};

template <typename T, std::totally_ordered U>
std::vector<std::pair<std::vector<ReachNodeTracker<T>>, typename AccumulatingBestFirstFrontier<T, U>::UtilityValue>>
AccumulatingBestFirstFrontier<T, U>::conn_comps_with_utilities(int time_step,
                                                               std::vector<ReachNodeTracker<T>> nodes) const {
    std::set<size_t> conn_comp_indices{};
    std::vector<driving_corridor::utility_heuristic::LazyLexValue<double>> parent_utilities{
        utility_of_popped ? utility_of_popped->get_combined()
                          : driving_corridor::utility_heuristic::LazyLexValue{std::function([] { return 0.0; })}};
    if (this->connected_components.contains(time_step)) {
        const auto &conn_comps = this->connected_components.at(time_step);
        parent_utilities.reserve(conn_comps.size());
        nodes.reserve(nodes.size() + std::transform_reduce(conn_comps.begin(), conn_comps.end(), 0, std::plus{},
                                                           [](const auto &pair) { return pair.first.size(); }));
        for (auto &pair : conn_comps) {
            conn_comp_indices.emplace(nodes.size());
            std::ranges::move(pair.first, std::back_inserter(nodes));
            parent_utilities.emplace_back(pair.second.get_parent());
        }
    }

    auto reach_nodes_ = nodes | std::views::transform([](const auto &node) { return node.node; });
    std::vector<std::shared_ptr<T>> reach_nodes{reach_nodes_.begin(), reach_nodes_.end()};
    auto conn_comps = driving_corridor::ConnectedComponentExtractor<T>::connected_components_by_annotation(reach_nodes);

    std::vector<std::pair<std::vector<ReachNodeTracker<T>>, UtilityValue>> conn_comps_utility;
    conn_comps_utility.reserve(conn_comps.size());
    for (const auto &comp : conn_comps) {
        auto comp_nodes_ = comp | std::views::transform([&nodes](const auto &idx) { return nodes.at(idx); });
        std::vector<ReachNodeTracker<T>> comp_nodes{comp_nodes_.begin(), comp_nodes_.end()};
        auto best_parent_utility = std::ranges::max(
            comp | std::views::transform([&conn_comp_indices, &parent_utilities](const auto &idx) -> auto & {
                return parent_utilities.at(
                    std::distance(conn_comp_indices.begin(), conn_comp_indices.upper_bound(idx)));
            }));
        auto utility = get_connected_component_utility(time_step, comp_nodes, best_parent_utility);
        conn_comps_utility.emplace_back(std::move(comp_nodes), std::move(utility));
    }
    return conn_comps_utility;
}

template <typename T, std::totally_ordered U> typename AccumulatingBestFirstFrontier<T, U>::UtilityValue
AccumulatingBestFirstFrontier<T, U>::get_connected_component_utility(
    int time_step, const std::vector<ReachNodeTracker<T>> &conn_comp,
    const driving_corridor::utility_heuristic::LazyLexValue<double> &parent_utility) const {
    auto reach_nodes_ = conn_comp | std::views::transform([](const auto &node) { return node.node; });
    // Create shared pointer to avoid copying the reach nodes
    auto reach_nodes =
        std::make_shared<std::unordered_set<std::shared_ptr<T>>>(reach_nodes_.begin(), reach_nodes_.end());

    auto non_acc = [heuristic = non_accumulating_utility_heuristic, reach_nodes, time_step] {
        return heuristic->compute_utility(*reach_nodes, time_step);
    };
    auto parent = [parent_utility] { return parent_utility.get<0>(); };
    auto current = [heuristic = accumulating_utility_heuristic, reach_nodes, time_step] {
        return heuristic->compute_utility(*reach_nodes, time_step);
    };
    return UtilityValue{std::function(non_acc), std::function(parent), std::function(current)};
}

template <typename T, std::totally_ordered U>
void AccumulatingBestFirstFrontier<T, U>::pop_utility_hook(UtilityValue &utility_of_popped) {
    this->utility_of_popped = std::make_shared<UtilityValue>(std::move(utility_of_popped));
}

} // namespace reach_flow::executors::frontiers
