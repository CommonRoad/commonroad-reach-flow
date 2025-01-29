#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/lazy_lex_value.hpp"
#include "cr_reach_flow/executors/frontiers/best_first_frontier.hpp"
#include "cr_reach_flow/executors/reach_node_tracker.hpp"

#include <memory>
#include <ranges>
#include <vector>

namespace reach_flow::executors::frontiers {

template <std::totally_ordered... Us>
    requires(sizeof...(Us) <= 1)
class AccumulatingLazyLexValue {
  private:
    std::shared_ptr<driving_corridor::utility_heuristic::LazyLexValue<Us..., double, double, double>> storage;
    driving_corridor::utility_heuristic::LazyLexValue<Us..., double> comparison;

    static constexpr size_t start_doubles = sizeof...(Us);

  public:
    /**
     * Create a lazy lexicographic value that accumulates along paths.
     *
     * The accumulating part consists of two doubles: the parent and the current value.
     * In addition, there is a non-accumulating part.
     *
     * @param closure A closure to compute the non-accumulating value.
     * @param compute_parent A closure to compute the parent value.
     * @param compute_current A closure to compute the current value.
     * @param compute_future A closure to compute the future value.
     */
    AccumulatingLazyLexValue(std::function<Us()>... closure, std::function<double()> compute_parent,
                             std::function<double()> compute_current, std::function<double()> compute_future)
        requires(sizeof...(Us) == 1)
        : storage(std::make_shared<driving_corridor::utility_heuristic::LazyLexValue<Us..., double, double>>(
              std::move(closure)..., std::move(compute_parent), std::move(compute_current), std::move(compute_future))),
          comparison(std::function([store = this->storage] { return store->template get<0>(); }),
                     std::function([store = this->storage] {
                         return store->template get<start_doubles>() + store->template get<start_doubles + 1>() +
                                store->template get<start_doubles + 2>();
                     })) {}

    /**
     * Create a lazy lexicographic value that accumulates along paths.
     *
     * The accumulating part consists of two doubles: the parent and the current value.
     *
     * @param compute_parent A closure to compute the parent value.
     * @param compute_current A closure to compute the current value.
     */
    AccumulatingLazyLexValue(std::function<double()> compute_parent, std::function<double()> compute_current)
        requires(sizeof...(Us) == 0)
        : storage(std::make_shared<driving_corridor::utility_heuristic::LazyLexValue<Us..., double, double>>(
              std::move(compute_parent), std::move(compute_current))),
          comparison(std::function([store = this->storage] {
              return store->template get<start_doubles>() + store->template get<start_doubles + 1>();
          })) {}

    auto operator<=>(const AccumulatingLazyLexValue &other) const { return comparison <=> other.comparison; }

    auto operator==(const AccumulatingLazyLexValue &other) const { return comparison == other.comparison; }

    /**
     * Lazily get the parent value.
     *
     * @return A lazy double.
     */
    driving_corridor::utility_heuristic::LazyLexValue<double> get_parent() const {
        return driving_corridor::utility_heuristic::LazyLexValue{
            std::function([store = storage] { return store->template get<start_doubles>(); })};
    }

    /**
     * Lazily get the current value.
     *
     * @return A lazy double.
     */
    driving_corridor::utility_heuristic::LazyLexValue<double> get_current() const {
        return driving_corridor::utility_heuristic::LazyLexValue{
            std::function([store = storage] { return store->template get<start_doubles + 1>(); })};
    }

    /**
     * Lazily get the accumulated value.
     *
     * @return A lazy double.
     */
    driving_corridor::utility_heuristic::LazyLexValue<double> get_accumulated() const {
        return driving_corridor::utility_heuristic::LazyLexValue{std::function([store = storage] {
            return store->template get<start_doubles>() + store->template get<start_doubles + 1>();
        })};
    }

    /**
     * Lazily get the accumulated value with future.
     *
     * @return A lazy double.
     */
    driving_corridor::utility_heuristic::LazyLexValue<double> get_accumulated_with_future() const {
        return driving_corridor::utility_heuristic::LazyLexValue{std::function([store = storage] {
            return store->template get<start_doubles>() + store->template get<start_doubles + 1>() +
                   store->template get<start_doubles + 2>();
        })};
    }
};

template <typename T, std::totally_ordered U = std::tuple<>> class AccumulatingBestFirstFrontier
    : public BestFirstFrontier<
          AccumulatingBestFirstFrontier<T, U>, T,
          std::conditional_t<!std::same_as<U, std::tuple<>>, AccumulatingLazyLexValue<U>, AccumulatingLazyLexValue<>>> {
    template <typename Derived, typename P, std::totally_ordered Q> friend class BestFirstFrontier;

  private:
    using Empty = std::tuple<>;
    static constexpr bool has_non_acc = !std::same_as<U, Empty>;
    template <std::totally_ordered Q> using UtilityPtr =
        std::shared_ptr<driving_corridor::utility_heuristic::connected_component::ConnectedComponentUtility<T, Q>>;
    using UtilityValue = std::conditional_t<has_non_acc, AccumulatingLazyLexValue<U>, AccumulatingLazyLexValue<>>;

    const std::conditional_t<has_non_acc, UtilityPtr<U>, Empty> non_accumulating_utility_heuristic;
    const UtilityPtr<double> accumulating_utility_heuristic;
    const std::optional<UtilityPtr<double>> predictive_utility_heuristic;

    std::optional<UtilityValue> utility_of_popped{std::nullopt};

    /**
     * Get the connected components with utilities for newly added nodes at the given time step.
     *
     * This method only works properly under the following assumption: Whenever a node is added to the frontier,
     * it is a child of the most recently popped node.
     *
     * @param time_step The current time step.
     * @param nodes The newly added nodes.
     * @return The connected components with utilities.
     */
    std::vector<std::pair<std::vector<ReachNodeTracker<T>>, UtilityValue>>
    conn_comps_with_utilities(int time_step, std::vector<ReachNodeTracker<T>> nodes) const;

    /**
     * Get the utility value of the given connected component at the current time step.
     *
     * @param time_step The current time step.
     * @param conn_comp The connected component.
     * @param parent_utility The utility value of the best parent of the connected component.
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
     * @param non_accumulating_utility_heuristic The part of the utility that does not accumulate along paths.
     * @param accumulating_utility_heuristic The part of the utility that accumulates along paths.
     * @param predictive_utility_heuristic Optional utility heuristic to predict the utility of a connected component.
     */
    explicit AccumulatingBestFirstFrontier(
        UtilityPtr<U> non_accumulating_utility_heuristic, UtilityPtr<double> accumulating_utility_heuristic,
        std::optional<UtilityPtr<double>> predictive_utility_heuristic = std::nullopt)
        requires(has_non_acc)
        : non_accumulating_utility_heuristic(std::move(non_accumulating_utility_heuristic)),
          accumulating_utility_heuristic(std::move(accumulating_utility_heuristic)),
          predictive_utility_heuristic(std::move(predictive_utility_heuristic)) {}

    /**
     * Create an accumulating best-first frontier using the given utility heuristic.
     *
     * Considers the non-accumulating heuristic first and uses the accumulating heuristic to break ties.
     *
     * @param accumulating_utility_heuristic The part of the utility that accumulates along paths.
     * @param predictive_utility_heuristic Optional utility heuristic to predict the utility of a connected component.
     */
    explicit AccumulatingBestFirstFrontier(
        UtilityPtr<double> accumulating_utility_heuristic,
        std::optional<UtilityPtr<double>> predictive_utility_heuristic = std::nullopt)
        requires(!has_non_acc)
        : accumulating_utility_heuristic(std::move(accumulating_utility_heuristic)),
          predictive_utility_heuristic(std::move(predictive_utility_heuristic)) {}
};

template <typename T, std::totally_ordered U>
std::vector<std::pair<std::vector<ReachNodeTracker<T>>, typename AccumulatingBestFirstFrontier<T, U>::UtilityValue>>
AccumulatingBestFirstFrontier<T, U>::conn_comps_with_utilities(int time_step,
                                                               std::vector<ReachNodeTracker<T>> nodes) const {
    // Lowest index of each connected component into nodes
    // Thus, if idx is an index into nodes, we find the corresponding parent utility at
    // std::distance(conn_comp_indices.begin(), conn_comp_indices.upper_bound(idx)) (upper bound returns the first index
    // that is greater than idx)
    std::set<size_t> conn_comp_indices{};
    std::vector<driving_corridor::utility_heuristic::LazyLexValue<double>> parent_utilities{
        utility_of_popped ? utility_of_popped->get_accumulated()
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

    // Compute the connected components including the new nodes
    auto reach_nodes = nodes | std::views::transform([](const auto &node) { return node.node; });
    auto conn_comps = driving_corridor::ConnectedComponentExtractor<T>::connected_components_by_annotation(
        {reach_nodes.begin(), reach_nodes.end()});

    // Compute the utility of each connected component
    auto conn_comps_utility =
        conn_comps |
        std::views::transform([this, &nodes, &time_step, &conn_comp_indices, &parent_utilities](const auto &comp) {
            // Map the connected components to the corresponding nodes
            auto comp_nodes_ = comp | std::views::transform([&nodes](const auto &idx) { return nodes.at(idx); });
            std::vector<ReachNodeTracker<T>> comp_nodes{comp_nodes_.begin(), comp_nodes_.end()};
            // Determine the utility of the best parent of the connected component
            const auto &best_parent_utility = std::ranges::max(
                comp | std::views::transform([&conn_comp_indices, &parent_utilities](const auto &idx) -> auto & {
                    return parent_utilities.at(
                        std::distance(conn_comp_indices.begin(), conn_comp_indices.upper_bound(idx)));
                }));
            auto utility = get_connected_component_utility(time_step, comp_nodes, best_parent_utility);
            return std::make_pair(std::move(comp_nodes), std::move(utility));
        });
    return {conn_comps_utility.begin(), conn_comps_utility.end()};
}

template <typename T, std::totally_ordered U> typename AccumulatingBestFirstFrontier<T, U>::UtilityValue
AccumulatingBestFirstFrontier<T, U>::get_connected_component_utility(
    int time_step, const std::vector<ReachNodeTracker<T>> &conn_comp,
    const driving_corridor::utility_heuristic::LazyLexValue<double> &parent_utility) const {
    auto reach_nodes_ = conn_comp | std::views::transform([](const auto &node) { return node.node; });
    // Create shared pointer to avoid copying the reach nodes
    auto reach_nodes =
        std::make_shared<std::unordered_set<std::shared_ptr<T>>>(reach_nodes_.begin(), reach_nodes_.end());

    auto parent = [parent_utility] { return parent_utility.get<0>(); };
    auto current = [heuristic = accumulating_utility_heuristic, reach_nodes, time_step] {
        return heuristic->compute_utility(*reach_nodes, time_step);
    };
    auto future = [heuristic = predictive_utility_heuristic, reach_nodes, time_step] {
        if (heuristic.has_value()) {
            return heuristic.value()->compute_utility(*reach_nodes, time_step);
        } else {
            return 0.0;
        }
    };
    if constexpr (has_non_acc) {
        auto non_acc = [heuristic = non_accumulating_utility_heuristic, reach_nodes, time_step] {
            return heuristic->compute_utility(*reach_nodes, time_step);
        };
        return UtilityValue{std::function(non_acc), std::function(parent), std::function(current),
                            std::function(future)};
    } else {
        return UtilityValue{std::function(parent), std::function(current), std::function(future)};
    }
}

template <typename T, std::totally_ordered U>
void AccumulatingBestFirstFrontier<T, U>::pop_utility_hook(UtilityValue &utility_of_popped) {
    this->utility_of_popped = std::move(utility_of_popped);
}

} // namespace reach_flow::executors::frontiers
