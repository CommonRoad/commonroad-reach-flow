#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/lazy_lex_value.hpp"
#include "cr_reach_flow/executors/frontiers/best_first_frontier.hpp"
#include "cr_reach_flow/executors/frontiers/helper/accumulating_lazy_lex_value.hpp"
#include "cr_reach_flow/executors/reach_node_tracker.hpp"

#include <memory>
#include <ranges>
#include <vector>

namespace reach_flow::executors::frontiers {

template <typename T, std::totally_ordered U = std::tuple<>> class AccumulatingBestFirstFrontier
    : public BestFirstFrontier<AccumulatingBestFirstFrontier<T, U>, T,
                               std::conditional_t<!std::same_as<U, std::tuple<>>, helper::AccumulatingLazyLexValue<U>,
                                                  helper::AccumulatingLazyLexValue<>>> {
    template <typename Derived, nodes::concepts::HasDefaultRepartitioner P, std::totally_ordered Q>
    friend class BestFirstFrontier;

  private:
    using Empty = std::tuple<>;
    static constexpr bool has_non_acc = !std::same_as<U, Empty>;
    template <std::totally_ordered Q> using CostPtr =
        std::shared_ptr<driving_corridor::cost_functions::connected_component::ConnectedComponentCost<T, Q>>;
    using CostValue =
        std::conditional_t<has_non_acc, helper::AccumulatingLazyLexValue<U>, helper::AccumulatingLazyLexValue<>>;

    const std::conditional_t<has_non_acc, CostPtr<U>, Empty> non_accumulating_cost_function;
    const CostPtr<double> accumulating_cost_function;
    const std::optional<CostPtr<double>> predictive_cost_function;

    std::optional<CostValue> cost_of_popped{std::nullopt};

    /**
     * Get the connected components with costs for the given nodes at the given time step.
     *
     * This method only works properly under the following assumption: Whenever a node is added to the frontier,
     * it is a child of the most recently popped node.
     *
     * @param time_step The current time step.
     * @param nodes_with_parents The nodes associated with the indices of the connected components they previously
     *      belonged to. All indices are shifted by 1 and index 0 indicates that a noe was newly added.
     * @return The connected components with costs.
     */
    std::vector<std::pair<std::vector<ReachNodeTracker<T>>, CostValue>> conn_comps_with_costs(
        int time_step,
        std::vector<std::pair<ReachNodeTracker<T>, std::unordered_set<size_t>>> nodes_with_parents) const;

    /**
     * Get the cost value of the given connected component at the current time step.
     *
     * @param time_step The current time step.
     * @param conn_comp The connected component.
     * @param parent_cost The cost value of the best parent of the connected component.
     * @return The cost value.
     */
    CostValue
    get_connected_component_cost(int time_step, const std::vector<ReachNodeTracker<T>> &conn_comp,
                                 const driving_corridor::cost_functions::LazyLexValue<double> &parent_cost) const;

    void pop_cost_hook(CostValue &cost_of_popped);

    /**
     * This is a fake function to provide a place for a static assert associated with the class template.
     * The static assert cannot be placed directly in the class template definition, since it would access an
     * incomplete type. It should be called in every constructor of the class template to ensure that the static
     * assert is checked at compile time.
     */
    static void place_for_static_assert();

  public:
    /**
     * Create an accumulating best-first frontier using the given cost function.
     *
     * Considers the non-accumulating cost first and uses the accumulating cost to break ties.
     *
     * @param non_accumulating_cost_function The part of the cost that does not accumulate along paths.
     * @param accumulating_cost_function The part of the cost that accumulates along paths.
     * @param predictive_cost_function Optional cost function to predict the cost of a connected component.
     */
    explicit AccumulatingBestFirstFrontier(CostPtr<U> non_accumulating_cost_function,
                                           CostPtr<double> accumulating_cost_function,
                                           std::optional<CostPtr<double>> predictive_cost_function = std::nullopt)
        requires(has_non_acc)
        : non_accumulating_cost_function(std::move(non_accumulating_cost_function)),
          accumulating_cost_function(std::move(accumulating_cost_function)),
          predictive_cost_function(std::move(predictive_cost_function)) {
        place_for_static_assert();
    }

    /**
     * Create an accumulating best-first frontier using the given cost function.
     *
     * Considers the non-accumulating cost first and uses the accumulating cost to break ties.
     *
     * @param accumulating_cost_function The part of the cost that accumulates along paths.
     * @param predictive_cost_function Optional cost function to predict the cost of a connected component.
     */
    explicit AccumulatingBestFirstFrontier(CostPtr<double> accumulating_cost_function,
                                           std::optional<CostPtr<double>> predictive_cost_function = std::nullopt)
        requires(!has_non_acc)
        : accumulating_cost_function(std::move(accumulating_cost_function)),
          predictive_cost_function(std::move(predictive_cost_function)) {
        place_for_static_assert();
    }
};

template <typename T, std::totally_ordered U>
std::vector<std::pair<std::vector<ReachNodeTracker<T>>, typename AccumulatingBestFirstFrontier<T, U>::CostValue>>
AccumulatingBestFirstFrontier<T, U>::conn_comps_with_costs(
    int time_step, std::vector<std::pair<ReachNodeTracker<T>, std::unordered_set<size_t>>> nodes_with_parents) const {
    std::vector<driving_corridor::cost_functions::LazyLexValue<double>> parent_costs{
        cost_of_popped ? cost_of_popped->get_accumulated_cost()
                       : driving_corridor::cost_functions::LazyLexValue{std::function([] { return 0.0; })}};
    if (this->connected_components.contains(time_step)) {
        const auto &conn_comps = this->connected_components.at(time_step);
        parent_costs.reserve(conn_comps.size() + 1);
        for (const auto &[_, cost] : conn_comps) {
            parent_costs.emplace_back(cost.get_path_cost());
        }
    }

    // Compute the connected components including the new nodes
    auto reach_nodes =
        nodes_with_parents | std::views::keys | std::views::transform([](const auto &node) { return node.node; });
    auto conn_comps = driving_corridor::ConnectedComponentExtractor<T>::connected_components_by_annotation(
        {reach_nodes.begin(), reach_nodes.end()});

    // Compute the cost of each connected component
    auto conn_comps_cost =
        conn_comps | std::views::transform([this, &nodes_with_parents, &time_step, &parent_costs](const auto &comp) {
            // Map the connected components to the corresponding nodes
            auto comp_nodes_ = comp | std::views::transform([&nodes_with_parents](const auto &idx) {
                                   return std::move(nodes_with_parents.at(idx).first);
                               });
            std::vector<ReachNodeTracker<T>> comp_nodes{comp_nodes_.begin(), comp_nodes_.end()};
            // Determine the cost of the best parent of the connected component
            std::unordered_set<size_t> parent_conn_comp_idxs;
            for (const auto &idx : comp) {
                parent_conn_comp_idxs.insert(nodes_with_parents.at(idx).second.begin(),
                                             nodes_with_parents.at(idx).second.end());
            }
            const auto &best_parent_cost = std::ranges::min(
                parent_conn_comp_idxs |
                std::views::transform([&parent_costs](const auto &idx) -> auto & { return parent_costs.at(idx); }));
            auto cost = get_connected_component_cost(time_step, comp_nodes, best_parent_cost);
            return std::make_pair(std::move(comp_nodes), std::move(cost));
        });
    return {conn_comps_cost.begin(), conn_comps_cost.end()};
}

template <typename T, std::totally_ordered U> typename AccumulatingBestFirstFrontier<T, U>::CostValue
AccumulatingBestFirstFrontier<T, U>::get_connected_component_cost(
    int time_step, const std::vector<ReachNodeTracker<T>> &conn_comp,
    const driving_corridor::cost_functions::LazyLexValue<double> &parent_cost) const {
    auto reach_nodes_ = conn_comp | std::views::transform([](const auto &node) { return node.node; });
    // Create shared pointer to avoid copying the reach nodes
    auto reach_nodes =
        std::make_shared<std::unordered_set<std::shared_ptr<T>>>(reach_nodes_.begin(), reach_nodes_.end());

    auto parent = [parent_cost] { return parent_cost.get<0>(); };
    auto current = [cost = accumulating_cost_function, reach_nodes, time_step] {
        return cost->compute_cost(*reach_nodes, time_step);
    };
    auto future = [cost = predictive_cost_function, reach_nodes, time_step] {
        if (cost.has_value()) {
            return cost.value()->compute_cost(*reach_nodes, time_step);
        } else {
            return 0.0;
        }
    };
    if constexpr (has_non_acc) {
        auto non_acc = [cost = non_accumulating_cost_function, reach_nodes, time_step] {
            return cost->compute_cost(*reach_nodes, time_step);
        };
        return CostValue{std::function(non_acc), std::function(parent), std::function(current), std::function(future)};
    } else {
        return CostValue{std::function(parent), std::function(current), std::function(future)};
    }
}

template <typename T, std::totally_ordered U>
void AccumulatingBestFirstFrontier<T, U>::pop_cost_hook(CostValue &cost_of_popped) {
    this->cost_of_popped = std::move(cost_of_popped);
}

template <typename T, std::totally_ordered U> void AccumulatingBestFirstFrontier<T, U>::place_for_static_assert() {
    static_assert(HasPopCostHook<AccumulatingBestFirstFrontier, CostValue>,
                  "AccumulatingBestFirstFrontier requires a pop cost hook");
}

} // namespace reach_flow::executors::frontiers
