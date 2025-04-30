#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/cost_factory.hpp"
#include "cr_reach_flow/executors/frontiers/accumulating_best_first_frontier.hpp"
#include "cr_reach_flow/executors/frontiers/breadth_first_frontier.hpp"
#include "cr_reach_flow/executors/frontiers/frontier.hpp"
#include "cr_reach_flow/executors/frontiers/non_accumulating_best_first_frontier.hpp"

#include <concepts>
#include <memory>

namespace reach_flow::executors::frontiers {
template <typename T> class FrontierFactory {
  private:
    template <std::totally_ordered U> using CostPtr =
        std::shared_ptr<driving_corridor::cost_functions::connected_component::ConnectedComponentCost<T, U>>;
    using CostFactory = driving_corridor::cost_functions::CostFactory<T>;

  public:
    /**
     * Create frontier for breadth-first search.
     *
     * @return The frontier.
     */
    static std::shared_ptr<Frontier<T>> make_breadth_first_search_frontier() {
        return std::make_shared<BreadthFirstFrontier<T>>();
    }

    /**
     * Create a frontier for speedy search.
     *
     * This frontier prefers time progress over the given cost.
     *
     * @tparam U Return type of the cost function.
     * @param inner_cost The cost function to use for breaking ties in time progress.
     * @return The frontier.
     */
    template <std::totally_ordered U>
    static std::shared_ptr<Frontier<T>> make_speedy_search_frontier(CostPtr<U> inner_cost) {
        auto cost = CostFactory::make_lexicographic_cost(CostFactory::make_time_step_cost(), std::move(inner_cost));
        return std::make_shared<
            NonAccumulatingBestFirstFrontier<T, driving_corridor::cost_functions::LazyLexValue<int, U>>>(
            std::move(cost));
    }

    /**
     * Create a frontier for minimum violation speedy search.
     *
     * This frontier prefers rule satisfaction over time progress over the given cost.
     *
     * @tparam U Return type of the cost function.
     * @param inner_cost The cost function to use for breaking ties in time progress.
     * @param automaton The specification automaton of the traffic rules.
     * @param final_time_step The final time step of the reachability analysis.
     * @return The frontier.
     */
    template <std::totally_ordered U> static std::shared_ptr<Frontier<T>> make_min_violation_speedy_search_frontier(
        CostPtr<U> inner_cost, std::shared_ptr<model_checking::FiniteAutomaton> automaton, int final_time_step) {
        auto cost = CostFactory::make_lexicographic_cost(
            CostFactory::make_trap_state_cost(std::move(automaton), final_time_step),
            CostFactory::make_time_step_cost(), std::move(inner_cost));
        return std::make_shared<
            NonAccumulatingBestFirstFrontier<T, driving_corridor::cost_functions::LazyLexValue<size_t, int, U>>>(
            std::move(cost));
    }

    /**
     * Create a frontier for uniform-cost search.
     *
     * @param cost The cost function.
     * @return The frontier.
     */
    static std::shared_ptr<Frontier<T>> make_uniform_cost_search_frontier(CostPtr<double> cost) {
        return std::make_shared<AccumulatingBestFirstFrontier<T>>(std::move(cost));
    }

    /**
     * Create a frontier for A* search.
     *
     * @param cost The cost function.
     * @param heuristic The heuristic function.
     * @return The frontier.
     */
    static std::shared_ptr<Frontier<T>> make_a_star_search_frontier(CostPtr<double> cost, CostPtr<double> heuristic) {
        return std::make_shared<AccumulatingBestFirstFrontier<T>>(std::move(cost), std::move(heuristic));
    }

    /**
     * Create a frontier for greedy best-first search.
     *
     * @tparam U Return type of the heuristic.
     * @param heuristic The heuristic function.
     * @return The frontier.
     */
    template <std::totally_ordered U>
    static std::shared_ptr<Frontier<T>> make_greedy_best_first_search_frontier(CostPtr<U> heuristic) {
        return std::make_shared<NonAccumulatingBestFirstFrontier<T, U>>(std::move(heuristic));
    }
};
} // namespace reach_flow::executors::frontiers
