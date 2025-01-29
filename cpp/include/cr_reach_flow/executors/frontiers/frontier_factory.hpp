#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/utility_factory.hpp"
#include "cr_reach_flow/executors/frontiers/accumulating_best_first_frontier.hpp"
#include "cr_reach_flow/executors/frontiers/breadth_first_frontier.hpp"
#include "cr_reach_flow/executors/frontiers/frontier.hpp"
#include "cr_reach_flow/executors/frontiers/non_accumulating_best_first_frontier.hpp"

#include <concepts>
#include <memory>

namespace reach_flow::executors::frontiers {
template <typename T> class FrontierFactory {
  private:
    template <std::totally_ordered U> using UtilityPtr =
        std::shared_ptr<driving_corridor::utility_heuristic::connected_component::ConnectedComponentUtility<T, U>>;
    using UtilityFactory = driving_corridor::utility_heuristic::UtilityFactory<T>;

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
     * This frontier prefers time progress over the given utility.
     *
     * @tparam U Return type of the utility heuristic.
     * @param inner_utility The utility heuristic to use for breaking ties in time progress.
     * @return The frontier.
     */
    template <std::totally_ordered U>
    static std::shared_ptr<Frontier<T>> make_speedy_search_frontier(UtilityPtr<U> inner_utility) {
        auto utility = UtilityFactory::make_lexicographic_utility(UtilityFactory::make_time_step_utility(),
                                                                  std::move(inner_utility));
        return std::make_shared<
            NonAccumulatingBestFirstFrontier<T, driving_corridor::utility_heuristic::LazyLexValue<int, U>>>(
            std::move(utility));
    }

    /**
     * Create a frontier for uniform-cost search.
     *
     * @param utility The utility heuristic.
     * @return The frontier.
     */
    static std::shared_ptr<Frontier<T>> make_uniform_cost_search_frontier(UtilityPtr<double> utility) {
        return std::make_shared<AccumulatingBestFirstFrontier<T>>(std::move(utility));
    }

    /**
     * Create a frontier for minimum violation speedy search.
     *
     * This frontier prefers rule satisfaction over time progress over the given utility.
     *
     * @tparam U Return type of the utility heuristic.
     * @param inner_utility The utility heuristic to use for breaking ties in time progress.
     * @param automaton The specification automaton of the traffic rules.
     * @param final_time_step The final time step of the reachability analysis.
     * @return The frontier.
     */
    template <std::totally_ordered U> static std::shared_ptr<Frontier<T>> make_min_violation_speedy_search_frontier(
        UtilityPtr<U> inner_utility, std::shared_ptr<model_checking::FiniteAutomaton> automaton, int final_time_step) {
        auto utility = UtilityFactory::make_lexicographic_utility(
            UtilityFactory::make_trap_state_utility(std::move(automaton), final_time_step),
            UtilityFactory::make_time_step_utility(), std::move(inner_utility));
        return std::make_shared<
            NonAccumulatingBestFirstFrontier<T, driving_corridor::utility_heuristic::LazyLexValue<int, int, U>>>(
            std::move(utility));
    }
};
} // namespace reach_flow::executors::frontiers
