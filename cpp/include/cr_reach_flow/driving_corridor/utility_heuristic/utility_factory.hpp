#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/lexicographic_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/sum_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/time_step_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/trap_state_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/weighted_mean_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node/area_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node/cached_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node/predictive_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node/reach_node_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_set_predictor.hpp"
#include "cr_reach_flow/model_checking/finite_automaton.hpp"

#include <concepts>
#include <memory>
#include <optional>

namespace reach_flow::driving_corridor::utility_heuristic {
template <typename T> class UtilityFactory {
  private:
    std::optional<std::shared_ptr<ReachSetPredictor<T>>> reach_set_predictor;

  public:
    /**
     * Create a utility factory with the given default reach set predictor.
     *
     * @param reach_set_predictor The default reach set predictor to use for predictive utility. May be std::nullopt to
     *     indicate that no default predictor is available.
     */
    explicit UtilityFactory(std::optional<std::shared_ptr<ReachSetPredictor<T>>> reach_set_predictor = std::nullopt)
        : reach_set_predictor(std::move(reach_set_predictor)) {}

    /**
     * Create a utility heuristic that is based on the drivable area of the reach node.
     *
     * @return The area utility heuristic.
     */
    std::shared_ptr<reach_node::ReachNodeUtility<T>> make_area_utility() const {
        return std::make_shared<reach_node::AreaUtility<T>>();
    }

    /**
     * Convert a given utility heuristic into a cached utility heuristic that caches computed values.
     *
     * @param inner The inner utility heuristic to use.
     * @return The cached utility heuristic.
     */
    std::shared_ptr<reach_node::ReachNodeUtility<T>>
    make_cached_utility(std::shared_ptr<reach_node::ReachNodeUtility<T>> inner) const {
        return std::make_shared<reach_node::CachedUtility<T>>(std::move(inner));
    }

    /**
     * Convert a given utility heuristic into a predictive utility heuristic that estimates future utility.
     *
     * @param inner The inner utility heuristic to use.
     * @param reach_set_predictor The reach set predictor to use for future predictions.
     * @param future_weight The weight of the future utility in the overall utility.
     * @return The predictive utility heuristic.
     */
    std::shared_ptr<reach_node::ReachNodeUtility<T>>
    make_predictive_utility(std::shared_ptr<reach_node::ReachNodeUtility<T>> inner,
                            std::optional<std::shared_ptr<ReachSetPredictor<T>>> reach_set_predictor,
                            double future_weight = 0.5) const {
        if (!reach_set_predictor.has_value()) {
            throw std::invalid_argument("No predictor provided for predictive utility.");
        }
        return std::make_shared<reach_node::PredictiveUtility<T>>(
            std::move(inner), std::move(reach_set_predictor.value()), future_weight);
    }

    /**
     * Convert a given utility heuristic into a predictive utility heuristic that estimates future utility.
     *
     * Uses the default reach set predictor provided at construction time.
     *
     * @param inner The inner utility heuristic to use.
     * @param future_weight The weight of the future utility in the overall utility.
     * @return The predictive utility heuristic.
     */
    std::shared_ptr<reach_node::ReachNodeUtility<T>>
    make_predictive_utility(std::shared_ptr<reach_node::ReachNodeUtility<T>> inner, double future_weight = 0.5) const {
        return make_predictive_utility(inner, reach_set_predictor, future_weight);
    }

    /**
     * Convert a reach node utility into a connected component utility that computes the sum of the utilities of the
     * reach nodes in the connected component.
     *
     * @param reach_node_utility The reach node utility heuristic.
     * @return The connected component utility heuristic.
     */
    std::shared_ptr<connected_component::ConnectedComponentUtility<T, double>>
    make_sum_utility(std::shared_ptr<reach_node::ReachNodeUtility<T>> reach_node_utility) const {
        return std::make_shared<connected_component::SumUtility<T>>(std::move(reach_node_utility));
    }

    /**
     * Convert a reach node utility into a connected component utility that computes the weighted mean of the utilities
     * of the reach nodes in the connected component.
     *
     * The drivable area of the reach node is used as the weight.
     *
     * @param reach_node_utility The reach node utility heuristic.
     * @return The connected component utility heuristic.
     */
    std::shared_ptr<connected_component::ConnectedComponentUtility<T, double>>
    make_weighted_mean_utility(std::shared_ptr<reach_node::ReachNodeUtility<T>> reach_node_utility) const {
        return std::make_shared<connected_component::WeightedMeanUtility<T>>(std::move(reach_node_utility));
    }

    /**
     * Create a utility heuristic that returns the time step of the reach node.
     *
     * @return The time step utility heuristic.
     */
    std::shared_ptr<connected_component::ConnectedComponentUtility<T, int>> make_time_step_utility() const {
        return std::make_shared<connected_component::TimeStepUtility<T>>();
    }

    /**
     * Create a utility heuristic that returns the number of non-trapped specification automaton states.
     *
     * @param automaton The specification automaton.
     * @param final_time_step The final time step of the reachability analysis.
     * @return The time step utility heuristic.
     */
    std::shared_ptr<connected_component::ConnectedComponentUtility<T, int>>
    make_trap_state_utility(std::shared_ptr<model_checking::FiniteAutomaton> automaton, int final_time_step) const {
        return std::make_shared<connected_component::TrapStateUtility<T>>(std::move(automaton), final_time_step);
    }

    /**
     * Create a lexicographic utility heuristic that combines multiple connected component utility heuristics in
     * lexicographic order.
     *
     * @tparam Us Return types of the utility heuristics.
     * @param utility_heuristics The utility heuristics to combine.
     * @return The lexicographic utility heuristic.
     */
    template <std::totally_ordered... Us>
    std::shared_ptr<connected_component::ConnectedComponentUtility<T, connected_component::LazyLexValue<T, Us...>>>
    make_lexicographic_utility(
        std::shared_ptr<connected_component::ConnectedComponentUtility<T, Us>>... utility_heuristics) const {
        return std::make_shared<connected_component::LexicographicUtility<T, Us...>>(std::move(utility_heuristics)...);
    }

    /**
     * Create a utility heuristic for speedy search, i.e., one that prefers time progress over the given utility.
     *
     * @tparam U Return type of the utility heuristic.
     * @param utility_heuristic The utility heuristic to use for breaking ties in time progress.
     * @return The speedy search utility heuristic.
     */
    template <std::totally_ordered U>
    std::shared_ptr<connected_component::ConnectedComponentUtility<T, connected_component::LazyLexValue<T, int, U>>>
    make_speedy_search_utility(
        std::shared_ptr<connected_component::ConnectedComponentUtility<T, U>> utility_heuristic) const {
        return make_lexicographic_utility(make_time_step_utility(), std::move(utility_heuristic));
    }

    /**
     * Create a utility heuristic for speedy minimum violation reachability analysis.
     *
     * This heuristic prefers rule satisfaction over time progress over the given utility.
     *
     * @tparam U Return type of the utility heuristic.
     * @param utility_heuristic The utility heuristic to use for breaking ties in time progress.
     * @param automaton The specification automaton of the traffic rules.
     * @param final_time_step The final time step of the reachability analysis.
     * @return The speedy search utility heuristic for minimum violation analysis.
     */
    template <std::totally_ordered U> std::shared_ptr<
        connected_component::ConnectedComponentUtility<T, connected_component::LazyLexValue<T, int, int, U>>>
    make_speedy_search_min_violation_utility(
        std::shared_ptr<connected_component::ConnectedComponentUtility<T, U>> utility_heuristic,
        std::shared_ptr<model_checking::FiniteAutomaton> automaton, int final_time_step) const {
        return make_lexicographic_utility(make_trap_state_utility(std::move(automaton), final_time_step),
                                          make_time_step_utility(), std::move(utility_heuristic));
    }
};
} // namespace reach_flow::driving_corridor::utility_heuristic
