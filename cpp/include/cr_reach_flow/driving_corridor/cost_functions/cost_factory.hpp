#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/lexicographic_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/neg_exp_sum_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/predictive_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/sum_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/time_step_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/trap_state_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/weighted_mean_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/weighted_sum_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/area_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/cached_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/predictive_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/reach_node_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/reach_set_predictor.hpp"
#include "cr_reach_flow/model_checking/finite_automaton.hpp"

#include <concepts>
#include <memory>
#include <optional>

namespace reach_flow::driving_corridor::cost_functions {
template <typename T> class CostFactory {
  private:
    std::optional<std::shared_ptr<ReachSetPredictor<T>>> reach_set_predictor;

  public:
    /**
     * Create a cost factory with the given default reach set predictor.
     *
     * @param reach_set_predictor The default reach set predictor to use for predictive cost. May be std::nullopt to
     *     indicate that no default predictor is available.
     */
    explicit CostFactory(std::optional<std::shared_ptr<ReachSetPredictor<T>>> reach_set_predictor = std::nullopt)
        : reach_set_predictor(std::move(reach_set_predictor)) {}

    /**
     * Create a cost function that is based on the drivable area of the reach node.
     *
     * @return The area cost function.
     */
    static std::shared_ptr<reach_node::ReachNodeCost<T>> make_area_cost() {
        return std::make_shared<reach_node::AreaCost<T>>();
    }

    /**
     * Convert a given cost function into a cached cost function that caches computed values.
     *
     * @param inner The inner cost function to use.
     * @return The cached cost function.
     */
    static std::shared_ptr<reach_node::ReachNodeCost<T>>
    make_cached_cost(std::shared_ptr<reach_node::ReachNodeCost<T>> inner) {
        return std::make_shared<reach_node::CachedCost<T>>(std::move(inner));
    }

    /**
     * Convert a given cost function into a predictive cost function that estimates future cost.
     *
     * @param inner The inner cost function to use.
     * @param reach_set_predictor The reach set predictor to use for future predictions.
     * @param future_weight The weight of the future cost in the overall cost.
     * @return The predictive cost function.
     */
    static std::shared_ptr<reach_node::ReachNodeCost<T>>
    make_predictive_cost(std::shared_ptr<reach_node::ReachNodeCost<T>> inner,
                         std::optional<std::shared_ptr<ReachSetPredictor<T>>> reach_set_predictor,
                         double future_weight = 0.5) {
        if (!reach_set_predictor.has_value()) {
            throw std::invalid_argument("No predictor provided for predictive cost.");
        }
        return std::make_shared<reach_node::PredictiveCost<T>>(std::move(inner), std::move(reach_set_predictor.value()),
                                                               future_weight);
    }

    /**
     * Convert a given cost function into a predictive cost function that estimates future cost.
     *
     * Uses the default reach set predictor provided at construction time.
     *
     * @param inner The inner cost function to use.
     * @param future_weight The weight of the future cost in the overall cost.
     * @return The predictive cost function.
     */
    std::shared_ptr<reach_node::ReachNodeCost<T>>
    make_predictive_cost(std::shared_ptr<reach_node::ReachNodeCost<T>> inner, double future_weight = 0.5) const {
        return make_predictive_cost(inner, reach_set_predictor, future_weight);
    }

    /**
     * Convert a reach node cost into a connected component cost that computes the sum of the costs of the
     * reach nodes in the connected component.
     *
     * @param reach_node_cost The reach node cost function.
     * @return The connected component cost function.
     */
    static std::shared_ptr<connected_component::ConnectedComponentCost<T, double>>
    make_sum_cost(std::shared_ptr<reach_node::ReachNodeCost<T>> reach_node_cost) {
        return std::make_shared<connected_component::SumCost<T>>(std::move(reach_node_cost));
    }

    /**
     * Convert a reach node cost into a connected component cost that computes the negative exponential sum of the
     * costs of the reach nodes in the connected component.
     *
     * @param reach_node_cost The reach node cost function.
     * @param weight The weight of the negative exponential sum.
     * @return The connected component cost function.
     */
    static std::shared_ptr<connected_component::ConnectedComponentCost<T, double>>
    make_neg_exp_sum_cost(std::shared_ptr<reach_node::ReachNodeCost<T>> reach_node_cost, double weight = 1.0) {
        return std::make_shared<connected_component::NegExpSumCost<T>>(std::move(reach_node_cost), weight);
    }

    /**
     * Convert a reach node cost into a connected component cost that computes the weighted mean of the costs
     * of the reach nodes in the connected component.
     *
     * The drivable area of the reach node is used as the weight.
     *
     * @param reach_node_cost The reach node cost function.
     * @return The connected component cost function.
     */
    static std::shared_ptr<connected_component::ConnectedComponentCost<T, double>>
    make_weighted_mean_cost(std::shared_ptr<reach_node::ReachNodeCost<T>> reach_node_cost) {
        return std::make_shared<connected_component::WeightedMeanCost<T>>(std::move(reach_node_cost));
    }

    /**
     * Create a cost function that returns the time step of the reach node.
     *
     * @return The time step cost function.
     */
    static std::shared_ptr<connected_component::ConnectedComponentCost<T, int>> make_time_step_cost() {
        return std::make_shared<connected_component::TimeStepCost<T>>();
    }

    /**
     * Create a cost function that returns the number of non-trapped specification automaton states.
     *
     * @param automaton The specification automaton.
     * @param final_time_step The final time step of the reachability analysis.
     * @return The time step cost function.
     */
    static std::shared_ptr<connected_component::ConnectedComponentCost<T, int>>
    make_trap_state_cost(std::shared_ptr<model_checking::FiniteAutomaton> automaton, int final_time_step) {
        return std::make_shared<connected_component::TrapStateCost<T>>(std::move(automaton), final_time_step);
    }

    /**
     * Convert a given cost function into a predictive cost function that estimates future cost.
     *
     * We estimate future costs by considering the component graph of the previous planning cycle.
     *
     * @param inner The inner cost function to use.
     * @param component_graph_prev_cycle The component graph of the previous planning cycle.
     * @param time_step_offset The time step offset to the previous planning cycle.
     * @param cost_clamp The maximum cost value to return.
     * @return The predictive cost function.
     */
    static std::shared_ptr<connected_component::ConnectedComponentCost<T, double>>
    make_predictive_cost(std::shared_ptr<connected_component::ConnectedComponentCost<T, double>> inner,
                         std::shared_ptr<graphs::ComponentGraph<T>> component_graph_prev_cycle,
                         int time_step_offset = 1,
                         double cost_clamp = connected_component::PredictiveCost<T>::DEFAULT_CLAMP) {
        return std::make_shared<connected_component::PredictiveCost<T>>(
            std::move(inner), std::move(component_graph_prev_cycle), time_step_offset, cost_clamp);
    }

    /**
     * Create a weighted sum cost function that accumulates several sub-costs with different weights.
     *
     * @param weighted_cost_functions The sub-costs with their corresponding weights.
     * @return The weighted sum cost function.
     */
    static std::shared_ptr<connected_component::ConnectedComponentCost<T, double>> make_weighted_sum_cost(
        std::vector<std::pair<double, std::shared_ptr<connected_component::ConnectedComponentCost<T, double>>>>
            weighted_cost_functions) {
        return std::make_shared<connected_component::WeightedSumCost<T>>(std::move(weighted_cost_functions));
    }

    /**
     * Create a lexicographic cost function that combines multiple connected component cost functions in
     * lexicographic order.
     *
     * @tparam Us Return types of the cost functions.
     * @param cost_functionss The cost functions to combine.
     * @return The lexicographic cost function.
     */
    template <std::totally_ordered... Us>
    static std::shared_ptr<connected_component::ConnectedComponentCost<T, LazyLexValue<Us...>>>
    make_lexicographic_cost(std::shared_ptr<connected_component::ConnectedComponentCost<T, Us>>... cost_functionss) {
        return std::make_shared<connected_component::LexicographicCost<T, Us...>>(std::move(cost_functionss)...);
    }
};
} // namespace reach_flow::driving_corridor::cost_functions
