#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/area_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/lexicographic_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/neg_exp_sum_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/predictive_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/sum_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/time_step_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/trap_state_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/weighted_mean_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/weighted_sum_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/cached_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/mean_v_lon_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/reach_node_cost.hpp"
#include "cr_reach_flow/model_checking/finite_automaton.hpp"

#include <concepts>
#include <memory>

namespace reach_flow::driving_corridor::cost_functions {
template <typename T> class CostFactory {
  public:
    /**
     * Create a cost function that is based on the average longitudinal velocity of the reach node.
     *
     * @return The area cost function.
     */
    static std::shared_ptr<reach_node::ReachNodeCost<T>> make_mean_v_lon_cost() {
        return std::make_shared<reach_node::MeanVLonCost<T>>();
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
     * Create a cost function that is based on the drivable area of the connected component.
     *
     * Uses a negative exponential function to return higher costs for smaller areas.
     *
     * @param weight The weight of the negative exponential.
     * @param overlap_free If true, the cost function assumes that the connected component is always overlap-free.
     * @return The area cost function.
     */
    static std::shared_ptr<connected_component::ConnectedComponentCost<T, double>>
    make_area_cost(double weight = 1.0, bool overlap_free = false) {
        return std::make_shared<connected_component::AreaCost<T>>(weight, overlap_free);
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
    static std::shared_ptr<connected_component::ConnectedComponentCost<T, size_t>>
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
     * @param minimal_intersection_area Determines when a connected component matches another connected component in the
     *      graph of the previous cycle.
     * @return The predictive cost function.
     */
    static std::shared_ptr<connected_component::ConnectedComponentCost<T, double>>
    make_predictive_cost(std::shared_ptr<connected_component::ConnectedComponentCost<T, double>> inner,
                         std::shared_ptr<graphs::ComponentGraph<T>> component_graph_prev_cycle,
                         int time_step_offset = 1,
                         double cost_clamp = connected_component::PredictiveCost<T>::DEFAULT_CLAMP,
                         double minimal_intersection_area = connected_component::PredictiveCost<T>::DEFAULT_AREA) {
        return std::make_shared<connected_component::PredictiveCost<T>>(
            std::move(inner), std::move(component_graph_prev_cycle), time_step_offset, cost_clamp,
            minimal_intersection_area);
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
