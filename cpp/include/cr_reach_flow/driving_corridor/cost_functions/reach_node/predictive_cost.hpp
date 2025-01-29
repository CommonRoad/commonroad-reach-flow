#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/reach_node_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/reach_set_predictor.hpp"

#include <numeric>

namespace reach_flow::driving_corridor::cost_functions::reach_node {
template <typename T> class PredictiveCost : public ReachNodeCost<T> {
  private:
    const std::shared_ptr<ReachNodeCost<T>> cost_functions;
    const std::shared_ptr<ReachSetPredictor<T>> reach_set_predictor;
    const double future_weight;
    const double now_weight;

  public:
    /**
     * Construct a predictive cost configured with the given reach node cost and reach set predictor.
     *
     * @param cost_functions The cost function to use.
     * @param reach_set_predictor The reach set predictor to use.
     * @param future_weight The weight of the future cost in the overall cost.
     */
    PredictiveCost(std::shared_ptr<ReachNodeCost<T>> cost_functions,
                   std::shared_ptr<ReachSetPredictor<T>> reach_set_predictor, double future_weight)
        : cost_functions(std::move(cost_functions)), reach_set_predictor(std::move(reach_set_predictor)),
          future_weight(future_weight), now_weight(1.0 - future_weight) {
        if (future_weight < 0.0 || future_weight > 1.0) {
            throw std::invalid_argument("Future weight must be in the range [0, 1].");
        }
    }

    /**
     * Compute the cost of the given reach node at the current time step.
     *
     * The cost is computed as a weighted sum of the current cost and the average future cost according to the
     * future evolution of the reach node as estimated by the predictor.
     *
     * @param reach_node The reach node.
     * @param time_step The current time step.
     * @return The cost of the reach node.
     */
    double compute_cost(const std::shared_ptr<T> &reach_node, int time_step) override;
};

template <typename T> double PredictiveCost<T>::compute_cost(const std::shared_ptr<T> &reach_node, int time_step) {
    auto now = cost_functions->compute_cost(reach_node, time_step);
    auto future_evolution = reach_set_predictor->predict_reach_node_evolution(time_step, reach_node);
    auto future_sum = std::transform_reduce(
        future_evolution.begin(), future_evolution.end(), 0.0, std::plus(),
        [this](const auto &pair) { return cost_functions->compute_cost(pair.second, pair.first); });
    auto future = future_sum / future_evolution.size();
    return now_weight * now + future_weight * future;
}
} // namespace reach_flow::driving_corridor::cost_functions::reach_node
