#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node/reach_node_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_set_predictor.hpp"

#include <numeric>

namespace reach_flow::driving_corridor::utility_heuristic::reach_node {
template <typename T> class PredictiveUtility : public ReachNodeUtility<T> {
  private:
    const std::shared_ptr<ReachNodeUtility<T>> utility_heuristic;
    const std::shared_ptr<ReachSetPredictor<T>> reach_set_predictor;
    const double future_weight;
    const double now_weight;

  public:
    /**
     * Construct a predictive utility configured with the given reach node utility and reach set predictor.
     *
     * @param utility_heuristic The utility heuristic to use.
     * @param reach_set_predictor The reach set predictor to use.
     * @param future_weight The weight of the future utility in the overall utility.
     */
    PredictiveUtility(std::shared_ptr<ReachNodeUtility<T>> utility_heuristic,
                      std::shared_ptr<ReachSetPredictor<T>> reach_set_predictor, double future_weight = 0.5)
        : utility_heuristic(std::move(utility_heuristic)), reach_set_predictor(std::move(reach_set_predictor)),
          future_weight(future_weight), now_weight(1.0 - future_weight) {
        if (future_weight < 0.0 || future_weight > 1.0) {
            throw std::invalid_argument("Future weight must be in the range [0, 1].");
        }
    }

    /**
     * Compute the utility of the given reach node at the current time step.
     *
     * The utility is computed as a weighted sum of the current utility and the average future utility according to the
     * future evolution of the reach node as estimated by the predictor.
     *
     * @param reach_node The reach node.
     * @param time_step The current time step.
     * @return The utility of the reach node.
     */
    double compute_utility(const std::shared_ptr<T> &reach_node, int time_step) override;
};

template <typename T>
double PredictiveUtility<T>::compute_utility(const std::shared_ptr<T> &reach_node, int time_step) {
    auto now = utility_heuristic->compute_utility(reach_node, time_step);
    auto future_evolution = reach_set_predictor->predict_reach_node_evolution(time_step, reach_node);
    auto future_sum = std::transform_reduce(
        future_evolution.begin(), future_evolution.end(), 0.0, std::plus(),
        [this](const auto &pair) { return utility_heuristic->compute_utility(pair.second, pair.first); });
    auto future = future_sum / future_evolution.size();
    return now_weight * now + future_weight * future;
}
} // namespace reach_flow::driving_corridor::utility_heuristic::reach_node
