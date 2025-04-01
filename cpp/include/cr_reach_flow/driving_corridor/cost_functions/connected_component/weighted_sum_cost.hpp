#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"

#include <memory>
#include <numeric>
#include <utility>
#include <vector>

namespace reach_flow::driving_corridor::cost_functions::connected_component {
template <typename T> class WeightedSumCost : public ConnectedComponentCost<T, double> {
  private:
    std::vector<std::pair<double, std::shared_ptr<ConnectedComponentCost<T, double>>>> weighted_cost_functions;

  public:
    /**
     * Create a weighted sum cost function.
     *
     * The weighted sum cost is a meta-cost that depends on several sub-costs.
     * To evaluate the weighted sum cost, all sub-costs are evaluated and summed up, each multiplied with its weight.
     * Formally, given sub-costs $c_i$ with weights $w_i$, the weighted sum cost is $\sum_i w_i c_i$.
     *
     * @param weighted_cost_functions The sub-costs with their corresponding weights.
     */
    explicit WeightedSumCost(
        std::vector<std::pair<double, std::shared_ptr<ConnectedComponentCost<T, double>>>> weighted_cost_functions)
        : weighted_cost_functions(std::move(weighted_cost_functions)) {}

    WeightedSumCost(std::initializer_list<std::pair<double, std::shared_ptr<ConnectedComponentCost<T, double>>>>
                        weighted_cost_functions)
        : WeightedSumCost(std::vector(weighted_cost_functions)) {}

    /**
     * Compute the cost of the given connected component.
     *
     * @param conn_comp The connected component.
     * @param time_step The current time step.
     * @return The cost of the connected component according to the cost functions.
     */
    double compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) override;
};

template <typename T>
double WeightedSumCost<T>::compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) {
    return std::transform_reduce(weighted_cost_functions.cbegin(), weighted_cost_functions.cend(), 0.0, std::plus{},
                                 [&conn_comp, &time_step](const auto &weighted_cost_function) {
                                     const auto &[weight, cost_function] = weighted_cost_function;
                                     return weight * cost_function->compute_cost(conn_comp, time_step);
                                 });
}

} // namespace reach_flow::driving_corridor::cost_functions::connected_component
