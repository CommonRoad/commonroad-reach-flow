#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/lazy_lex_value.hpp"

#include <memory>

namespace reach_flow::driving_corridor::cost_functions::connected_component {
template <typename T, std::totally_ordered... Us> class LexicographicCost
    : public ConnectedComponentCost<T, LazyLexValue<Us...>> {
  private:
    std::tuple<std::shared_ptr<ConnectedComponentCost<T, Us>>...> cost_functionss;

  public:
    /**
     * Create a lexicographic cost function.
     *
     * The lexicographic cost is a meta-cost that depends on several sub-costs.
     * To evaluate the lexicographic cost, all sub-costs are evaluated and stored in a tuple
     * according to the order of the sub-costs given here.
     * Thus, we impose a lexicographic ordering of the sub-costs.
     *
     * @param cost_functionss The sub-costs.
     */
    explicit LexicographicCost(std::shared_ptr<ConnectedComponentCost<T, Us>>... cost_functionss)
        : cost_functionss(std::make_tuple(std::move(cost_functionss)...)) {}

    /**
     * Compute the cost of the given connected component.
     *
     * @param conn_comp The connected component.
     * @param time_step The current time step.
     * @return The cost of the connected component according to the cost functions.
     */
    LazyLexValue<Us...> compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) override;
};

template <typename T, std::totally_ordered... Us> LazyLexValue<Us...>
LexicographicCost<T, Us...>::compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) {
    // Create a pointer to the connected component to avoid copying for each sub-cost
    auto conn_comp_ptr = std::make_shared<std::unordered_set<std::shared_ptr<T>>>(conn_comp);
    return std::apply(
        [&conn_comp_ptr, &time_step](const auto &...costs) {
            return LazyLexValue{std::function(
                [costs, conn_comp_ptr, time_step] { return costs->compute_cost(*conn_comp_ptr, time_step); })...};
        },
        cost_functionss);
}

} // namespace reach_flow::driving_corridor::cost_functions::connected_component
