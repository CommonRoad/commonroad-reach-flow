#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/lazy_lex_value.hpp"

#include <memory>

namespace reach_flow::driving_corridor::utility_heuristic::connected_component {
template <typename T, std::totally_ordered... Us> class LexicographicUtility
    : public ConnectedComponentUtility<T, LazyLexValue<Us...>> {
  private:
    std::tuple<std::shared_ptr<ConnectedComponentUtility<T, Us>>...> utility_heuristics;

  public:
    /**
     * Create a lexicographic utility heuristic.
     *
     * The lexicographic heuristic is a meta-heuristic that depends on several sub-heuristics.
     * To evaluate the lexicographic utility, all sub-heuristics are evaluated and stored in a tuple
     * according to the order of the sub-heuristics given here.
     * Thus, we impose a lexicographic ordering of the sub-heuristics.
     *
     * @param utility_heuristics The sub-heuristics.
     */
    explicit LexicographicUtility(std::shared_ptr<ConnectedComponentUtility<T, Us>>... utility_heuristics)
        : utility_heuristics(std::make_tuple(std::move(utility_heuristics)...)) {}

    /**
     * Compute the utility of the given connected component.
     *
     * @param conn_comp The connected component.
     * @param time_step The current time step.
     * @return The utility of the connected component according to the utility heuristics.
     */
    LazyLexValue<Us...> compute_utility(const std::unordered_set<std::shared_ptr<T>> &conn_comp,
                                        int time_step) override;
};

template <typename T, std::totally_ordered... Us> LazyLexValue<Us...>
LexicographicUtility<T, Us...>::compute_utility(const std::unordered_set<std::shared_ptr<T>> &conn_comp,
                                                int time_step) {
    // Create a pointer to the connected component to avoid copying for each sub-heuristic
    auto conn_comp_ptr = std::make_shared<std::unordered_set<std::shared_ptr<T>>>(conn_comp);
    return LazyLexValue{std::apply(
        [&conn_comp_ptr, &time_step](const auto &...heuristics) {
            return std::make_tuple(std::function([heuristics, conn_comp_ptr, time_step] {
                return heuristics->compute_utility(*conn_comp_ptr, time_step);
            })...);
        },
        utility_heuristics)};
}

} // namespace reach_flow::driving_corridor::utility_heuristic::connected_component
