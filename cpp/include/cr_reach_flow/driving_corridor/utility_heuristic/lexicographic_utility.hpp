#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node_utility.hpp"

#include <memory>

namespace reach_flow::driving_corridor::utility_heuristic {
template <typename T, std::totally_ordered... Us> class LexicographicUtility
    : public ReachNodeUtility<T, std::tuple<Us...>> {
  private:
    std::tuple<std::shared_ptr<ReachNodeUtility<T, Us>>...> utility_heuristics;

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
    explicit LexicographicUtility(std::shared_ptr<ReachNodeUtility<T, Us>>... utility_heuristics)
        : utility_heuristics(std::make_tuple(std::move(utility_heuristics)...)) {}

    /**
     * Compute the utility of the given reach node.
     *
     * @param reach_node The reach node.
     * @param time_step The current time step.
     * @return The utility of the reach node according to the utility heuristic.
     */
    std::tuple<Us...> compute_utility(const T &reach_node, int time_step) const override;
};

template <typename T, std::totally_ordered... Us>
std::tuple<Us...> LexicographicUtility<T, Us...>::compute_utility(const T &reach_node, int time_step) const {
    return std::apply(
        [&reach_node, time_step](const auto &...utility_heuristic) {
            return std::make_tuple(utility_heuristic->compute_utility(reach_node, time_step)...);
        },
        utility_heuristics);
}

} // namespace reach_flow::driving_corridor::utility_heuristic
