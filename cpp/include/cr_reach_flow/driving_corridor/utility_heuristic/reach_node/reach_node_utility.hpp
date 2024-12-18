#pragma once

#include <memory>

namespace reach_flow::driving_corridor::utility_heuristic::reach_node {
template <typename T> class ReachNodeUtility {
  public:
    virtual ~ReachNodeUtility() = default;

    /**
     * Compute the utility of the given reach node at the current time step.
     *
     * @param reach_node The reach node.
     * @param time_step The current time step.
     * @return The utility of the reach node.
     */
    virtual double compute_utility(const std::shared_ptr<T> &reach_node, int time_step) = 0;
};
} // namespace reach_flow::driving_corridor::utility_heuristic::reach_node
