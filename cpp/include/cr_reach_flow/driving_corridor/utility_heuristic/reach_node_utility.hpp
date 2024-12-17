#pragma once

#include <concepts>

namespace reach_flow::driving_corridor::utility_heuristic {
template <typename T, std::totally_ordered U> class ReachNodeUtility {
  public:
    virtual ~ReachNodeUtility() = default;

    /**
     * Compute the utility of the given reach node at the current time step.
     *
     * @param reach_node The reach node.
     * @param time_step The current time step.
     * @return The utility of the reach node.
     */
    virtual U compute_utility(const T &reach_node, int time_step) const = 0;
};
} // namespace reach_flow::driving_corridor::utility_heuristic
