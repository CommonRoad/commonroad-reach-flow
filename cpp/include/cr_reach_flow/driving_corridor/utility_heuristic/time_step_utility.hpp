#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node_utility.hpp"

namespace reach_flow::driving_corridor::utility_heuristic {
template <typename T> class TimeStepUtility : public ReachNodeUtility<T, int> {
  public:
    /**
     * Return the time step of the reach node.
     *
     * @param reach_node The reach node. (irrelevant for this heuristic)
     * @param time_step The current time step.
     * @return The current time step.
     */
    int compute_utility(const T &reach_node, int time_step) const override { return time_step; }
};
} // namespace reach_flow::driving_corridor::utility_heuristic
