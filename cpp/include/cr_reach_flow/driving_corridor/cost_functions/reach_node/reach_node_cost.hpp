#pragma once

#include <memory>

namespace reach_flow::driving_corridor::cost_functions::reach_node {
template <typename T> class ReachNodeCost {
  public:
    virtual ~ReachNodeCost() = default;

    /**
     * Compute the cost of the given reach node at the current time step.
     *
     * @param reach_node The reach node.
     * @param time_step The current time step.
     * @return The cost of the reach node.
     */
    virtual double compute_cost(const std::shared_ptr<T> &reach_node, int time_step) = 0;
};
} // namespace reach_flow::driving_corridor::cost_functions::reach_node
