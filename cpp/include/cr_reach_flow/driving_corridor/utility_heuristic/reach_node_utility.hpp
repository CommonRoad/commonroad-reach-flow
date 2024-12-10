#pragma once

namespace reach_flow::driving_corridor::utility_heuristic {
template <typename T> class ReachNodeUtility {
  public:
    virtual ~ReachNodeUtility() = default;

    /**
     * Compute the utility of the given reach node.
     *
     * @param reach_node The reach node.
     * @return The utility of the reach node.
     */
    virtual double compute_utility(const T &reach_node) const = 0;
};
} // namespace reach_flow::driving_corridor::utility_heuristic
