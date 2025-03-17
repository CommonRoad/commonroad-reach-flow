#pragma once

#include "cr_reach_flow/executors/reach_node_tracker.hpp"

#include <optional>
#include <utility>
#include <vector>

namespace reach_flow::executors::frontiers {
template <typename T> class Frontier {
  public:
    virtual ~Frontier() = default;

    /**
     * Get the number of connected components in the frontier.
     *
     * @return The number of connected components.
     */
    virtual size_t size() = 0;

    /**
     * Add reach nodes to the frontier.
     *
     * @param time_step The time step of the reach nodes.
     * @param nodes The reach nodes to add.
     */
    virtual void add(int time_step, std::vector<ReachNodeTracker<T>> nodes) = 0;

    /**
     * Select reach nodes in the specified time range and remove them from the frontier.
     *
     * @param start The smallest time step to look for reach nodes.
     * @param end The largest time step to look for reach nodes.
     * @return The selected time step and reach nodes or std::nullopt if no reach nodes are available.
     */
    virtual std::optional<std::pair<int, std::vector<ReachNodeTracker<T>>>> pop_next_nodes(int start, int end) = 0;
};
} // namespace reach_flow::executors::frontiers
