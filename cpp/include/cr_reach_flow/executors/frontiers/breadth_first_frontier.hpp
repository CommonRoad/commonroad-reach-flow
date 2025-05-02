#pragma once

#include "cr_reach_flow/driving_corridor/connected_component_extractor.hpp"
#include "cr_reach_flow/executors/frontiers/frontier.hpp"
#include "cr_reach_flow/executors/reach_node_tracker.hpp"

#include <algorithm>
#include <optional>
#include <ranges>
#include <utility>
#include <vector>

namespace reach_flow::executors::frontiers {

template <typename T> class BreadthFirstFrontier : public Frontier<T> {
  private:
    int frontier_time_step{0};
    std::optional<size_t> frontier_size{0};
    std::vector<ReachNodeTracker<T>> frontier_nodes;

  public:
    size_t size() override {
        if (frontier_size.has_value()) {
            return frontier_size.value();
        }
        // Size has to return the number of connected components in the frontier
        // However, we don't have them directly available here, so we need to compute them
        auto reach_nodes = frontier_nodes | std::views::transform([](const auto &node) { return node.node; });
        auto conn_comps = driving_corridor::ConnectedComponentExtractor<T>::connected_components_by_annotation(
            {reach_nodes.begin(), reach_nodes.end()});
        frontier_size = conn_comps.size();
        return frontier_size.value();
    }

    void add(int time_step, std::vector<ReachNodeTracker<T>> nodes) override;

    /**
     * Return all nodes currently in the frontier and clear it if the time step is within the specified range.
     *
     * @param start The smallest time step to look for reach nodes.
     * @param end The largest time step to look for reach nodes.
     * @return The selected time step and reach nodes or std::nullopt if no reach nodes are available.
     */
    std::optional<std::pair<int, std::vector<ReachNodeTracker<T>>>> pop_next_nodes(int start, int end) override;
};

template <typename T> void BreadthFirstFrontier<T>::add(int time_step, std::vector<ReachNodeTracker<T>> nodes) {
    if (time_step != frontier_time_step) {
        if (!frontier_nodes.empty()) {
            throw std::runtime_error("Frontier was not emptied before adding new nodes of a different time step.");
        }
        frontier_time_step = time_step;
    }
    frontier_nodes.reserve(frontier_nodes.size() + nodes.size());
    std::ranges::move(nodes, std::back_inserter(frontier_nodes));
    // Reset the size of the frontier, since we added new nodes
    frontier_size = std::nullopt;
}

template <typename T> std::optional<std::pair<int, std::vector<ReachNodeTracker<T>>>>
BreadthFirstFrontier<T>::pop_next_nodes(int start, int end) {
    if (frontier_nodes.empty() || frontier_time_step < start || frontier_time_step > end) {
        return std::nullopt;
    }
    frontier_size = 0;
    return {{frontier_time_step, std::move(frontier_nodes)}};
}

} // namespace reach_flow::executors::frontiers
