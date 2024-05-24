#pragma once

#include "cr_reach_flow/data_structure/reach_graph.hpp"
#include "cr_reach_flow/executors/tracks_parents.hpp"
#include "cr_reach_flow/initializers/node_initializer.hpp"
#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <commonroad_cpp/obstacle/state.h>

#include <algorithm>
#include <optional>
#include <ranges>
#include <unordered_map>
#include <utility>
#include <vector>

namespace reach_flow::executors {
template <TracksParents T> class ReachExecutor {
  private:
    using TVector = std::vector<std::shared_ptr<T>>;

    std::shared_ptr<reach_flow::initializers::NodeInitializer<T>> initializer;
    std::optional<int> initialized_time_step{std::nullopt};

    std::shared_ptr<reach_flow::layers::Layer<T>> layer;

    std::unordered_map<int, TVector> nodes_over_time;

  public:
    /**
     * Create a reachability analysis executor.
     *
     * @param initializer Initializer object to determine the initial reachable sets from the initial state.
     * @param processing_layer Processing layer indicating the actions for each time step.
     */
    ReachExecutor(std::shared_ptr<reach_flow::initializers::NodeInitializer<T>> initializer,
                  std::shared_ptr<reach_flow::layers::Layer<T>> processing_layer);

    /**
     * Get a mutable reference to the nodes representing the reachable set at a specific time step.
     *
     * @param time_step The time step.
     * @return A mutable reference to the nodes at the given time step.
     */
    const TVector &get_nodes(int time_step) const { return nodes_over_time.at(time_step); }

    /**
     * Initialize the reachability analysis executor with the given initial state.
     *
     * @param state The initial state.
     */
    void initialize(const State &state);

    /**
     * Compute the reachable sets for the given time step.
     *
     * @param time_step The time step.
     */
    void compute(int time_step);

    /**
     * Compute the reachable sets between the time steps start and end (inclusive).
     *
     * @param start The start time step (inclusive).
     * @param end The end time step (inclusive).
     */
    void compute(int start, int end);

    /**
     * Create a reachability graph from the computed reachable sets.
     *
     * @return The reachability graph.
     */
    reach_flow::data_structure::ReachGraph<T> create_reach_graph() const {
        // TODO: Apply post-processing
        return reach_flow::data_structure::ReachGraph<T>{nodes_over_time};
    }

    /**
     * Create a reachability graph by moving the computed reachable sets.
     *
     * @return The reachability graph.
     */
    reach_flow::data_structure::ReachGraph<T> into_reach_graph() {
        // TODO: Apply post-processing
        return reach_flow::data_structure::ReachGraph<T>{std::move(nodes_over_time)};
    }
};

template <TracksParents T>
ReachExecutor<T>::ReachExecutor(std::shared_ptr<reach_flow::initializers::NodeInitializer<T>> initializer,
                                std::shared_ptr<reach_flow::layers::Layer<T>> processing_layer)
    : initializer(std::move(initializer)), layer(std::move(processing_layer)) {}

template <TracksParents T> void ReachExecutor<T>::initialize(const State &state) {
    auto time_step = static_cast<int>(state.getTimeStep());

    auto initial_nodes = initializer->initialize(state);
    // The initial nodes have no parents
    for (auto &node : initial_nodes) {
        node.set_parent_ids(std::unordered_set<size_t>{});
    }
    auto processed_nodes = layer->process_all(time_step, initial_nodes, true);
    nodes_over_time.clear(); // Overwrite previously computed sets, if any
    nodes_over_time.reserve(processed_nodes.size());
    std::ranges::move(processed_nodes |
                          std::views::transform([](auto node) { return std::make_shared<T>(std::move(node)); }),
                      std::back_inserter(nodes_over_time[time_step]));
}

template <TracksParents T> void ReachExecutor<T>::compute(int time_step) {
    if (nodes_over_time.find(time_step - 1) == nodes_over_time.end()) {
        throw std::invalid_argument("Reachable sets for the previous time step (" + std::to_string(time_step - 1) +
                                    ") are not computed yet. Call initialize() to compute the initial reachable sets.");
    }

    const auto &previous_nodes = nodes_over_time.at(time_step - 1);

    // Deep copy of the previous sets
    std::vector<T> new_nodes;
    new_nodes.reserve(previous_nodes.size());
    for (size_t i = 0; i < previous_nodes.size(); ++i) {
        // Copy node
        auto new_node = *previous_nodes[i];
        auto &parents = new_node.get_parent_ids();
        parents.clear();
        parents.emplace(i);
        new_nodes.emplace_back(std::move(new_node));
    }

    auto processed = layer->process_all(time_step, new_nodes, false);
    nodes_over_time[time_step].clear(); // Overwrite previously computed sets, if any
    nodes_over_time[time_step].reserve(processed.size());
    std::ranges::move(processed | std::views::transform([](auto node) { return std::make_shared<T>(std::move(node)); }),
                      std::back_inserter(nodes_over_time[time_step]));
}

template <TracksParents T> void ReachExecutor<T>::compute(int start, int end) {
    for (auto step = start; step <= end; ++step) {
        compute(step);
    }
}

} // namespace reach_flow::executors
