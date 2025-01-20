#pragma once

#include "cr_reach_flow/executors/tracks_parents.hpp"
#include "cr_reach_flow/initializers/node_initializer.hpp"
#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/post_processors/post_processor.hpp"
#include "cr_reach_flow/reach_graph/reach_graph.hpp"
#include "cr_reach_flow/suites/reach_suite.hpp"

#include <commonroad_cpp/obstacle/state.h>

#include <algorithm>
#include <optional>
#include <utility>
#include <vector>

namespace reach_flow::executors {
template <TracksParents T> class ReachExecutor {
  private:
    using Vertex = typename reach_graph::ReachGraph<T>::Vertex;

    std::shared_ptr<initializers::NodeInitializer<T>> initializer;

    std::shared_ptr<layers::Layer<T>> layer;

    std::optional<std::shared_ptr<post_processors::PostProcessor<T>>> post_processor;

    std::unordered_set<int> computed_time_steps;

    reach_graph::ReachGraph<T> reach_graph;

  public:
    /**
     * Create a reachability analysis executor.
     *
     * @param initializer Initializer object to determine the initial reachable sets from the initial state.
     * @param processing_layer Processing layer indicating the actions for each time step.
     * @param post_processor Optional post-processor to apply to the reachability graph.
     */
    ReachExecutor(std::shared_ptr<initializers::NodeInitializer<T>> initializer,
                  std::shared_ptr<layers::Layer<T>> processing_layer,
                  std::optional<std::shared_ptr<post_processors::PostProcessor<T>>> post_processor = std::nullopt);

    /**
     * Create a reachability analysis executor from a reachability suite.
     *
     * @param suite The reachability suite determining the initializer, processing layer, and post-processor.
     */
    explicit ReachExecutor(suites::ReachSuite<T> suite);

    /**
     * Initialize the reachability analysis with the given initial state.
     *
     * @param state The initial state.
     */
    void initialize(const State &state);

    /**
     * Compute the successors of the given vertices and add them to the reachability graph.
     *
     * @param time_step The new time step.
     * @param vertices The vertices.
     *     Undefined behavior if not all vertices are from the time step preceding the given time step.
     * @return The new vertices added to the reachability graph.
     */
    std::vector<Vertex> compute_successors(int time_step, const std::vector<Vertex> &vertices);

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
     * Apply the post-processing steps to the given reachability graph.
     *
     * @param reach_graph The reachability graph to process.
     */
    void post_process(reach_graph::ReachGraph<T> &reach_graph) const;

    /**
     * Get an immutable reference to the set of computed time steps.
     *
     * @return An immutable reference to the set of computed time steps.
     */
    const std::unordered_set<int> &get_computed_time_steps() const { return computed_time_steps; }

    /**
     * Get an immutable reference to the reachability graph.
     *
     * @return An immutable reference to the reachability graph.
     */
    const reach_graph::ReachGraph<T> &get_reach_graph() const { return reach_graph; }

    /**
     * Create a reachability graph from the computed reachable sets, applying the post-processor if available.
     *
     * @return The post-processed reachability graph.
     */
    reach_graph::ReachGraph<T> get_post_processed_reach_graph() const;
};

template <TracksParents T>
ReachExecutor<T>::ReachExecutor(std::shared_ptr<initializers::NodeInitializer<T>> initializer,
                                std::shared_ptr<layers::Layer<T>> processing_layer,
                                std::optional<std::shared_ptr<post_processors::PostProcessor<T>>> post_processor)
    : initializer(std::move(initializer)), layer(std::move(processing_layer)),
      post_processor(std::move(post_processor)) {}

template <TracksParents T> ReachExecutor<T>::ReachExecutor(suites::ReachSuite<T> suite)
    : ReachExecutor(std::move(suite.initializer), std::move(suite.processing_layer), std::move(suite.post_processor)) {}

template <TracksParents T> void ReachExecutor<T>::initialize(const State &state) {
    // Clear the reachability graph
    reach_graph = reach_graph::ReachGraph<T>{};

    auto time_step = static_cast<int>(state.getTimeStep());

    auto initial_nodes = initializer->initialize(state);
    // The initial nodes have no parents
    for (auto &node : initial_nodes) {
        node.set_parent_ids(std::unordered_set<size_t>{});
    }

    auto processed = layer->process_all(time_step, initial_nodes, true);

    reach_graph.add_nodes(time_step, std::move(processed));
    // We don't need to add edges, since the initial nodes do not have parents

    computed_time_steps.clear();
    computed_time_steps.emplace(time_step);
}

template <TracksParents T> std::vector<typename ReachExecutor<T>::Vertex>
ReachExecutor<T>::compute_successors(int time_step, const std::vector<Vertex> &vertices) {
    // Deep copy of the previous sets
    std::vector<T> new_nodes;
    new_nodes.reserve(vertices.size());
    for (size_t i = 0; i < vertices.size(); ++i) {
        // Copy node
        auto new_node = *(reach_graph[vertices[i]].second);
        auto &parents = new_node.get_parent_ids();
        parents.clear();
        parents.emplace(i);
        new_nodes.emplace_back(std::move(new_node));
    }

    auto processed = layer->process_all(time_step, new_nodes, false);

    const auto &new_vertices = reach_graph.add_nodes(time_step, std::move(processed));
    for (const auto &vert : new_vertices) {
        for (const auto &parent_id : reach_graph[vert].second->get_parent_ids()) {
            reach_graph.add_edge(vertices[parent_id], vert);
        }
    }

    computed_time_steps.emplace(time_step);

    return new_vertices;
}

template <TracksParents T> void ReachExecutor<T>::compute(int time_step) {
    if (!computed_time_steps.contains(time_step - 1)) {
        throw std::invalid_argument(
            "Reachable sets for the previous time step (" + std::to_string(time_step - 1) +
            ") are not computed yet. Call initialize() to initialize the initial reachable sets.");
    }

    compute_successors(time_step, reach_graph.get_vertices_at_step(time_step - 1));
}

template <TracksParents T> void ReachExecutor<T>::compute(int start, int end) {
    for (auto step = start; step <= end; ++step) {
        compute(step);
    }
}

template <TracksParents T> void ReachExecutor<T>::post_process(reach_graph::ReachGraph<T> &reach_graph) const {
    if (post_processor.has_value()) {
        post_processor.value()->process(reach_graph);
    }
}

template <TracksParents T> reach_graph::ReachGraph<T> ReachExecutor<T>::get_post_processed_reach_graph() const {
    auto reach_graph_copy = reach_graph;
    post_process(reach_graph_copy);
    return reach_graph_copy;
}

} // namespace reach_flow::executors
