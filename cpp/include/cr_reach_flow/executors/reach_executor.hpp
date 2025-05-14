#pragma once

#include "cr_reach_flow/executors/reach_node_tracker.hpp"
#include "cr_reach_flow/graphs/reach_graph.hpp"
#include "cr_reach_flow/initializers/node_initializer.hpp"
#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/nodes/concepts/tracks_parents.hpp"
#include "cr_reach_flow/post_processors/post_processor.hpp"
#include "cr_reach_flow/suites/reach_suite.hpp"

#include <commonroad_cpp/obstacle/state.h>

#include <algorithm>
#include <optional>
#include <ranges>
#include <unordered_set>
#include <utility>
#include <vector>

namespace reach_flow::executors {

template <nodes::concepts::TracksParents T> class ReachExecutor {
  private:
    using Vertex = typename graphs::ReachGraph<T>::Vertex;

    const int initial_time_step;
    const int final_time_step;

    std::shared_ptr<initializers::NodeInitializer<T>> initializer;

    std::shared_ptr<layers::Layer<T>> layer;

    std::optional<std::shared_ptr<post_processors::PostProcessor<T>>> post_processor;

    std::unordered_set<int> computed_time_steps;

    graphs::ReachGraph<T> reach_graph;

  public:
    /**
     * Create a reachability analysis executor.
     *
     * @param initial_time_step The initial time step of the reachability analysis.
     * @param final_time_step The final time step of the reachability analysis.
     * @param initializer Initializer object to determine the initial reachable sets from the initial state.
     * @param processing_layer Processing layer indicating the actions for each time step.
     * @param post_processor Optional post-processor to apply to the reachability graph.
     */
    ReachExecutor(int initial_time_step, int final_time_step,
                  std::shared_ptr<initializers::NodeInitializer<T>> initializer,
                  std::shared_ptr<layers::Layer<T>> processing_layer,
                  std::optional<std::shared_ptr<post_processors::PostProcessor<T>>> post_processor = std::nullopt);

    /**
     * Create a reachability analysis executor from a reachability suite.
     *
     * @param initial_time_step The initial time step of the reachability analysis.
     * @param final_time_step The final time step of the reachability analysis.
     * @param suite The reachability suite determining the initializer, processing layer, and post-processor.
     */
    ReachExecutor(int initial_time_step, int final_time_step, suites::ReachSuite<T> suite);

    int get_initial_time_step() const { return initial_time_step; }

    int get_final_time_step() const { return final_time_step; }

    /**
     * Determine the initial reach nodes from the given state.
     *
     * @param state The initial state.
     * @return The reach nodes representing the initial reachable sets.
     */
    std::vector<ReachNodeTracker<T>> compute_initial_nodes(const State &state);

    /**
     * Compute the successors of the given vertices.
     *
     * @param time_step The new time step.
     * @param vertices The vertices.
     *     Undefined behavior if not all vertices are from the time step preceding the given time step.
     * @return The reach nodes representing the successors, each associated with its parent vertices.
     */
    std::vector<ReachNodeTracker<T>> compute_successors(int time_step, const std::vector<Vertex> &vertices);

    /**
     * Add the given reach nodes with parent information to the reachability graph.
     *
     * @param time_step The time step of the reach nodes.
     * @param nodes_with_parents The reach nodes with their parent vertices to add.
     * @return The new vertices added to the reach graph.
     */
    std::vector<Vertex> add_nodes_to_reach_graph(int time_step, std::vector<ReachNodeTracker<T>> nodes_with_parents);

    /**
     * Initialize the reachability analysis with the given initial state.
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
     * Compute the reachable sets for all time steps.
     */
    void compute();

    /**
     * Apply the post-processing steps to the given reachability graph.
     *
     * @param reach_graph The reachability graph to process.
     */
    void post_process(graphs::ReachGraph<T> &reach_graph) const;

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
    const graphs::ReachGraph<T> &get_reach_graph() const { return reach_graph; }

    /**
     * Create a reachability graph from the computed reachable sets, applying the post-processor if available.
     *
     * @return The post-processed reachability graph.
     */
    graphs::ReachGraph<T> get_post_processed_reach_graph() const;
};

template <nodes::concepts::TracksParents T>
ReachExecutor<T>::ReachExecutor(int initial_time_step, int final_time_step,
                                std::shared_ptr<initializers::NodeInitializer<T>> initializer,
                                std::shared_ptr<layers::Layer<T>> processing_layer,
                                std::optional<std::shared_ptr<post_processors::PostProcessor<T>>> post_processor)
    : initial_time_step(initial_time_step), final_time_step(final_time_step), initializer(std::move(initializer)),
      layer(std::move(processing_layer)), post_processor(std::move(post_processor)),
      reach_graph(initial_time_step, final_time_step) {}

template <nodes::concepts::TracksParents T>
ReachExecutor<T>::ReachExecutor(int initial_time_step, int final_time_step, suites::ReachSuite<T> suite)
    : ReachExecutor(initial_time_step, final_time_step, std::move(suite.initializer), std::move(suite.processing_layer),
                    std::move(suite.post_processor)) {}

template <nodes::concepts::TracksParents T> void ReachExecutor<T>::initialize(const State &state) {
    // Clear the reachability graph and computed time steps
    reach_graph = graphs::ReachGraph<T>{initial_time_step, final_time_step};
    computed_time_steps.clear();

    int time_step = static_cast<int>(state.getTimeStep());

    auto with_parents = compute_initial_nodes(state);
    add_nodes_to_reach_graph(time_step, std::move(with_parents));

    computed_time_steps.emplace(time_step);
}

template <nodes::concepts::TracksParents T>
std::vector<ReachNodeTracker<T>> ReachExecutor<T>::compute_initial_nodes(const State &state) {
    auto time_step = static_cast<int>(state.getTimeStep());
    if (time_step != initial_time_step) {
        throw std::invalid_argument("The initial time step must be " + std::to_string(initial_time_step) +
                                    ", but was " + std::to_string(time_step) + ".");
    }

    auto initial_nodes = initializer->initialize(state);
    // The initial nodes have no parents
    for (auto &node : initial_nodes) {
        node.set_parent_ids(std::unordered_set<size_t>{});
    }

    auto processed = layer->process_all(time_step, initial_nodes, true);

    std::vector<ReachNodeTracker<T>> with_parents;
    with_parents.reserve(processed.size());
    for (size_t i = 0; i < processed.size(); ++i) {
        with_parents.emplace_back(std::make_shared<T>(std::move(processed[i])), std::unordered_set<Vertex>{});
    }

    return with_parents;
}

template <nodes::concepts::TracksParents T> std::vector<ReachNodeTracker<T>>
ReachExecutor<T>::compute_successors(int time_step, const std::vector<Vertex> &vertices) {
    // Deep copy of the previous sets
    std::vector<T> new_nodes;
    new_nodes.reserve(vertices.size());
    for (size_t i = 0; i < vertices.size(); ++i) {
        // Copy node
        auto new_node = *reach_graph[vertices[i]].data;
        auto &parent_ids = new_node.get_parent_ids();
        parent_ids.clear();
        parent_ids.emplace(i);
        new_nodes.emplace_back(std::move(new_node));
    }

    auto processed = layer->process_all(time_step, new_nodes, false);

    std::vector<ReachNodeTracker<T>> with_parents;
    with_parents.reserve(processed.size());
    for (size_t i = 0; i < processed.size(); ++i) {
        auto &parent_ids = processed[i].get_parent_ids();
        auto parents = parent_ids | std::views::transform([&vertices](size_t idx) { return vertices[idx]; });
        with_parents.emplace_back(std::make_shared<T>(std::move(processed[i])),
                                  std::unordered_set(parents.begin(), parents.end()));
        // Clear parent IDs of nodes
        parent_ids.clear();
    }

    return with_parents;
}

template <nodes::concepts::TracksParents T> std::vector<typename ReachExecutor<T>::Vertex>
ReachExecutor<T>::add_nodes_to_reach_graph(int time_step, std::vector<ReachNodeTracker<T>> nodes_with_parents) {
    std::vector<std::shared_ptr<T>> nodes;
    nodes.reserve(nodes_with_parents.size());
    std::vector<std::unordered_set<Vertex>> parents;
    parents.reserve(nodes_with_parents.size());
    for (auto &[node, parent_vertices] : nodes_with_parents) {
        nodes.emplace_back(std::move(node));
        parents.emplace_back(std::move(parent_vertices));
    }

    auto new_vertices = reach_graph.add_nodes(time_step, std::move(nodes));
    for (size_t i = 0; i < new_vertices.size(); ++i) {
        const auto &vert = new_vertices[i];
        for (const auto &parent_vert : parents[i]) {
            reach_graph.add_edge(parent_vert, vert);
        }
    }

    return new_vertices;
}

template <nodes::concepts::TracksParents T> void ReachExecutor<T>::compute(int time_step) {
    if (time_step <= initial_time_step || time_step > final_time_step) {
        throw std::invalid_argument("The time step must be in the range (" + std::to_string(initial_time_step) + ", " +
                                    std::to_string(final_time_step) + "].");
    }
    if (!computed_time_steps.contains(time_step - 1)) {
        throw std::invalid_argument(
            "Reachable sets for the previous time step (" + std::to_string(time_step - 1) +
            ") are not computed yet. Call initialize() to initialize the initial reachable sets.");
    }

    auto with_parents = compute_successors(time_step, reach_graph.get_vertices_at_step(time_step - 1));
    add_nodes_to_reach_graph(time_step, std::move(with_parents));

    computed_time_steps.emplace(time_step);
}

template <nodes::concepts::TracksParents T> void ReachExecutor<T>::compute(int start, int end) {
    for (auto step = start; step <= end; ++step) {
        compute(step);
    }
}

template <nodes::concepts::TracksParents T> void ReachExecutor<T>::compute() {
    compute(initial_time_step + 1, final_time_step);
}

template <nodes::concepts::TracksParents T>
void ReachExecutor<T>::post_process(graphs::ReachGraph<T> &reach_graph) const {
    if (post_processor.has_value()) {
        post_processor.value()->process(reach_graph);
    }
}

template <nodes::concepts::TracksParents T>
graphs::ReachGraph<T> ReachExecutor<T>::get_post_processed_reach_graph() const {
    auto reach_graph_copy = reach_graph;
    post_process(reach_graph_copy);
    return reach_graph_copy;
}

} // namespace reach_flow::executors
