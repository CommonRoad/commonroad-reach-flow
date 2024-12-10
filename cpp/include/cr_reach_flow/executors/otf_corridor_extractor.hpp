#pragma once

#include "cr_reach_flow/driving_corridor/driving_corridor.hpp"
#include "cr_reach_flow/driving_corridor/driving_corridor_extractor.hpp"
#include "cr_reach_flow/executors/heuristic_computation.hpp"
#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/executors/tracks_parents.hpp"
#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"
#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <commonroad_cpp/obstacle/state.h>

#include <ranges>

namespace reach_flow::executors {
template <typename T> concept BaseSetAndParents = TracksParents<T> && reach_flow::nodes::BaseSetRepresented<T>;

template <BaseSetAndParents T> class OtfCorridorExtractor {
  private:
    using Vertex = reach_flow::reach_graph::ReachGraph<T>::Vertex;
    // using State = std::vector<unsigned int>;

    ReachExecutor<T> executor;

    std::unordered_map<int, std::unordered_set<Vertex>> processed_vertices;

    // Should be kept sorted by area in descending order
    std::unordered_map<int, std::vector<std::pair<std::unordered_set<Vertex>, double>>> connected_components;

    std::unordered_map<int, bool> are_conn_comps_updated;

    double initial_velocity;
    double dt;

    /**
     * Select the vertices to process at the given time step.
     *
     * @param time_step The time step.
     * @return The selected vertices.
     */
    std::vector<Vertex> select_vertices(int time_step);

    /**
     * Update the internally stored connected components of the reachability graph at the given time step.
     *
     * @param time_step The time step.
     */
    void update_connected_components(int time_step, double dt, double a_lon_max,
                                     const reach_flow::model_checking::FiniteAutomaton &automaton);

    /**
     * Sort processed vertices in descending order of the timesteps.
     *
     * @param start The start time step (inclusive).
     * @param end The end time step (inclusive).
     */
    int compute_time(int start, int end, const reach_flow::model_checking::FiniteAutomaton &automaton);

  public:
    /**
     * Create an on-the-fly driving corridor extractor.
     *
     * @param initializer Initializer object to determine the initial reachable sets from the initial state.
     * @param processing_layer Processing layer indicating the actions for each time step.
     * @param post_processor Optional post-processor to apply to the reachability graph before extracting driving
     *     corridors.
     */
    OtfCorridorExtractor(
        std::shared_ptr<reach_flow::initializers::NodeInitializer<T>> initializer,
        std::shared_ptr<reach_flow::layers::Layer<T>> processing_layer,
        std::optional<std::shared_ptr<reach_flow::post_processors::PostProcessor<T>>> post_processor = std::nullopt);

    /**
     * Create an on-the-fly driving corridor extractor from a reachability suite.
     *
     * @param suite The reachability suite determining the initializer, processing layer, and post-processor.
     */
    OtfCorridorExtractor(reach_flow::suites::ReachSuite<T> suite);

    /**
     * Initialize the reachability analysis with the given initial state.
     *
     * @param state The initial state.
     */
    void initialize(const State &state) {
        executor.initialize(state);
        initial_velocity = state.getVelocity();
    }

    // /**
    //  * Compute the reachable sets needed to extract the next driving corridor at the given time step.
    //  *
    //  * @param time_step The time step.
    //  */
    // void compute_next_corridor(int time_step);

    /**
     * Compute the reachable sets needed to extract the next driving corridor.
     *
     * Selects a suitable start time step greater or equal to start and then compute reachable sets up until end.
     *
     * @param start The start time step (inclusive).
     * @param end The end time step (inclusive).
     */
    void compute_next_corridor(int start, int end, double dt, double a_lon_max,
                               const reach_flow::model_checking::FiniteAutomaton &automaton);

    /**
     * Extract driving corridors from the reachability graph computed so far.
     *
     * If available, the post-processor is applied before extracting the driving corridors.
     *
     * @param shape If non-null the driving corridors must overlap with this shape in the final time step.
     *     It is expected that the shape is already in the same coordinate system as the reachability graph.
     * @param max_corridors The maximum number of corridors to extract.
     * @return The extracted driving corridors.
     */
    std::vector<reach_flow::driving_corridor::DrivingCorridor<T>>
    extract_corridors(const std::shared_ptr<Shape> &shape = nullptr,
                      int max_corridors = std::numeric_limits<int>::max()) const;

    /**
     * Get an immutable reference to the reachability graph.
     *
     * @return An immutable reference to the reachability graph.
     */
    const reach_flow::reach_graph::ReachGraph<T> &get_reach_graph() const { return executor.get_reach_graph(); }

    /**
     * Create a reachability graph from the computed reachable sets, applying the post-processor if available.
     *
     * @return The post-processed reachability graph.
     */
    reach_flow::reach_graph::ReachGraph<T> get_post_processed_reach_graph() const {
        return executor.get_post_processed_reach_graph();
    }
};

template <BaseSetAndParents T> OtfCorridorExtractor<T>::OtfCorridorExtractor(
    std::shared_ptr<reach_flow::initializers::NodeInitializer<T>> initializer,
    std::shared_ptr<reach_flow::layers::Layer<T>> processing_layer,
    std::optional<std::shared_ptr<reach_flow::post_processors::PostProcessor<T>>> post_processor)
    : executor(initializer, processing_layer, post_processor) {}

template <BaseSetAndParents T> OtfCorridorExtractor<T>::OtfCorridorExtractor(suites::ReachSuite<T> suite)
    : OtfCorridorExtractor(std::move(suite.initializer), std::move(suite.processing_layer),
                           std::move(suite.post_processor)) {}

// template <BaseSetAndParents T> void OtfCorridorExtractor<T>::compute_next_corridor(int time_step) {
//     if (!executor.get_computed_time_steps().contains(time_step - 1)) {
//         throw std::invalid_argument(
//             "Reachable sets for the previous time step (" + std::to_string(time_step - 1) +
//             ") are not computed yet. Call initialize() to initialize the initial reachable sets.");
//     }

//     update_connected_components(time_step - 1);

//     auto vertices_to_process = select_vertices(time_step);

//     auto new_vertices = executor.compute_successors(time_step, vertices_to_process);

//     // Mark processed vertices as processed
//     std::ranges::move(vertices_to_process,
//                       std::inserter(processed_vertices[time_step - 1], processed_vertices[time_step - 1].end()));

//     if (!new_vertices.empty()) {
//         // Invalidate connected components, if there are new nodes
//         are_conn_comps_updated[time_step] = false;
//     }
// }

template <BaseSetAndParents T>
void OtfCorridorExtractor<T>::compute_next_corridor(int start, int end, double dt, double a_lon_max,
                                                    const reach_flow::model_checking::FiniteAutomaton &automaton) {
    // TODO: Every time compute_next_corridor is called, we need to select a starting point for the process
    // Initially, this will be the initial set at the initial time step
    // However, later we can start at any time step (selecting the one that seems most promising, e.g., the one with the
    // largest connected component)

    auto start_time_step = compute_time(start, end, automaton);

    // Perform one full run from the selected start time
    for (auto step = start_time_step; step <= end; ++step) {
        // compute_next_corridor(step);
        if (!executor.get_computed_time_steps().contains(step - 1)) {
            throw std::invalid_argument(
                "Reachable sets for the previous time step (" + std::to_string(step - 1) +
                ") are not computed yet. Call initialize() to compute_next_corridor the initial reachable sets.");
        }

        update_connected_components(step - 1, dt, a_lon_max, automaton);

        auto vertices_to_process = select_vertices(step);

        auto new_vertices = executor.compute_successors(step, vertices_to_process);

        // Mark processed vertices as processed
        std::ranges::move(vertices_to_process,
                          std::inserter(processed_vertices[step - 1], processed_vertices[step - 1].end()));

        if (!new_vertices.empty()) {
            // Invalidate connected components, if there are new nodes
            are_conn_comps_updated[step] = false;
        }
    }
}

template <BaseSetAndParents T>
int OtfCorridorExtractor<T>::compute_time(int start, int end,
                                          const reach_flow::model_checking::FiniteAutomaton &automaton) {
    // Select start time step as largest time step for which the preceding step still has unprocessed nodes
    auto start_time_step = start;
    const auto &reach_graph = executor.get_reach_graph();
    HeuristicComputation<T> heuristic_computation(initial_velocity);

    for (auto step = end; step >= start; --step) {
        // Getting the reach_graph's states
        auto vertices = executor.get_reach_graph().get_vertices_at_step(step - 1);

        //  Ordering based on min violation --> minimizing number of trap states
        vertices = heuristic_computation.order_vertices_by_trap_count(reach_graph, vertices, automaton);

        // std::cout << "Reach graph deets: " << states.size() << std::endl;
        if (processed_vertices[step - 1].size() < vertices.size()) {
            start_time_step = step;
            break;
        }
    }
    return start_time_step;
}

template <BaseSetAndParents T>
std::vector<typename OtfCorridorExtractor<T>::Vertex> OtfCorridorExtractor<T>::select_vertices(int time_step) {
    // Select the largest connected component of the previous time step that still has unprocessed nodes
    auto &prev_processed_vertices = processed_vertices[time_step - 1];
    const auto largest_cc_it = std::ranges::find_if_not(
        connected_components.at(time_step - 1), [&prev_processed_vertices](const auto &conn_comp) {
            return std::ranges::all_of(conn_comp.first, [&prev_processed_vertices](const auto &idx) {
                return prev_processed_vertices.contains(idx);
            });
        });
    if (largest_cc_it == connected_components.at(time_step - 1).end()) {
        // All nodes are already processed
        return {};
    }

    // Only nodes in the largest connected component that were not yet processed are relevant
    auto relevant_vertices = largest_cc_it->first | std::views::filter([&prev_processed_vertices](const auto &idx) {
                                 return !prev_processed_vertices.contains(idx);
                             });
    return {relevant_vertices.begin(), relevant_vertices.end()};
}

template <BaseSetAndParents T> void
OtfCorridorExtractor<T>::update_connected_components(int time_step, double dt, double a_lon_max,
                                                     const reach_flow::model_checking::FiniteAutomaton &automaton) {
    if (are_conn_comps_updated.contains(time_step) && are_conn_comps_updated.at(time_step)) {
        return;
    }

    // TODO: Maybe it is possible to speed up the computation of the connected components using the previous results

    const auto &reach_graph = executor.get_reach_graph();

    // Compute connected components on drivable area rectangles
    const auto &vertices = reach_graph.get_vertices_at_step(time_step);
    auto reach_nodes_ =
        vertices | std::views::transform([&reach_graph](const auto &vertex) { return reach_graph[vertex].second; });
    std::vector<std::shared_ptr<T>> reach_nodes{reach_nodes_.begin(), reach_nodes_.end()};
    auto conn_comps = driving_corridor::ConnectedComponentExtractor<T>::connected_components_by_annotation(reach_nodes);

    // std::cout << "Reach graph deets: " << typeid(reach_graph).name() << endl;
    reach_flow::model_checking::StateSet states;
    for (const auto &vertex : vertices) {
        states = reach_graph[vertex].second->get_current_automaton_states();
    }

    HeuristicComputation<T> heuristic_computation(initial_velocity);
    auto conn_comps_area = heuristic_computation.compute_utilities(conn_comps, reach_nodes, vertices, time_step, dt,
                                                                   a_lon_max, automaton, states);

    connected_components[time_step] = std::move(conn_comps_area);
    are_conn_comps_updated[time_step] = true;
}

template <BaseSetAndParents T> std::vector<reach_flow::driving_corridor::DrivingCorridor<T>>
OtfCorridorExtractor<T>::extract_corridors(const std::shared_ptr<Shape> &shape, int max_corridors) const {
    // TODO: Maybe we can reuse the connected components here
    auto driving_corridor_extractor = reach_flow::driving_corridor::DrivingCorridorExtractor<T>{};
    auto reach_graph = this->get_post_processed_reach_graph();
    // TODO: Filter out driving corridors that we already returned previously?
    // (e.g. by storing which connected components for the final time step we already analyzed)
    return driving_corridor_extractor.extract(reach_graph, shape, max_corridors);
}

} // namespace reach_flow::executors
