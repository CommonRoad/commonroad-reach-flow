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

#include <chrono>
#include <ranges>
#include <unordered_map>

namespace reach_flow::executors {
template <typename T> concept BaseSetAndParents = TracksParents<T> && reach_flow::nodes::BaseSetRepresented<T>;

template <BaseSetAndParents T> class OtfCorridorExtractor {
  private:
    using Vertex = reach_flow::reach_graph::ReachGraph<T>::Vertex;
    // using State = std::vector<unsigned int>;

    ReachExecutor<T> executor;

    std::unordered_map<int, std::unordered_set<Vertex>> processed_vertices;

    // Should be kept sorted by area in descending order
    std::unordered_map<int, std::vector<std::pair<std::unordered_set<Vertex>, int>>> connected_components;
    std::unordered_map<
        int,
        std::unordered_map<std::string, std::pair<std::vector<std::pair<std::unordered_set<Vertex>, double>>, double>>>
        heuristics_time;

    std::unordered_map<int, bool> are_conn_comps_updated;

    double initial_velocity, initial_position_x;
    double dt;
    double a_lon_max;
    int start_time, end_time;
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
    void update_connected_components(int time_step, const reach_flow::model_checking::FiniteAutomaton &automaton);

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
        initial_position_x = state.getXPosition();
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
    std::unordered_map<
        int,
        std::unordered_map<std::string, std::pair<std::vector<std::pair<std::unordered_set<Vertex>, double>>, double>>>
    compute_next_corridor(int start, int end, double delt, double acc_lon_max,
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
    std::pair<std::vector<reach_flow::driving_corridor::DrivingCorridor<T>>,
              std::unordered_map<
                  int, std::unordered_map<
                           std::string, std::pair<std::vector<std::pair<std::unordered_set<Vertex>, double>>, double>>>>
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

template <BaseSetAndParents T> std::unordered_map<
    int, std::unordered_map<
             std::string,
             std::pair<std::vector<std::pair<std::unordered_set<typename OtfCorridorExtractor<T>::Vertex>, double>>,
                       double>>>
OtfCorridorExtractor<T>::compute_next_corridor(int start, int end, double delt, double acc_lon_max,
                                               const reach_flow::model_checking::FiniteAutomaton &automaton) {
    // TODO: Every time compute_next_corridor is called, we need to select a starting point for the process
    // Initially, this will be the initial set at the initial time step
    // However, later we can start at any time step (selecting the one that seems most promising, e.g., the one with the
    // largest connected component)

    start_time = start;
    end_time = end;
    int start_time_step = compute_time(start, end, automaton);
    dt = delt;
    a_lon_max = acc_lon_max;
    // Perform one full run from the selected start time
    for (auto step = start_time_step; step <= end; ++step) {
        if (!executor.get_computed_time_steps().contains(step - 1)) {
            throw std::invalid_argument(
                "Reachable sets for the previous time step (" + std::to_string(step - 1) +
                ") are not computed yet. Call initialize() to compute_next_corridor the initial reachable sets.");
        }

        update_connected_components(step - 1, automaton);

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
    return heuristics_time;
}

template <BaseSetAndParents T>
int OtfCorridorExtractor<T>::compute_time(int start, int end,
                                          const reach_flow::model_checking::FiniteAutomaton &automaton) {

    // Select start time step as largest time step for which the preceding step still has unprocessed nodes

    auto start_time_step = start;
    for (auto step = end; step >= start; --step) {
        if (processed_vertices[step - 1].size() < executor.get_reach_graph().get_vertices_at_step(step - 1).size()) {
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
OtfCorridorExtractor<T>::update_connected_components(int time_step,
                                                     const reach_flow::model_checking::FiniteAutomaton &automaton) {
    if (are_conn_comps_updated.contains(time_step) && are_conn_comps_updated.at(time_step)) {
        return;
    }

    // TODO: Maybe it is possible to speed up the computation of the connected components using the previous results

    const reach_flow::reach_graph::ReachGraph<T> &reach_graph = executor.get_reach_graph();

    HeuristicComputation<T> heuristic_computation(initial_velocity, initial_position_x);

    auto tic = std::chrono::high_resolution_clock::now();
    auto conn_comps_utilities =
        heuristic_computation.compute_utilities(reach_graph, time_step, dt, a_lon_max, automaton);
    auto toc = std::chrono::high_resolution_clock::now();

    connected_components[time_step] = std::move(std::get<0>(conn_comps_utilities));
    are_conn_comps_updated[time_step] = true;

    std::unordered_map<std::string, std::pair<std::vector<std::pair<std::unordered_set<Vertex>, double>>, double>>
        curr_heuristic_time;
    curr_heuristic_time.insert(std::get<1>(conn_comps_utilities).begin(), std::get<1>(conn_comps_utilities).end());
    curr_heuristic_time["All_Heurstics"].second = (std::chrono::duration<double>(toc - tic)).count();
    heuristics_time[time_step].insert(curr_heuristic_time.begin(), curr_heuristic_time.end());
}

template <BaseSetAndParents T> std::pair<
    std::vector<reach_flow::driving_corridor::DrivingCorridor<T>>,
    std::unordered_map<
        int, std::unordered_map<
                 std::string,
                 std::pair<std::vector<std::pair<std::unordered_set<typename OtfCorridorExtractor<T>::Vertex>, double>>,
                           double>>>>
OtfCorridorExtractor<T>::extract_corridors(const std::shared_ptr<Shape> &shape, int max_corridors) const {

    std::unordered_map<
        int,
        std::unordered_map<std::string, std::pair<std::vector<std::pair<std::unordered_set<Vertex>, double>>, double>>>
        corridors_heuristics_time;

    // TODO: Maybe we can reuse the connected components here
    auto driving_corridor_extractor = reach_flow::driving_corridor::DrivingCorridorExtractor<T>{};
    auto reach_graph = this->get_post_processed_reach_graph();
    // TODO: Filter out driving corridors that we already returned previously?
    // (e.g. by storing which connected components for the final time step we already analyzed)
    std::unordered_map<int, std::vector<std::pair<std::unordered_set<Vertex>, double>>> conn_comps_driv_utils;
    HeuristicComputation<T> heuristic_computation(initial_velocity, initial_position_x);
    for (int time_step = start_time; time_step <= end_time; ++time_step) {
        auto tic = std::chrono::high_resolution_clock::now();
        auto drivability_utils =
            heuristic_computation.compute_drivability_utilities(reach_graph, time_step, dt, a_lon_max);
        auto toc = std::chrono::high_resolution_clock::now();

        conn_comps_driv_utils[time_step] = std::move(drivability_utils.first);
        for (const auto &pair : drivability_utils.first) {
            std::cout << "D{ {";
            for (const auto &vertex : pair.first) {
                std::cout << vertex << " ";
            }
            std::cout << "}, " << pair.second << " }\n";
        }
        std::unordered_map<std::string, std::pair<std::vector<std::pair<std::unordered_set<Vertex>, double>>, double>>
            curr_heuristic;
        curr_heuristic.insert(drivability_utils.second.begin(), drivability_utils.second.end());
        auto tictoc = (std::chrono::duration<double>(toc - tic)).count();
        curr_heuristic["All_Drivability_Heurstics"] = std::make_pair(drivability_utils.first, tictoc);
        corridors_heuristics_time[time_step].insert(curr_heuristic.begin(), curr_heuristic.end());
    }
    return std::make_pair(driving_corridor_extractor.extract(reach_graph, shape, max_corridors, &conn_comps_driv_utils),
                          corridors_heuristics_time);
}

} // namespace reach_flow::executors
