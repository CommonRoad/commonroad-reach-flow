#pragma once

#include "cr_reach_flow/driving_corridor/driving_corridor.hpp"
#include "cr_reach_flow/driving_corridor/driving_corridor_extractor.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/lexicographic_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/time_step_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/weighted_mean_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node/area_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node/cached_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node/reach_node_utility.hpp"
#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/executors/tracks_parents.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"

#include <ranges>

namespace reach_flow::executors {
template <typename T> concept BaseSetAndParents = TracksParents<T> && reach_flow::nodes::BaseSetRepresented<T>;

template <BaseSetAndParents T> class OtfCorridorExtractor {
  private:
    using Vertex = typename reach_flow::reach_graph::ReachGraph<T>::Vertex;
    using VertexUtility = std::tuple<int, double>;

    ReachExecutor<T> executor;

    std::unordered_map<int, std::unordered_set<Vertex>> unprocessed_vertices;

    // Vectors should be kept sorted by utility heuristic in descending order
    std::unordered_map<int, std::vector<std::unordered_set<Vertex>>> connected_components;

    std::unordered_map<int, bool> are_conn_comps_updated;

    using RNUPtr = std::shared_ptr<driving_corridor::utility_heuristic::reach_node::ReachNodeUtility<T>>;
    template <std::totally_ordered U> using CCUPtr =
        std::shared_ptr<driving_corridor::utility_heuristic::connected_component::ConnectedComponentUtility<T, U>>;

    static CCUPtr<VertexUtility> make_utility_heuristic() {
        CCUPtr<int> time_step_utility =
            std::make_shared<driving_corridor::utility_heuristic::connected_component::TimeStepUtility<T>>();
        RNUPtr area_utility = std::make_shared<driving_corridor::utility_heuristic::reach_node::AreaUtility<T>>();
        RNUPtr cached_utility =
            std::make_shared<driving_corridor::utility_heuristic::reach_node::CachedUtility<T>>(area_utility);
        CCUPtr<double> weighted_mean_utility =
            std::make_shared<driving_corridor::utility_heuristic::connected_component::WeightedMeanUtility<T>>(
                cached_utility);
        CCUPtr<VertexUtility> lex_utility = std::make_shared<
            driving_corridor::utility_heuristic::connected_component::LexicographicUtility<T, int, double>>(
            time_step_utility, weighted_mean_utility);
        return lex_utility;
    }
    CCUPtr<VertexUtility> utility_heuristic = make_utility_heuristic();

    std::unordered_set<std::set<std::shared_ptr<T>>, boost::hash<std::set<std::shared_ptr<T>>>> returned_corridors;

    /**
     * Select the vertices to process at the given time step.
     *
     * @param time_step The time step.
     * @return The selected vertices.
     */
    std::vector<Vertex> select_vertices(int time_step);

    /**
     * Get the utility value of the given vertex.
     *
     * @param vertex The vertex.
     * @return The utility value.
     */
    VertexUtility get_vertex_utility(const Vertex &vertex);

    /**
     * Update the internally stored connected components of the reachability graph at the given time step.
     *
     * @param time_step The time step.
     */
    void update_connected_components(int time_step);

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
    explicit OtfCorridorExtractor(reach_flow::suites::ReachSuite<T> suite);

    /**
     * Initialize the reachability analysis with the given initial state.
     *
     * @param state The initial state.
     */
    void initialize(const State &state);

    /**
     * Compute the reachable sets needed to extract the next driving corridor at the given time step.
     *
     * @param time_step The time step.
     */
    void compute_next_corridor(int time_step);

    /**
     * Compute the reachable sets needed to extract the next driving corridor.
     *
     * Selects a suitable start time step greater or equal to start and then compute reachable sets up until end.
     *
     * @param start The start time step (inclusive).
     * @param end The end time step (inclusive).
     */
    void compute_next_corridor(int start, int end);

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
                      int max_corridors = std::numeric_limits<int>::max());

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

template <BaseSetAndParents T> void OtfCorridorExtractor<T>::initialize(const State &state) {
    executor.initialize(state);
    const auto &reach_graph = executor.get_reach_graph();
    for (auto &vertex : reach_graph.get_vertices()) {
        const auto &[time_step, _] = reach_graph[vertex];
        unprocessed_vertices[time_step].insert(vertex);
    }
}

template <BaseSetAndParents T> void OtfCorridorExtractor<T>::compute_next_corridor(int time_step) {
    if (!executor.get_computed_time_steps().contains(time_step - 1)) {
        throw std::invalid_argument(
            "Reachable sets for the previous time step (" + std::to_string(time_step - 1) +
            ") are not computed yet. Call initialize() to initialize the initial reachable sets.");
    }

    update_connected_components(time_step - 1);

    auto vertices_to_process = select_vertices(time_step);

    auto new_vertices = executor.compute_successors(time_step, vertices_to_process);

    // Remove processed vertices from the unprocessed vertices
    std::ranges::for_each(vertices_to_process, [this, &time_step](const auto &vertex) {
        unprocessed_vertices[time_step - 1].erase(vertex);
    });

    // Newly generated vertices are not processed yet
    std::ranges::move(new_vertices,
                      std::inserter(unprocessed_vertices[time_step], unprocessed_vertices[time_step].end()));

    if (!new_vertices.empty()) {
        // Invalidate connected components, if there are new nodes
        are_conn_comps_updated[time_step] = false;
    }
}

template <BaseSetAndParents T> void OtfCorridorExtractor<T>::compute_next_corridor(int start, int end) {
    // TODO: Every time compute_next_corridor is called, we need to select a starting point for the process
    // Initially, this will be the initial set at the initial time step
    // However, later we can start at any time step (selecting the one that seems most promising, e.g., the one with the
    // largest connected component)

    // Select start time step as largest time step for which the preceding step still has unprocessed nodes
    auto start_time_step = start;
    for (auto step = end; step >= start; --step) {
        if (unprocessed_vertices.contains(step - 1) && !unprocessed_vertices.at(step - 1).empty()) {
            start_time_step = step;
            break;
        }
    }

    // Perform one full run from the selected start time
    for (auto step = start_time_step; step <= end; ++step) {
        compute_next_corridor(step);
    }
}

template <BaseSetAndParents T>
std::vector<typename OtfCorridorExtractor<T>::Vertex> OtfCorridorExtractor<T>::select_vertices(int time_step) {
    // Select the largest connected component of the previous time step that still has unprocessed nodes
    const auto &prev_unprocessed = unprocessed_vertices.at(time_step - 1);
    const auto largest_cc_it =
        std::ranges::find_if(connected_components.at(time_step - 1), [&prev_unprocessed](const auto &conn_comp) {
            return std::ranges::any_of(
                conn_comp, [&prev_unprocessed](const auto &vertex) { return prev_unprocessed.contains(vertex); });
        });
    if (largest_cc_it == connected_components.at(time_step - 1).end()) {
        // All nodes are already processed
        return {};
    }

    // Only nodes in the largest connected component that were not yet processed are relevant
    auto relevant_vertices = *largest_cc_it | std::views::filter([&prev_unprocessed](const auto &vertex) {
        return prev_unprocessed.contains(vertex);
    });
    return {relevant_vertices.begin(), relevant_vertices.end()};
}

template <BaseSetAndParents T>
typename OtfCorridorExtractor<T>::VertexUtility OtfCorridorExtractor<T>::get_vertex_utility(const Vertex &vertex) {
    const auto &[time_step, reach_node] = executor.get_reach_graph()[vertex];
    return utility_heuristic->compute_utility({reach_node}, time_step);
}

template <BaseSetAndParents T> void OtfCorridorExtractor<T>::update_connected_components(int time_step) {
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

    // Compute the area of connected components
    auto conn_comps_area_ =
        conn_comps | std::views::transform([this, &vertices](const auto &comp) {
            auto area = 0.0;
            for (const auto &idx : comp) {
                area += std::get<1>(get_vertex_utility(vertices[idx]));
            }
            auto comp_vertices =
                comp | std::views::transform([&vertices](const auto &idx) { return vertices.at(idx); });
            return std::make_pair(std::unordered_set<Vertex>{comp_vertices.begin(), comp_vertices.end()}, area);
        });
    auto conn_comps_area =
        std::vector<std::pair<std::unordered_set<Vertex>, double>>{conn_comps_area_.begin(), conn_comps_area_.end()};

    // Sort connected components by area in descending order
    std::ranges::sort(conn_comps_area, [](const auto &lhs, const auto &rhs) { return lhs.second > rhs.second; });

    connected_components[time_step].clear();
    std::ranges::move(conn_comps_area | std::views::keys, std::back_inserter(connected_components[time_step]));
    are_conn_comps_updated[time_step] = true;
}

template <BaseSetAndParents T> std::vector<reach_flow::driving_corridor::DrivingCorridor<T>>
OtfCorridorExtractor<T>::extract_corridors(const std::shared_ptr<Shape> &shape, int max_corridors) {
    // TODO: Maybe we can reuse the connected components here
    auto driving_corridor_extractor = reach_flow::driving_corridor::DrivingCorridorExtractor<T>{};
    auto reach_graph = this->get_post_processed_reach_graph();

    auto driving_corridors = driving_corridor_extractor.extract(reach_graph, shape, max_corridors);

    // Filter out driving corridors that we already returned previously
    std::vector<reach_flow::driving_corridor::DrivingCorridor<T>> filtered_corridors;
    filtered_corridors.reserve(driving_corridors.size());
    for (auto corridor : driving_corridors) {
        auto step_start = corridor.get_reach_graph().get_initial_time_step();
        auto step_end = corridor.get_reach_graph().get_final_time_step();

        // Get pointers to nodes contained in the corridor
        std::set<std::shared_ptr<T>> contained_nodes;
        for (int step = step_start; step <= step_end; ++step) {
            auto nodes_at_step = corridor.get_reach_graph().get_nodes_at_step(step);
            std::ranges::move(nodes_at_step, std::inserter(contained_nodes, contained_nodes.end()));
        }

        // If we haven't returned this corridor before, add it to the list of filtered corridors
        if (!returned_corridors.contains(contained_nodes)) {
            filtered_corridors.emplace_back(std::move(corridor));
            returned_corridors.emplace(std::move(contained_nodes));
        }
    }

    return filtered_corridors;
}

} // namespace reach_flow::executors
