#pragma once

#include "cr_reach_flow/driving_corridor/driving_corridor.hpp"
#include "cr_reach_flow/driving_corridor/driving_corridor_extractor.hpp"
#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/executors/tracks_parents.hpp"
#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"

#include <commonroad_cpp/obstacle/state.h>

#include <ranges>

namespace reach_flow::executors {
template <typename T> concept BaseSetAndParents = TracksParents<T> && reach_flow::nodes::BaseSetRepresented<T>;

template <BaseSetAndParents T> class OtfCorridorExtractor {
  private:
    using Vertex = reach_flow::reach_graph::ReachGraph<T>::Vertex;

    ReachExecutor<T> executor;

    std::unordered_map<int, std::unordered_set<Vertex>> processed_vertices;

    // Should be kept sorted by area in descending order
    std::unordered_map<int, std::vector<std::pair<std::unordered_set<Vertex>, double>>> connected_components;

    std::unordered_map<int, bool> are_conn_comps_updated;

    double initial_velocity;

    std::vector<std::string> lex_ordering = {"area", "velocity", "position", "reference_path"};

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
    void update_connected_components(int time_step);

    /**
     * Compute the all utilities of the connected components of the reachability graph at the given time step.
     *
     * @param conn_comps_area_ A vector containing areas of the connected components for a specific timestep.
     * @param time_step The time step.
     */
    auto compute_utilities(const auto &conn_comps, const auto &reach_nodes, const auto &vertices, int time_step);

    /**
     * Compute the area utilities of the connected components of the reachability graph at the given time step.
     *
     * @param conn_comps_area_ A vector containing areas of the connected components for a specific timestep.
     * @param time_step The time step.
     */
    auto compute_area_utilities(const auto &conn_comps, const auto &reach_nodes, const auto &vertices, int time_step);

    /**
     * Compute the velocity utilities of the connected components of the reachability graph at the given time step.
     *
     * @param conn_comps_area_ A vector containing areas of the connected components for a specific timestep.
     * @param time_step The time step.
     */
    auto compute_velocity_utilities(const auto &conn_comps, const auto &reach_nodes, const auto &vertices,
                                    int time_step);

    /**
     * Compute the position utilities of the connected components of the reachability graph at the given time step.
     *
     * @param conn_comps_area_ A vector containing areas of the connected components for a specific timestep.
     * @param time_step The time step.
     */
    auto compute_position_utilities(const auto &conn_comps_area_, int time_step);

    /**
     * Compute the reference path utilities of the connected components of the reachability graph at the given time
     * step.
     *
     * @param conn_comps_area_ A vector containing areas of the connected components for a specific timestep.
     * @param time_step The time step.
     */
    auto compute_reference_path_utilities(const auto &conn_comps, const auto &reach_nodes, const auto &vertices,
                                          int time_step);

    /**
     * Sort processed vertices in descending order of the timesteps.
     *
     * @param start The start time step (inclusive).
     * @param end The end time step (inclusive).
     */
    int compute_time(int start, int end);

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
//             ") are not computed yet. Call initialize() to compute_next_corridor the initial reachable sets.");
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

template <BaseSetAndParents T> void OtfCorridorExtractor<T>::compute_next_corridor(int start, int end) {
    // TODO: Every time compute_next_corridor is called, we need to select a starting point for the process
    // Initially, this will be the initial set at the initial time step
    // However, later we can start at any time step (selecting the one that seems most promising, e.g., the one with the
    // largest connected component)

    auto start_time_step = compute_time(start, end);

    // Perform one full run from the selected start time
    for (auto step = start_time_step; step <= end; ++step) {
        // compute_next_corridor(step);
        if (!executor.get_computed_time_steps().contains(step - 1)) {
            throw std::invalid_argument(
                "Reachable sets for the previous time step (" + std::to_string(step - 1) +
                ") are not computed yet. Call initialize() to compute_next_corridor the initial reachable sets.");
        }

        update_connected_components(step - 1);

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

template <BaseSetAndParents T> int OtfCorridorExtractor<T>::compute_time(int start, int end) {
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

    auto conn_comps_area = compute_utilities(conn_comps, reach_nodes, vertices, time_step);

    connected_components[time_step] = std::move(conn_comps_area);
    are_conn_comps_updated[time_step] = true;
}

template <BaseSetAndParents T> auto OtfCorridorExtractor<T>::compute_utilities(const auto &conn_comps,
                                                                               const auto &reach_nodes,
                                                                               const auto &vertices, int time_step) {

    std::vector<std::pair<std::unordered_set<Vertex>, double>> area_utility;
    std::vector<std::pair<std::unordered_set<Vertex>, double>> velocity_utility;
    std::vector<std::pair<std::unordered_set<Vertex>, double>> conn_comps_area;
    // Iterate and call each function based on the vector order
    for (const auto &func_name : lex_ordering) {
        if (func_name == "area") {
            area_utility = compute_area_utilities(conn_comps, reach_nodes, vertices, time_step);
        } // "position", "reference_path"
        if (func_name == "velocity") {
            velocity_utility = compute_velocity_utilities(conn_comps, reach_nodes, vertices, time_step);
        }
    }

    conn_comps_area = area_utility;
    return conn_comps_area;
}

template <BaseSetAndParents T>
auto OtfCorridorExtractor<T>::compute_area_utilities(const auto &conn_comps, const auto &reach_nodes,
                                                     const auto &vertices, int time_step) {
    // Compute the area of connected components
    auto conn_comps_area_ =
        conn_comps | std::views::transform([&reach_nodes, &vertices](const auto &comp) {
            auto area = 0.0;
            for (const auto &idx : comp) {
                area += reach_nodes.at(idx)->get_set().position_rectangle().area();
            }
            auto comp_vertices =
                comp | std::views::transform([&vertices](const auto &idx) { return vertices.at(idx); });
            return std::make_pair(std::unordered_set<Vertex>{comp_vertices.begin(), comp_vertices.end()}, area);
        });

    auto conn_comps_area =
        std::vector<std::pair<std::unordered_set<Vertex>, double>>{conn_comps_area_.begin(), conn_comps_area_.end()};
    std::vector<double> areas;

    // Get a vector of all areas for each connected component
    for (const auto &[vertices, area] : conn_comps_area) {
        areas.push_back(area);
    }
    // Update area based on max_area
    if (areas.size() > 0) {
        auto max_area = *std::max_element(areas.begin(), areas.end());
        for (size_t i = 0; i < conn_comps_area.size(); ++i) {
            conn_comps_area[i].second = conn_comps_area[i].second / max_area; // Modify area
        }
    }
    // Sort connected components by area in descending order
    std::ranges::sort(conn_comps_area, [](const auto &lhs, const auto &rhs) { return lhs.second > rhs.second; });

    // Log the values in connected_components
    std::cout << "Connected Components (time step " << time_step << "):" << std::endl;
    for (const auto &[vertices, area] : conn_comps_area) {
        std::cout << "Area utility: " << area << ", Vertices: {";
        for (const auto &vertex : vertices) {
            std::cout << vertex << " ";
        }
        std::cout << "}" << std::endl;
    }
    return conn_comps_area;
}

template <BaseSetAndParents T>
auto OtfCorridorExtractor<T>::compute_velocity_utilities(const auto &conn_comps, const auto &reach_nodes,
                                                         const auto &vertices, int time_step) {
    // auto dt;

    // Calculate the value of w_k: Should be a vector
    // w_k(i) = area (r_k(i)) / summation(over-r_k(l) E c_k(j))--(area(r_k(l)))
    auto w_k_ =
        conn_comps | std::views::transform([&reach_nodes, &vertices](const auto &comp) {
            std::vector<double> w_k_area;
            std::cout << "Next connected components..." << std::endl;
            auto w_k_total_area = 0.0;
            for (const auto &idx : comp) {
                w_k_total_area += reach_nodes.at(idx)->get_set().position_rectangle().area();
                std::cout << "w_k_total_area i : " << reach_nodes.at(idx)->get_set().position_rectangle().area()
                          << std::endl;
            }
            std::cout << "Final w_k_total_area : " << w_k_total_area << std::endl;

            // std::vector<double> a_lon_max_curr;
            for (const auto &idx : comp) {
                auto w_k_area_i = (reach_nodes.at(idx)->get_set().position_rectangle().area()) / w_k_total_area;

                // Get and store the values of the
                double v_lon_max_i = reach_nodes.at(idx)->get_set().v_lon_max();
                double v_lon_min_i = reach_nodes.at(idx)->get_set().v_lon_min();

                auto weight = (w_k_area_i * (v_lon_min_i + v_lon_max_i)) / 2;

                std::cout << "Weight : " << weight << " w_k_area_i : " << w_k_area_i << " v_lon_max_i : " << v_lon_max_i
                          << " v_lon_min_i : " << v_lon_min_i << std::endl;
                w_k_area.push_back(weight);
            }

            std::cout << "Size of w_k_area : " << w_k_area.size() << std::endl;
            auto comp_vertices =
                comp | std::views::transform([&vertices](const auto &idx) { return vertices.at(idx); });
            return std::make_pair(std::unordered_set<Vertex>{comp_vertices.begin(), comp_vertices.end()}, w_k_area);
        });

    auto w_k = std::vector<std::pair<std::unordered_set<Vertex>, std::vector<double>>>{w_k_.begin(), w_k_.end()};

    // Calculate w_mean for each connected component
    std::vector<double> w_mean;
    for (const auto &[vertices, weights] : w_k) {
        double w_mean_i = 0.0;

        // Calculate w_mean = sum of (w_k(i) * mean_projection) for each weight in this component
        for (size_t i = 0; i < weights.size(); ++i) {
            w_mean_i += weights[i];
        }
        std::cout << "w_mean_i " << w_mean_i << "weights size " << weights.size() << std::endl;
        w_mean.push_back(w_mean_i); // Store the w_mean for this component
    }

    // Now to calculate velocity utilities
    std::vector<std::pair<std::unordered_set<Vertex>, double>> velocity_utility;

    for (size_t i = 0; i < w_mean.size(); ++i) {
        velocity_utility.push_back(
            std::make_pair(std::unordered_set<Vertex>(), 0.0)); // Add a new pair with default values
        velocity_utility[i].second =
            (w_mean[i] - initial_velocity) / (6 * 0.2 * time_step); // Calculate velocity utility
        velocity_utility[i].first = w_k[i].first;                   // Store respective vertices
        if (std::isnan(velocity_utility[i].second)) {
            velocity_utility[i].second = 0;
        }
    }

    // // Log the values in connected_components
    auto conn_comps_area =
        std::vector<std::pair<std::unordered_set<Vertex>, double>>{velocity_utility.begin(), velocity_utility.end()};

    // Log the values in connected_components
    std::cout << "Connected Components Velocity (time step " << time_step << "):" << std::endl;
    for (const auto &[vertices, vel] : velocity_utility) {
        if (vel < -1 || vel > 1) {
            std::cout << "Wrong!!!" << std::endl;
        }
        std::cout << "Velocity utility: " << vel << ", Vertices: {";
        for (const auto &vertex : vertices) {
            std::cout << vertex << " ";
        }
        std::cout << "}" << std::endl;
    }
    return conn_comps_area;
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
