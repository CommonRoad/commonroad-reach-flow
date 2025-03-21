#pragma once

#include "cr_reach_flow/driving_corridor/connected_component_extractor.hpp"
#include "cr_reach_flow/driving_corridor/driving_corridor.hpp"
#include "cr_reach_flow/executors/heuristic_computation.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"
#include "cr_reach_flow/reach_graph/reach_graph.hpp"
#include "cr_reach_flow/sets/rectangle.hpp"

#include <boost/polygon/polygon.hpp>
#include <commonroad_cpp/geometry/shape.h>

#include <numeric>
#include <ranges>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace reach_flow::driving_corridor {
template <reach_flow::nodes::BaseSetRepresented T> class DrivingCorridorExtractor {
  private:
    using VertexSet = std::unordered_set<typename reach_flow::reach_graph::ReachGraph<T>::Vertex>;
    using VertexSetVector = std::vector<VertexSet>;
    double initial_velocity, dt, a_lon_max;

    /**
     * Determine the vertices that overlap with the given shape.
     *
     * @param reach_graph The reachability graph.
     * @param shape The shape.
     * @param vertices The vertices.
     * @return The set of vertices that overlap with the shape.
     */
    VertexSet get_overlapping_vertices(
        const reach_graph::ReachGraph<T> &reach_graph, const std::shared_ptr<Shape> &shape,
        const std::vector<typename reach_flow::reach_graph::ReachGraph<T>::Vertex> &vertices) const;

    /**
     * Extract driving corridors up to a certain time step.
     *
     * @param reach_graph The reachability graph.
     * @param time_step The time step up to which to extract the driving corridors.
     * @param current_vertices The vertices to consider at the current time step.
     * @param max_corridors The maximum number of corridors to extract.
     * @return A vector of sets of vertices, each representing a driving corridor.
     */
    VertexSetVector extract_up_to_time(
        const reach_flow::reach_graph::ReachGraph<T> &reach_graph, int time_step, const VertexSet &current_vertices,
        int max_corridors,
        const std::unordered_map<
            int,
            std::vector<std::pair<std::unordered_set<typename reach_flow::reach_graph::ReachGraph<T>::Vertex>, double>>>
            *conn_comps_drivability_utilities = nullptr) const;

    /**
     * Determine which vertices are connected in the position domain.
     *
     * @param reach_graph The reachability graph.
     * @param vertices The set of vertices.
     * @return A vector of sets of vertices, each representing a maximal connected component.
     */
    VertexSetVector connected_components(const reach_flow::reach_graph::ReachGraph<T> &reach_graph,
                                         const VertexSet &vertices) const;

    /**
     * Compute the drivable area of a set of vertices.
     *
     * @param reach_graph The reachability graph.
     * @param vertices The set of vertices.
     * @return Size of the drivable area of the nodes associated with the vertices.
     */
    double drivable_area_of_vertices(const reach_flow::reach_graph::ReachGraph<T> &reach_graph,
                                     const VertexSet &vertices) const;

  public:
    /**
     * Extract driving corridors from the reachability graph.
     *
     * @param reach_graph The reachability graph.
     * @param shape If non-null the driving corridors must overlap with this shape in the final time step.
     *     It is expected that the shape is already in the same coordinate system as the reachability graph.
     * @param max_corridors The maximum number of corridors to extract.
     * @return The extracted driving corridors.
     */
    std::vector<DrivingCorridor<T>> extract(
        const reach_flow::reach_graph::ReachGraph<T> &reach_graph, const std::shared_ptr<Shape> &shape = nullptr,
        int max_corridors = std::numeric_limits<int>::max(),
        const std::unordered_map<
            int,
            std::vector<std::pair<std::unordered_set<typename reach_flow::reach_graph::ReachGraph<T>::Vertex>, double>>>
            *conn_comps_drivability_utilities = nullptr) const;

    /**
     * Extract lateral driving corridors using a longitudinal driving corridor and a longitudinal trajectory.
     *
     * @param driving_corridor The longitudinal driving corridor.
     * @param lon_trajectory The longitudinal trajectory. Only nodes that overlap with the trajectory are considered.
     * @param max_corridors The maximum number of corridors to extract.
     * @return The extracted driving corridors.
     */
    std::vector<DrivingCorridor<T>> extract_lateral(const DrivingCorridor<T> &driving_corridor,
                                                    const std::unordered_map<int, double> &lon_trajectory,
                                                    int max_corridors = std::numeric_limits<int>::max()) const;
};

template <reach_flow::nodes::BaseSetRepresented T> std::vector<DrivingCorridor<T>> DrivingCorridorExtractor<T>::extract(
    const reach_flow::reach_graph::ReachGraph<T> &reach_graph, const std::shared_ptr<Shape> &shape, int max_corridors,
    const std::unordered_map<
        int,
        std::vector<std::pair<std::unordered_set<typename reach_flow::reach_graph::ReachGraph<T>::Vertex>, double>>>
        *conn_comps_drivability_utilities) const {
    // Find nodes at the final time step overlapping with the goal shape
    auto terminal_step = reach_graph.get_final_time_step();
    auto terminal_vertices = reach_graph.get_vertices_at_step(terminal_step);
    auto overlapping_vertices = get_overlapping_vertices(reach_graph, shape, terminal_vertices);

    // Compute sets of vertices, each representing a driving corridor
    auto all_dc_vertices = extract_up_to_time(reach_graph, terminal_step, overlapping_vertices, max_corridors,
                                              conn_comps_drivability_utilities);

    // Convert to actual driving corridors by extracting the corresponding subgraph from the reachability graph
    auto driving_corridors = all_dc_vertices | std::views::transform([&reach_graph](const auto &vertices) {
                                 return DrivingCorridor<T>{reach_graph.filter_by_vertices(vertices)};
                             }) |
                             std::views::take(max_corridors);
    return {driving_corridors.begin(), driving_corridors.end()};
}

template <reach_flow::nodes::BaseSetRepresented T> std::vector<DrivingCorridor<T>>
DrivingCorridorExtractor<T>::extract_lateral(const DrivingCorridor<T> &driving_corridor,
                                             const std::unordered_map<int, double> &lon_trajectory,
                                             int max_corridors) const {
    // Remove all nodes from the reach graph of the corridor that do not overlap with the longitudinal trajectory
    auto reach_graph = driving_corridor.get_reach_graph().filter_by_lon_trajectory(lon_trajectory);
    // ... and then process as usual
    return extract(reach_graph, nullptr, max_corridors);
}

template <reach_flow::nodes::BaseSetRepresented T>
DrivingCorridorExtractor<T>::VertexSet DrivingCorridorExtractor<T>::get_overlapping_vertices(
    const reach_graph::ReachGraph<T> &reach_graph, const std::shared_ptr<Shape> &shape,
    const std::vector<typename reach_flow::reach_graph::ReachGraph<T>::Vertex> &vertices) const {
    if (shape != nullptr) {
        auto overlapping_vertices =
            vertices | std::views::filter([&reach_graph, &shape](const auto &vertex) {
                return reach_graph[vertex].second->get_set().position_rectangle().intersects(shape);
            });
        return {overlapping_vertices.begin(), overlapping_vertices.end()};
    } else {
        return {vertices.begin(), vertices.end()};
    }
}

template <reach_flow::nodes::BaseSetRepresented T>
DrivingCorridorExtractor<T>::VertexSetVector DrivingCorridorExtractor<T>::extract_up_to_time(
    const reach_flow::reach_graph::ReachGraph<T> &reach_graph, int time_step, const VertexSet &current_vertices,
    int max_corridors,
    const std::unordered_map<
        int,
        std::vector<std::pair<std::unordered_set<typename reach_flow::reach_graph::ReachGraph<T>::Vertex>, double>>>
        *conn_comps_drivability_utilities) const {
    if (time_step < reach_graph.get_initial_time_step()) {
        // If we surpassed the initial step, return an empty set of vertices, which initiates a new corridor
        return {{}};
    }

    // Compute the connected components of the current vertices
    auto conn_comps = connected_components(reach_graph, current_vertices);

    // Compute the size of the drivable area of each component and sort by size descending
    std::vector<std::pair<VertexSet, double>> conn_comps_area;
    conn_comps_area.reserve(conn_comps.size());

    // Call a function from heuristic computation to return sorted conn_comps based only on drivability heuristics
    if (conn_comps_drivability_utilities->find(time_step) != conn_comps_drivability_utilities->end()) {
        conn_comps_area = (*conn_comps_drivability_utilities).at(time_step);
    } else {
        std::transform(std::make_move_iterator(conn_comps.begin()), std::make_move_iterator(conn_comps.end()),
                       std::back_inserter(conn_comps_area), [this, &reach_graph](auto conn_comp) {
                           auto area = drivable_area_of_vertices(reach_graph, conn_comp);
                           return std::make_pair(std::move(conn_comp), area);
                       });

        std::sort(conn_comps_area.begin(), conn_comps_area.end(),
                  [](const auto &lhs, const auto &rhs) { return lhs.second > rhs.second; });
    }
    VertexSetVector all_dc_vertices;
    for (const auto &conn_comp : conn_comps_area | std::views::keys) {
        if (all_dc_vertices.size() >= max_corridors) {
            // Stop if we already have enough corridors
            break;
        }

        // Determine the predecessors of each connected component
        VertexSet predecessors;
        for (const auto &vertex : conn_comp) {
            const auto &pred = reach_graph.get_predecessors(vertex);
            predecessors.insert(pred.begin(), pred.end());
        }

        // Recursively compute the driving corridors for the parents
        auto all_dc_vertices_rec =
            extract_up_to_time(reach_graph, time_step - 1, predecessors, max_corridors - all_dc_vertices.size(),
                               conn_comps_drivability_utilities);

        // Add the vertices of the current connected component to all driving corridors
        for (auto &dc_vertices : all_dc_vertices_rec) {
            dc_vertices.insert(conn_comp.begin(), conn_comp.end());
        }

        std::ranges::move(all_dc_vertices_rec, std::back_inserter(all_dc_vertices));
    }

    //    std::unordered_map<VertexSet, double> dc_score;
    //    for (const auto &dc_set: all_dc_vertices) {
    //        dc_score[dc_set] = 0;
    //        for (int t = 0; t <= 20; t++) {
    //            if (dc_set in conn_comps_drivability_utilities[t]) {
    //                dc_score[dc_set] += conn_comps_drivability_utilities[t][dc_set];
    //            }
    //        }
    //        std::cout << "DC Score: " << dc_set << " --> " << dc_score[dc_set] << std::endl;
    //    }

    return all_dc_vertices;
}

template <reach_flow::nodes::BaseSetRepresented T> DrivingCorridorExtractor<T>::VertexSetVector
DrivingCorridorExtractor<T>::connected_components(const reach_flow::reach_graph::ReachGraph<T> &reach_graph,
                                                  const DrivingCorridorExtractor<T>::VertexSet &vertices) const {
    // Convert vertices to a vector so that we have indices to map the connected components back to the vertices
    std::vector<typename reach_flow::reach_graph::ReachGraph<T>::Vertex> vertices_vec{vertices.cbegin(),
                                                                                      vertices.cend()};
    // Compute the connected components of the associated drivable area
    auto reach_nodes =
        vertices_vec | std::views::transform([&reach_graph](const auto &vertex) { return reach_graph[vertex].second; });
    auto conn_comps =
        ConnectedComponentExtractor<T>::connected_components_by_annotation({reach_nodes.begin(), reach_nodes.end()});

    // Map the connected components back to the vertices
    auto vertex_conn_comps =
        conn_comps | std::views::transform([&vertices_vec](const auto &conn_comp) {
            auto vertex_set =
                conn_comp | std::views::transform([&vertices_vec](const auto &idx) { return vertices_vec[idx]; });
            return VertexSet{vertex_set.begin(), vertex_set.end()};
        });

    return {vertex_conn_comps.begin(), vertex_conn_comps.end()};
}

template <reach_flow::nodes::BaseSetRepresented T>
double DrivingCorridorExtractor<T>::drivable_area_of_vertices(const reach_flow::reach_graph::ReachGraph<T> &reach_graph,
                                                              const VertexSet &vertices) const {
    return std::accumulate(vertices.cbegin(), vertices.cend(), 0.0, [&reach_graph](double acc, const auto &vertex) {
        return acc + reach_graph[vertex].second->get_set().position_rectangle().area();
    });
}

} // namespace reach_flow::driving_corridor
