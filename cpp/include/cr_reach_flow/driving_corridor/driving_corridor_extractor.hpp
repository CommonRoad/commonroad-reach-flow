#pragma once

#include "cr_reach_flow/driving_corridor/connected_component_extractor.hpp"
#include "cr_reach_flow/driving_corridor/driving_corridor.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/utility_factory.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"
#include "cr_reach_flow/reach_graph/reach_graph.hpp"

#include <boost/polygon/polygon.hpp>
#include <commonroad_cpp/geometry/shape.h>

#include <concepts>
#include <numeric>
#include <ranges>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace reach_flow::driving_corridor {
template <nodes::BaseSetRepresented T, std::totally_ordered U> class DrivingCorridorExtractor {
  private:
    using VertexSet = std::unordered_set<typename reach_graph::ReachGraph<T>::Vertex>;
    using VertexSetVector = std::vector<VertexSet>;
    using UtilityPtr = std::shared_ptr<utility_heuristic::connected_component::ConnectedComponentUtility<T, U>>;

    const UtilityPtr utility_heuristic;

    /**
     * Determine the vertices that overlap with the given shape.
     *
     * @param reach_graph The reachability graph.
     * @param shape The shape.
     * @param vertices The vertices.
     * @return The set of vertices that overlap with the shape.
     */
    VertexSet get_overlapping_vertices(const reach_graph::ReachGraph<T> &reach_graph,
                                       const std::shared_ptr<Shape> &shape,
                                       const std::vector<typename reach_graph::ReachGraph<T>::Vertex> &vertices) const;

    /**
     * Extract driving corridors up to a certain time step.
     *
     * @param reach_graph The reachability graph.
     * @param time_step The time step up to which to extract the driving corridors.
     * @param current_vertices The vertices to consider at the current time step.
     * @param max_corridors The maximum number of corridors to extract.
     * @return A vector of sets of vertices, each representing a driving corridor.
     */
    VertexSetVector extract_up_to_time(const reach_graph::ReachGraph<T> &reach_graph, int time_step,
                                       const VertexSet &current_vertices, int max_corridors) const;

    /**
     * Determine which vertices are connected in the position domain.
     *
     * @param reach_graph The reachability graph.
     * @param vertices The set of vertices.
     * @return A vector of sets of vertices, each representing a maximal connected component.
     */
    VertexSetVector connected_components(const reach_graph::ReachGraph<T> &reach_graph,
                                         const VertexSet &vertices) const;

    /**
     * Get the utility value of a set of vertices (connected component) at the current time step.
     *
     * @param reach_graph The reachability graph.
     * @param vertices A set of vertices representing a connected component.
     * @param time_step The current time step.
     * @return The utility value of the connected component.
     */
    U get_connected_component_utility(const reach_graph::ReachGraph<T> &reach_graph, const VertexSet &vertices,
                                      int time_step) const;

    const static inline utility_heuristic::UtilityFactory<T> utility_factory{};

    /**
     * Create the default drivability heuristic (sum of drivable area).
     *
     * @return The default drivability heuristic.
     */
    static UtilityPtr make_default_drivability_heuristic()
        requires std::same_as<U, double>
    {
        return utility_factory.make_sum_utility(utility_factory.make_area_utility());
    }

  public:
    /**
     * Create a driving corridor extractor using the given utility heuristic.
     *
     * @param utility_heuristic Optional utility heuristic to determine the suitability of a connected component for
     *     motion planning. If this is std::nullopt, we use the sum of the drivable area by default.
     */
    explicit DrivingCorridorExtractor(std::optional<UtilityPtr> utility_heuristic = std::nullopt)
        requires(std::same_as<U, double>)
        : utility_heuristic(std::move(utility_heuristic.value_or(make_default_drivability_heuristic()))) {}

    /**
     * Create a driving corridor extractor using the given utility heuristic.
     *
     * @param utility_heuristic Utility heuristic to determine the suitability of a connected component for motion
     *     planning.
     */
    explicit DrivingCorridorExtractor(UtilityPtr utility_heuristic)
        requires(!std::same_as<U, double>)
        : utility_heuristic(std::move(utility_heuristic)) {}

    /**
     * Extract driving corridors from the reachability graph.
     *
     * @param reach_graph The reachability graph.
     * @param shape If non-null the driving corridors must overlap with this shape in the final time step.
     *     It is expected that the shape is already in the same coordinate system as the reachability graph.
     * @param max_corridors The maximum number of corridors to extract.
     * @return The extracted driving corridors.
     */
    std::vector<DrivingCorridor<T>> extract(const reach_graph::ReachGraph<T> &reach_graph,
                                            const std::shared_ptr<Shape> &shape = nullptr,
                                            int max_corridors = std::numeric_limits<int>::max());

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
                                                    int max_corridors = std::numeric_limits<int>::max());
};

template <nodes::BaseSetRepresented T, std::totally_ordered U>
std::vector<DrivingCorridor<T>> DrivingCorridorExtractor<T, U>::extract(const reach_graph::ReachGraph<T> &reach_graph,
                                                                        const std::shared_ptr<Shape> &shape,
                                                                        int max_corridors) {
    if (reach_graph.get_initial_time_step() > reach_graph.get_final_time_step()) {
        // No corridors if graph is empty
        return {};
    }
    // Find nodes at the final time step overlapping with the goal shape
    auto terminal_step = reach_graph.get_final_time_step();
    auto terminal_vertices = reach_graph.get_vertices_at_step(terminal_step);
    auto overlapping_vertices = get_overlapping_vertices(reach_graph, shape, terminal_vertices);

    // Compute sets of vertices, each representing a driving corridor
    auto all_dc_vertices = extract_up_to_time(reach_graph, terminal_step, overlapping_vertices, max_corridors);

    // Convert to actual driving corridors by extracting the corresponding subgraph from the reachability graph
    auto driving_corridors = all_dc_vertices | std::views::transform([&reach_graph](const auto &vertices) {
                                 return DrivingCorridor<T>{reach_graph.filter_by_vertices(vertices)};
                             }) |
                             std::views::take(max_corridors);
    return {driving_corridors.begin(), driving_corridors.end()};
}

template <nodes::BaseSetRepresented T, std::totally_ordered U> std::vector<DrivingCorridor<T>>
DrivingCorridorExtractor<T, U>::extract_lateral(const DrivingCorridor<T> &driving_corridor,
                                                const std::unordered_map<int, double> &lon_trajectory,
                                                int max_corridors) {
    // Remove all nodes from the reach graph of the corridor that do not overlap with the longitudinal trajectory
    auto reach_graph = driving_corridor.get_reach_graph().filter_by_lon_trajectory(lon_trajectory);
    // ... and then process as usual
    return extract(reach_graph, nullptr, max_corridors);
}

template <nodes::BaseSetRepresented T, std::totally_ordered U>
typename DrivingCorridorExtractor<T, U>::VertexSet DrivingCorridorExtractor<T, U>::get_overlapping_vertices(
    const reach_graph::ReachGraph<T> &reach_graph, const std::shared_ptr<Shape> &shape,
    const std::vector<typename reach_graph::ReachGraph<T>::Vertex> &vertices) const {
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

template <nodes::BaseSetRepresented T, std::totally_ordered U> typename DrivingCorridorExtractor<T, U>::VertexSetVector
DrivingCorridorExtractor<T, U>::extract_up_to_time(const reach_graph::ReachGraph<T> &reach_graph, int time_step,
                                                   const VertexSet &current_vertices, int max_corridors) const {
    if (time_step < reach_graph.get_initial_time_step()) {
        // If we surpassed the initial step, return an empty set of vertices, which initiates a new corridor
        return {{}};
    }

    // Compute the connected components of the current vertices
    auto conn_comps = connected_components(reach_graph, current_vertices);

    // Compute the utility of each component and sort by utility descending
    std::vector<std::pair<VertexSet, U>> conn_comps_utility;
    conn_comps_utility.reserve(conn_comps.size());
    std::transform(std::make_move_iterator(conn_comps.begin()), std::make_move_iterator(conn_comps.end()),
                   std::back_inserter(conn_comps_utility), [this, &reach_graph, &time_step](auto conn_comp) {
                       auto utility = get_connected_component_utility(reach_graph, conn_comp, time_step);
                       return std::make_pair(std::move(conn_comp), std::move(utility));
                   });
    // We need to return a reference from the lambda to avoid copying LazyLexValues when comparing
    std::ranges::sort(conn_comps_utility, std::greater{}, [](auto &pair) -> U & { return pair.second; });

    VertexSetVector all_dc_vertices;
    for (const auto &conn_comp : conn_comps_utility | std::views::keys) {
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
            extract_up_to_time(reach_graph, time_step - 1, predecessors, max_corridors - all_dc_vertices.size());

        // Add the vertices of the current connected component to all driving corridors
        for (auto &dc_vertices : all_dc_vertices_rec) {
            dc_vertices.insert(conn_comp.begin(), conn_comp.end());
        }

        std::ranges::move(all_dc_vertices_rec, std::back_inserter(all_dc_vertices));
    }

    return all_dc_vertices;
}

template <nodes::BaseSetRepresented T, std::totally_ordered U> typename DrivingCorridorExtractor<T, U>::VertexSetVector
DrivingCorridorExtractor<T, U>::connected_components(const reach_graph::ReachGraph<T> &reach_graph,
                                                     const VertexSet &vertices) const {
    // Convert vertices to a vector so that we have indices to map the connected components back to the vertices
    std::vector<typename reach_graph::ReachGraph<T>::Vertex> vertices_vec{vertices.cbegin(), vertices.cend()};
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

template <nodes::BaseSetRepresented T, std::totally_ordered U>
U DrivingCorridorExtractor<T, U>::get_connected_component_utility(const reach_graph::ReachGraph<T> &reach_graph,
                                                                  const VertexSet &vertices, int time_step) const {
    auto reach_nodes =
        vertices | std::views::transform([&reach_graph](const auto &vertex) { return reach_graph[vertex].second; });
    return utility_heuristic->compute_utility({reach_nodes.begin(), reach_nodes.end()}, time_step);
}

} // namespace reach_flow::driving_corridor
