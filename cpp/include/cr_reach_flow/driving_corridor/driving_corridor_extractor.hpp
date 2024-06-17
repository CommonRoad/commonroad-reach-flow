#pragma once

#include "cr_reach_flow/data_structure/reach_graph.hpp"
#include "cr_reach_flow/driving_corridor/driving_corridor.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"
#include "cr_reach_flow/sets/rectangle.hpp"

#include <boost/polygon/polygon.hpp>
#include <commonroad_cpp/geometry/shape.h>

#include <numeric>
#include <ranges>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace reach_flow::driving_corridor {
template <reach_flow::nodes::BaseSetRepresented T> class DrivingCorridorExtractor {
  private:
    using VertexSet = std::unordered_set<typename reach_flow::data_structure::ReachGraph<T>::Vertex>;
    using VertexSetVector = std::vector<VertexSet>;

    static double connected_component_area(const reach_flow::data_structure::ReachGraph<T> &reach_graph,
                                           const VertexSet &vertices) {
        return std::accumulate(vertices.begin(), vertices.end(), 0.0, [&reach_graph](double acc, const auto &vertex) {
            return acc + reach_graph[vertex].second->get_set().position_rectangle().area();
        });
    }

    VertexSetVector connected_components(const reach_flow::data_structure::ReachGraph<T> &reach_graph,
                                         const VertexSet &vertices) const;

    VertexSetVector extract_rec(const reach_flow::data_structure::ReachGraph<T> &reach_graph, int time_step,
                                const VertexSet &current_vertices,
                                std::optional<int> max_corridors = std::nullopt) const;

  public:
    /**
     * Extract driving corridors from the reachability graph.
     *
     * @param reach_graph
     */
    std::vector<DrivingCorridor<T>> extract(const reach_flow::data_structure::ReachGraph<T> &reach_graph,
                                            const std::shared_ptr<Shape> &shape = nullptr) const;
};

template <reach_flow::nodes::BaseSetRepresented T> DrivingCorridorExtractor<T>::VertexSetVector
DrivingCorridorExtractor<T>::connected_components(const reach_flow::data_structure::ReachGraph<T> &reach_graph,
                                                  const DrivingCorridorExtractor<T>::VertexSet &vertices) const {
    // Convert vertices to a vector so that we have indices to map the connected components back to the vertices
    std::vector<typename reach_flow::data_structure::ReachGraph<T>::Vertex> vertices_vec{vertices.cbegin(),
                                                                                         vertices.cend()};
    auto rectangles_ = vertices_vec | std::views::transform([&reach_graph](const auto &vertex) {
                           return reach_graph[vertex].second->get_set().position_rectangle();
                       });
    std::vector<reach_flow::sets::Rectangle> rectangles{rectangles_.begin(), rectangles_.end()};

    auto rect_conn_comps = reach_flow::sets::Rectangle::connected_components(rectangles);

    auto vertex_conn_comps =
        rect_conn_comps | std::views::transform([&vertices_vec](const auto &conn_comp) {
            auto vertex_set =
                conn_comp | std::views::transform([&vertices_vec](const auto &idx) { return vertices_vec[idx]; });
            return VertexSet{vertex_set.begin(), vertex_set.end()};
        });

    return {vertex_conn_comps.begin(), vertex_conn_comps.end()};
}

template <reach_flow::nodes::BaseSetRepresented T> std::vector<DrivingCorridor<T>>
DrivingCorridorExtractor<T>::extract(const reach_flow::data_structure::ReachGraph<T> &reach_graph,
                                     const std::shared_ptr<Shape> &shape) const {
    // 1. Find nodes at the final time step overlapping with the goal shape (take care of coordinate system
    // transformations?)
    auto terminal_step = reach_graph.get_final_time_step();
    auto terminal_vertices = reach_graph.get_vertices_at_step(terminal_step);
    VertexSet current_vertices;
    if (shape != nullptr) {
        auto overlapping_vertices =
            terminal_vertices | std::views::filter([&reach_graph, &shape](const auto &vertex) {
                return reach_graph[vertex].second->get_set().position_rectangle().intersects(shape);
            });
        current_vertices = {overlapping_vertices.begin(), overlapping_vertices.end()};
    } else {
        current_vertices = {terminal_vertices.begin(), terminal_vertices.end()};
    }

    // Create driving corridors as subgraphs of the reach graph by using
    // boost::filtered_graph();
    // boost::copy_graph();
    // to do so, the extract rec method needs to return vertex references
    // Driving corridor internally stores a reach graph (since it is a subgraph of the original reachability graph)
    // could make extractor a friend to give only it access to the graph (or just add a getter)
    // Then we can reuse most of the code for the lateral driving corridor, since we just do the same in the subgraph (+
    // lon_pos filtering)
    auto all_dc_vertices = extract_rec(reach_graph, terminal_step, current_vertices, std::nullopt);

    auto driving_corridors = all_dc_vertices | std::views::transform([&reach_graph](const auto &vertices) {
                                 return DrivingCorridor<T>{reach_graph.filter_by_vertices(vertices)};
                             });

    return {driving_corridors.begin(), driving_corridors.end()};

    // 2. Compute connected components of terminal nodes
    // 3. For each terminal connected component go backward in time and create a graph of connected components
    // 3a. Look at the parents of the nodes in the current component
    // 3b. Compute connected components of the parents
    // 3c. Recurse for every connected component
    // 4. Every path in the graph of connected components is a driving corridor
}

template <reach_flow::nodes::BaseSetRepresented T> DrivingCorridorExtractor<T>::VertexSetVector
DrivingCorridorExtractor<T>::extract_rec(const reach_flow::data_structure::ReachGraph<T> &reach_graph, int time_step,
                                         const VertexSet &current_vertices, std::optional<int> max_corridors) const {
    if (time_step < reach_graph.get_initial_time_step()) {
        return {{}};
    }

    auto conn_comps = connected_components(reach_graph, current_vertices);
    std::vector<std::pair<VertexSet, double>> conn_comps_area;
    conn_comps_area.reserve(conn_comps.size());
    std::transform(std::make_move_iterator(conn_comps.begin()), std::make_move_iterator(conn_comps.end()),
                   std::back_inserter(conn_comps_area), [&reach_graph](auto conn_comp) {
                       auto area = connected_component_area(reach_graph, conn_comp);
                       return std::make_pair(std::move(conn_comp), area);
                   });
    std::sort(conn_comps_area.begin(), conn_comps_area.end(),
              [](const auto &lhs, const auto &rhs) { return lhs.second > rhs.second; });

    VertexSetVector all_dc_vertices;
    for (const auto &conn_comp : conn_comps_area | std::views::keys) {
        if (max_corridors.has_value() && all_dc_vertices.size() >= max_corridors.value()) {
            break;
        }
        VertexSet parents;
        for (const auto &vertex : conn_comp) {
            const auto &pred = reach_graph.get_predecessors(vertex);
            parents.insert(pred.begin(), pred.end());
        }
        auto all_dc_vertices_rec = extract_rec(reach_graph, time_step - 1, parents, std::nullopt);
        for (auto &dc_vertices : all_dc_vertices_rec) {
            dc_vertices.insert(conn_comp.begin(), conn_comp.end());
        }
        std::ranges::move(all_dc_vertices_rec, std::back_inserter(all_dc_vertices));
    }

    return all_dc_vertices;
}

} // namespace reach_flow::driving_corridor
