#pragma once

#include "cr_reach_flow/nodes/concepts/base_set_represented.hpp"
#include "cr_reach_flow/post_processors/post_processor.hpp"
#include "cr_reach_flow/sets/vertex.hpp"

#include <ranges>

namespace reach_flow::post_processors {
template <nodes::concepts::BaseSetRepresented T> class CenterToRearShifter : public PostProcessor<T> {
  private:
    const double shift_distance;

  public:
    /**
     * Construct a new center-to-rear shifter.
     *
     * This only makes sense when the reachable sets are computed in the curvilinear coordinate system.
     * Moreover, we assume that the curvature of the reference path is negligible on segments of length of
     * the rear wheelbase.
     *
     * @param rear_wheelbase The vehicle wheelbase.
     */
    explicit CenterToRearShifter(double rear_wheelbase) : shift_distance(rear_wheelbase) {}

    /**
     * Shift the reach graph nodes so that they use the vehicle rear instead of the center as reference point.
     *
     * @param reach_graph The reachability graph to process.
     */
    void process(graphs::ReachGraph<T> &reach_graph) const override;
};

template <nodes::concepts::BaseSetRepresented T>
void CenterToRearShifter<T>::process(graphs::ReachGraph<T> &reach_graph) const {
    for (auto step = reach_graph.get_initial_time_step(); step <= reach_graph.get_final_time_step(); ++step) {
        const auto graph_vertices = reach_graph.get_vertices_at_step(step);
        for (const auto &graph_vertex : graph_vertices) {
            // Copy the reach node, since we want to modify it
            auto &node = reach_graph[graph_vertex].data;
            node = std::make_shared<T>(*node);
            auto &lon_polygon = node->get_set().lon_polygon();
            auto shifted_vertices = lon_polygon.vertices() | std::views::transform([this](const auto &vertex) {
                                        return sets::Vertex{vertex.x - shift_distance, vertex.y};
                                    });
            lon_polygon =
                sets::ReachPolygon{std::vector<sets::Vertex>{shifted_vertices.begin(), shifted_vertices.end()}};
        }
    }
}

} // namespace reach_flow::post_processors
