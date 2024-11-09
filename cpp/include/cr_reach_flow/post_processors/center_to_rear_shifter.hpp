#pragma once

#include "cr_reach_flow/nodes/base_set_represented.hpp"
#include "cr_reach_flow/post_processors/post_processor.hpp"
#include "cr_reach_flow/sets/vertex.hpp"

#include <ranges>

namespace reach_flow::post_processors {
template <reach_flow::nodes::BaseSetRepresented T> class CenterToRearShifter : public PostProcessor<T> {
  private:
    const double shift_distance;

  public:
    /**
     * Construct a new center-to-rear shifter.
     *
     * @param wheelbase The vehicle wheelbase.
     */
    CenterToRearShifter(double wheelbase) : shift_distance(wheelbase / 2) {}

    /**
     * Shift the reach graph nodes so that they use the vehicle rear instead of the center as reference point.
     *
     * @param reach_graph The reachability graph to process.
     */
    void process(reach_flow::reach_graph::ReachGraph<T> &reach_graph) const override;
};

template <reach_flow::nodes::BaseSetRepresented T>
void CenterToRearShifter<T>::process(reach_flow::reach_graph::ReachGraph<T> &reach_graph) const {
    for (auto step = reach_graph.get_initial_time_step(); step <= reach_graph.get_final_time_step(); ++step) {
        auto nodes = reach_graph.get_nodes_at_step(step);
        for (const auto &node : nodes) {
            auto &lon_polygon = node->get_set().lon_polygon();
            auto shifted_vertices = lon_polygon.vertices() | std::views::transform([this](const auto &vertex) {
                                        return reach_flow::sets::Vertex{vertex.x - shift_distance, vertex.y};
                                    });
            lon_polygon = reach_flow::sets::Polygon{
                std::vector<reach_flow::sets::Vertex>{shifted_vertices.begin(), shifted_vertices.end()}};
        }
    }
}

} // namespace reach_flow::post_processors
