#pragma once

#include "cr_reach_flow/nodes/base_set_represented.hpp"
#include "cr_reach_flow/reach_graph/reach_graph.hpp"

namespace reach_flow::driving_corridor {
template <reach_flow::nodes::BaseSetRepresented T> class DrivingCorridor {
  private:
    reach_flow::reach_graph::ReachGraph<T> reach_graph;

  public:
    explicit DrivingCorridor(reach_flow::reach_graph::ReachGraph<T> reach_graph)
        : reach_graph(std::move(reach_graph)) {}

    [[nodiscard]] const reach_flow::reach_graph::ReachGraph<T> &get_reach_graph() const { return reach_graph; }

    [[nodiscard]] std::vector<std::shared_ptr<T>> get_nodes_at_step(int time_step) const {
        return reach_graph.get_nodes_at_step(time_step);
    }
};
} // namespace reach_flow::driving_corridor
