#pragma once

#include "cr_reach_flow/graphs/reach_graph.hpp"

namespace reach_flow::driving_corridor {
template <typename T> class DrivingCorridor {
  private:
    graphs::ReachGraph<T> reach_graph;

  public:
    explicit DrivingCorridor(graphs::ReachGraph<T> reach_graph) : reach_graph(std::move(reach_graph)) {}

    const graphs::ReachGraph<T> &get_reach_graph() const { return reach_graph; }

    std::vector<std::shared_ptr<T>> get_nodes_at_step(int time_step) const {
        return reach_graph.get_nodes_at_step(time_step);
    }
};
} // namespace reach_flow::driving_corridor
