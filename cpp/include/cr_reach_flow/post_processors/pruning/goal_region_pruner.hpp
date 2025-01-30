#pragma once

#include "cr_reach_flow/post_processors/post_processor.hpp"

#include <commonroad_cpp/geometry/shape.h>

#include <ranges>
#include <utility>

namespace reach_flow::post_processors::pruning {
template <nodes::BaseSetRepresented T> class GoalRegionPruner : public PostProcessor<T> {
  private:
    std::shared_ptr<Shape> goal_region;

  public:
    /**
     * Create a new goal region pruner.
     *
     * @param goal_region The goal region.
     */
    explicit GoalRegionPruner(std::shared_ptr<Shape> goal_region) : goal_region(std::move(goal_region)) {}

    /**
     * Prune all nodes from the reachability graph that do not intersect with the goal region at the final time step.
     *
     * @param reach_graph The reachability graph to process.
     */
    void process(graphs::ReachGraph<T> &reach_graph) const override;
};

template <nodes::BaseSetRepresented T> void GoalRegionPruner<T>::process(graphs::ReachGraph<T> &reach_graph) const {
    auto vertices = reach_graph.get_vertices_at_step(reach_graph.get_final_time_step());
    std::ranges::for_each(vertices | std::views::filter([this, &reach_graph](const auto &vertex) {
                              return !reach_graph[vertex].second->get_set().position_rectangle().intersects(
                                  goal_region);
                          }),
                          [&reach_graph](const auto &vertex) { reach_graph.remove_vertex(vertex); });
}
} // namespace reach_flow::post_processors::pruning
