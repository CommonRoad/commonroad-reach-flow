#pragma once

#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/post_processors/post_processor.hpp"

#include <ranges>

namespace reach_flow::post_processors::pruning {
template <typename T> class DanglingNodePruner : public PostProcessor<T> {
  public:
    /**
     * Prune all dangling nodes from the reachability graph.
     *
     * @param reach_graph The reachability graph to process.
     */
    void process(reach_flow::data_structure::ReachGraph<T> &reach_graph) const override;
};

template <typename T>
void DanglingNodePruner<T>::process(reach_flow::data_structure::ReachGraph<T> &reach_graph) const {
    for (auto step = reach_graph.get_final_time_step() - 1; step >= reach_graph.get_initial_time_step(); --step) {
        auto vertices = reach_graph.get_vertices_at_step(step);
        std::ranges::for_each(vertices | std::views::filter([&reach_graph](const auto &vertex) {
                                  return reach_graph.num_successors(vertex) == 0;
                              }),
                              [&reach_graph](const auto &vertex) { reach_graph.remove_vertex(vertex); });
    }
}

template <> class DanglingNodePruner<reach_flow::nodes::DynamicReachNode>
    : public PostProcessor<reach_flow::nodes::DynamicReachNode> {};
} // namespace reach_flow::post_processors::pruning
