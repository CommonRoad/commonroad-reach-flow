#pragma once

#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/nodes/concepts/semantic_splittable.hpp"
#include "cr_reach_flow/post_processors/post_processor.hpp"

#include <algorithm>
#include <utility>

namespace reach_flow::post_processors::pruning {
template <nodes::concepts::SemanticSplittable T> class SemanticFinalStatePruner : public PostProcessor<T> {
  private:
    std::shared_ptr<model_checking::FiniteAutomaton> automaton;

  public:
    /**
     * Create a new semantic final state pruner.
     *
     * @param automaton The automaton used to determine whether a state is a final state.
     */
    explicit SemanticFinalStatePruner(std::shared_ptr<model_checking::FiniteAutomaton> automaton)
        : automaton(std::move(automaton)) {}

    /**
     * Prune all nodes from the reachability graph that did not reach a final state at the final time step.
     *
     * @param reach_graph The reachability graph to process.
     */
    void process(graphs::ReachGraph<T> &reach_graph) const override;
};

template <nodes::concepts::SemanticSplittable T>
void SemanticFinalStatePruner<T>::process(graphs::ReachGraph<T> &reach_graph) const {
    const auto &vertices = reach_graph.get_vertices_at_step(reach_graph.get_final_time_step());
    for (const auto &vertex : vertices) {
        if (std::ranges::none_of(reach_graph[vertex].second->get_current_automaton_states(),
                                 [this](const auto &state) { return automaton->is_accepting_state(state); })) {
            reach_graph.remove_vertex(vertex);
        }
    }
}
} // namespace reach_flow::post_processors::pruning
