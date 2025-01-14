#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"
#include "cr_reach_flow/layers/semantic/semantic_splittable.hpp"
#include "cr_reach_flow/model_checking/finite_automaton.hpp"

namespace reach_flow::driving_corridor::utility_heuristic::connected_component {
template <layers::semantic::SemanticSplittable T> class TrapStateUtility : public ConnectedComponentUtility<T, int> {
  private:
    std::shared_ptr<model_checking::FiniteAutomaton> automaton;

  public:
    explicit TrapStateUtility(std::shared_ptr<model_checking::FiniteAutomaton> automaton)
        : automaton(std::move(automaton)) {}

    int compute_utility(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) override {
        if (conn_comp.empty()) {
            return 0;
        }
        // Pick any node of the connected component, since all must be annotated with the same states anyway
        const auto &node = *conn_comp.cbegin();
        const auto &states = node->get_current_automaton_states();
        auto non_trap_counts = states | std::views::transform([this](const auto &state) {
                                   return static_cast<int>(state.size() - automaton->num_trapped(state));
                               });
        return std::ranges::min(non_trap_counts);
    }
};
} // namespace reach_flow::driving_corridor::utility_heuristic::connected_component
