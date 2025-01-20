#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"
#include "cr_reach_flow/layers/semantic/semantic_splittable.hpp"
#include "cr_reach_flow/model_checking/finite_automaton.hpp"

namespace reach_flow::driving_corridor::utility_heuristic::connected_component {
template <layers::semantic::SemanticSplittable T> class TrapStateUtility : public ConnectedComponentUtility<T, int> {
  private:
    const std::shared_ptr<model_checking::FiniteAutomaton> automaton;
    const int final_time_step;

  public:
    /**
     * Construct a utility heuristic based on the number of traffic rule violations in the connected component.
     *
     * @param automaton The specification automaton.
     * @param final_time_step The final time step of the reachability analysis.
     */
    explicit TrapStateUtility(std::shared_ptr<model_checking::FiniteAutomaton> automaton, int final_time_step)
        : automaton(std::move(automaton)), final_time_step(final_time_step) {}

    /**
     * Compute the utility of the given connected component at the current time step.
     *
     * Traffic rule violations are counted as the number of trapped states of the specification automaton.
     * For the final time step, we consider all non-accepting states to be trapped.
     *
     * @param conn_comp The connected component.
     * @param time_step The current time step.
     * @return The utility of the connected component.
     */
    int compute_utility(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) override {
        if (conn_comp.empty()) {
            return 0;
        }
        // Pick any node of the connected component, since all must be annotated with the same states anyway
        const auto &node = *conn_comp.cbegin();
        const auto &states = node->get_current_automaton_states();
        auto non_trap_counts =
            states | std::views::transform([this, &time_step](const auto &state) {
                return static_cast<int>(time_step == final_time_step ? automaton->num_accepting(state)
                                                                     : state.size() - automaton->num_trapped(state));
            });
        return std::ranges::min(non_trap_counts);
    }
};
} // namespace reach_flow::driving_corridor::utility_heuristic::connected_component
