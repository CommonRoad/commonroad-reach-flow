#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"
#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/nodes/concepts/semantic_splittable.hpp"

#include <ranges>

namespace reach_flow::driving_corridor::cost_functions::connected_component {
template <nodes::concepts::SemanticSplittable T> class TrapStateCost : public ConnectedComponentCost<T, size_t> {
  private:
    const std::shared_ptr<model_checking::FiniteAutomaton> automaton;
    const int final_time_step;

  public:
    /**
     * Construct a cost function based on the number of traffic rule violations in the connected component.
     *
     * @param automaton The specification automaton.
     * @param final_time_step The final time step of the reachability analysis.
     */
    explicit TrapStateCost(std::shared_ptr<model_checking::FiniteAutomaton> automaton, int final_time_step)
        : automaton(std::move(automaton)), final_time_step(final_time_step) {}

    /**
     * Compute the cost of the given connected component at the current time step.
     *
     * Traffic rule violations are counted as the number of trapped states of the specification automaton.
     * For the final time step, we consider all non-accepting states to be trapped.
     *
     * @param conn_comp The connected component.
     * @param time_step The current time step.
     * @return The cost of the connected component.
     */
    size_t compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) override {
        if (conn_comp.empty()) {
            return 0;
        }
        // Pick any node of the connected component, since all must be annotated with the same states anyway
        const auto &node = *conn_comp.cbegin();
        const auto &states = node->get_current_automaton_states();
        auto trapped_counts = states | std::views::transform([this, &time_step](const auto &state) {
                                  return time_step == final_time_step ? state.size() - automaton->num_accepting(state)
                                                                      : automaton->num_trapped(state);
                              });
        return std::ranges::min(trapped_counts);
    }
};
} // namespace reach_flow::driving_corridor::cost_functions::connected_component
