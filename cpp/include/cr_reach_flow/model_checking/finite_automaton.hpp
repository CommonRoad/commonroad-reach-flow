#pragma once

#include "cr_reach_flow/model_checking/minterm.hpp"

#include <boost/functional/hash.hpp>
#include <spot/tl/ltlf.hh>
#include <spot/tl/parse.hh>
#include <spot/twaalgos/hoa.hh>
#include <spot/twaalgos/remprop.hh>
#include <spot/twaalgos/translate.hh>

#include <optional>
#include <set>
#include <unordered_map>

namespace reach_flow::model_checking {
using State = std::vector<unsigned int>;
template <typename T> using StateMap = std::unordered_map<State, T, boost::hash<State>>;
using StateSet = std::set<State>;
template <typename T> using StateSetMap = std::unordered_map<StateSet, T, boost::hash<StateSet>>;

/**
 * Represents a finite automaton on words over the powerset of propositions.
 */
class FiniteAutomaton {
  private:
    std::vector<spot::twa_graph_ptr> spot_automata;
    const spot::bdd_dict_ptr bdict;

    StateSetMap<MintermMap<StateSet>> multi_transitions_cache;

    /**
     * Convert a condition on an automaton edge given as a BDD into a list of minterms.
     *
     * The condition is true iff at least one minterm is satisfied.
     * A minterm is a list of possible negated atomic propositions.
     * It is satisfied iff all its atomic propositions hold.
     *
     * @param cond The condition on the edge.
     * @returns A list of minterms so that their disjunction is the condition.
     */
    std::vector<Minterm> edge_condition_to_minterms(bdd cond) const;

    /**
     * Compute the product of the outgoing edges of the automata.
     *
     * @param out_edges The outgoing edges of the automata as map from destination state to condition.
     * @param partial_product_state The current partial state of the product automaton. Should initially be empty.
     * @param map_state_to_conditions The output map that maps each product destination state to its condition.
     * @param cond The condition that has been accumulated so far.
     */
    static void compute_edge_product(const std::vector<std::unordered_map<unsigned int, bdd>> &out_edges,
                                     State &partial_product_state, StateMap<bdd> &map_state_to_conditions,
                                     bdd cond = bdd_true());

    /**
     * Find all transitions outgoing from the given states.
     *
     * Tries to minimize the minterms by combining the conditions of outgoing edges leading to the same destination.
     *
     * @param states The source states.
     * @returns A list of pairs of minterms and destination states.
     */
    std::vector<std::pair<Minterm, State>> transitions_from(const StateSet &states);

    /**
     * Create a configured translator for converting LTLf formulas to automata.
     *
     * @returns The translator.
     */
    spot::translator get_translator() const;

  public:
    /**
     * Construct the finite automaton accepting those words that make the given LTLf formula true
     *
     * @param ltlf_formulas The LTLf formulas to translate.
     * @param mode How to combine the formulas into a single automaton:
     *            0 = decide automatically
     *            1 = translate individually and then compute the product automaton (faster)
     *            2 = form conjunction of the formulas and translate the result (probably smaller automaton)
     *            3 = translate individually and then compute the product automaton on-the-fly
     */
    explicit FiniteAutomaton(const std::vector<std::string> &ltlf_formulas, int mode = 0);

    /**
     * Get the initial state of the automaton.
     *
     * @returns The initial state.
     */
    State initial_state() const;

    /**
     * Based on the transitions outgoing from the given states get a mapping from minterms to the states they reach.
     *
     * @param states The source states.
     * @returns A mapping from minterms to the states they reach.
     */
    MintermMap<StateSet> multi_transitions_from(const StateSet &states);

    /**
     * Check whether the given state is an accepting state.
     *
     * @returns True if and only if the state is accepting.
     */
    bool is_accepting_state(State state) const;

    /**
     * Counts the number of trap states.
     *
     * @returns the number of trap states.
     */
    int count_trap_states() const;
    //   int count_trap_states() const {
    //     int trap_state_count = 0;

    //     // Iterate over states by their indices
    //     for (size_t state_index = 0; state_index < spot_automaton->num_states(); ++state_index) {
    //         bool is_trap = true;

    //         // Check outgoing transitions for this state index
    //         for (const auto& edge : spot_automaton->out(state_index)) {
    //             is_trap = false; // If there are outgoing transitions, it is not a trap
    //             break;
    //         }

    //         // Increment the count if it is a trap state
    //         if (is_trap) {
    //             ++trap_state_count;
    //         }
    //     }

    //     return trap_state_count;
    // }
};
} // namespace reach_flow::model_checking
