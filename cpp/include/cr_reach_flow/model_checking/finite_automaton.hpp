#pragma once

#include "cr_reach_flow/model_checking/minterm.hpp"

#include <boost/functional/hash.hpp>
#include <spot/tl/parse.hh>
#include <spot/twaalgos/hoa.hh>
#include <spot/twaalgos/translate.hh>

#include <set>
#include <unordered_map>

namespace reach_flow::model_checking {
using SpotState = unsigned int;
using AutState = std::vector<SpotState>;
template <typename T> using AutStateMap = std::unordered_map<AutState, T, boost::hash<AutState>>;
using AutStateSet = std::set<AutState>;
template <typename T> using AutStateSetMap = std::unordered_map<AutStateSet, T, boost::hash<AutStateSet>>;

/**
 * Represents a finite automaton on words over the powerset of propositions.
 */
class FiniteAutomaton {
  private:
    std::vector<spot::twa_graph_ptr> spot_automata;
    const spot::bdd_dict_ptr bdict;
    const bool complete;

    std::vector<std::unordered_set<SpotState>> trap_states;

    AutStateSetMap<std::vector<std::pair<Minterm, AutState>>> transitions_cache;
    AutStateSetMap<MintermMap<AutStateSet>> multi_transitions_cache;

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
    static void compute_edge_product(const std::vector<std::unordered_map<SpotState, bdd>> &out_edges,
                                     AutState &partial_product_state, AutStateMap<bdd> &map_state_to_conditions,
                                     bdd cond = bdd_true());

    /**
     * Create a configured translator for converting LTLf formulas to automata.
     *
     * @returns The translator.
     */
    spot::translator get_translator() const;

    /**
     * Create a configured postprocessor for the Spot automaton.
     *
     * @return The postprocessor.
     */
    spot::postprocessor get_postprocessor() const;

    /**
     * Determine the set of trapped states of a spot automaton.
     *
     * A state is trapped if it cannot reach any accepting state.
     *
     * @param automaton The spot automaton.
     * @return The set of trapped states.
     */
    static std::unordered_set<SpotState> trapped_states(const spot::twa_graph_ptr &automaton);

  public:
    /**
     * Construct the finite automaton accepting those words that make the given LTLf formula true
     *
     * @param ltlf_formulas The LTLf formulas to translate.
     * @param complete Whether to create a complete automaton or one where trap state are removed.
     * @param mode How to combine the formulas into a single automaton:
     *            0 = decide automatically
     *            1 = translate individually and then compute the product automaton (faster)
     *            2 = form conjunction of the formulas and translate the result (probably smaller automaton)
     *            3 = translate individually and then compute the product automaton on-the-fly
     */
    explicit FiniteAutomaton(const std::vector<std::string> &ltlf_formulas, bool complete = false, int mode = 0);

    /**
     * Get the initial state of the automaton.
     *
     * @returns The initial state.
     */
    AutState initial_state() const;

    /**
     * Find all transitions outgoing from the given states.
     *
     * Tries to minimize the minterms by combining the conditions of outgoing edges leading to the same destination.
     *
     * @param states The source states.
     * @returns A list of pairs of minterms and destination states.
     */
    const std::vector<std::pair<Minterm, AutState>> &transitions_from(const AutStateSet &states);

    /**
     * Based on the transitions outgoing from the given states get a mapping from minterms to the states they reach.
     *
     * @param states The source states.
     * @returns A mapping from minterms to the states they reach.
     */
    const MintermMap<AutStateSet> &multi_transitions_from(const AutStateSet &states);

    /**
     * Check whether the given state is an accepting state.
     *
     * @param state The state to check.
     * @returns True if and only if the state is accepting.
     */
    bool is_accepting_state(const AutState &state) const;

    /**
     * Determine the number of sub-automata that are in an accepting state for the given state.
     *
     * @param state The state.
     * @return The number of accepting sub-automata.
     */
    size_t num_accepting(const AutState &state) const;

    /**
     * Determine the number of trapped sub-automata in the given state.
     *
     * @param state The state.
     * @return The number of trapped sub-automata.
     */
    size_t num_trapped(const AutState &state) const;
};
} // namespace reach_flow::model_checking
