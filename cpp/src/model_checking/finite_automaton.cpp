#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/model_checking/spot_helper.hpp"

#include <spot/misc/optionmap.hh>
#include <spot/twa/formula2bdd.hh>
#include <spot/twaalgos/product.hh>

#include <ranges>
#include <set>
#include <stack>
#include <utility>

using namespace reach_flow::model_checking;

using reach_flow::model_checking::State;

FiniteAutomaton::FiniteAutomaton(const std::vector<std::string> &ltlf_formulas, int mode)
    : bdict(spot::make_bdd_dict()) {
    if (mode == 0) {
        // We always use the on-the-fly product automaton for now
        mode = 3;
    }

    std::vector<spot::formula> spot_formulas;
    spot_formulas.reserve(ltlf_formulas.size());
    std::transform(ltlf_formulas.begin(), ltlf_formulas.end(), std::back_inserter(spot_formulas),
                   [](const std::string &formula) {
                       spot::parsed_formula parsed_formula = spot::parse_infix_psl(formula);
                       if (parsed_formula.format_errors(std::cerr)) {
                           throw std::runtime_error("Error while parsing LTLf formula.");
                       }
                       return spot::from_ltlf(parsed_formula.f);
                   });

    auto trans{get_translator()};

    switch (mode) {
    case 1: {
        auto true_automaton = trans.run(spot::formula::tt());
        auto product_automaton =
            std::accumulate(spot_formulas.begin(), spot_formulas.end(), true_automaton,
                            [&trans](const spot::twa_graph_ptr &acc, const spot::formula &formula) {
                                return spot::product(acc, trans.run(formula));
                            });
        spot_automata = {spot::to_finite(product_automaton)};
        break;
    }
    case 2: {
        auto conjunction = spot::formula::And(std::move(spot_formulas));
        spot_automata = {spot::to_finite(trans.run(conjunction))};
        break;
    }
    case 3: {
        spot_automata.reserve(spot_formulas.size());
        for (const auto &formula : spot_formulas) {
            auto automaton = trans.run(formula);
            spot_automata.emplace_back(spot::to_finite(automaton));
        }
        break;
    }
    default:
        throw std::runtime_error("Invalid mode for combining LTLf formulas.");
    }
}

State FiniteAutomaton::initial_state() const {
    auto init_states =
        spot_automata | std::views::transform([](const auto &automaton) { return automaton->get_init_state_number(); });
    return {init_states.begin(), init_states.end()};
}

void FiniteAutomaton::compute_edge_product(const std::vector<std::unordered_map<unsigned int, bdd>> &out_edges,
                                           State &partial_product_state, StateMap<bdd> &map_state_to_conditions,
                                           bdd cond) {
    // BASE CASE: an edge from each automaton has been chosen
    if (partial_product_state.size() == out_edges.size()) {
        if (map_state_to_conditions.contains(partial_product_state)) {
            auto &existing_cond = map_state_to_conditions.at(partial_product_state);
            existing_cond = bdd_or(existing_cond, cond);
        } else {
            map_state_to_conditions.emplace(partial_product_state, std::move(cond));
        }
        return;
    }

    // RECURSIVE CASE: iterate over all edges of the next automaton
    const auto &out_edges_current = out_edges[partial_product_state.size()];
    for (const auto &[single_aut_state, _] : out_edges_current) {
        auto new_cond = bdd_and(cond, out_edges_current.at(single_aut_state));
        // It does not make sense to continue if the condition is false anyway
        if ((new_cond != bddfalse) != 0) {
            partial_product_state.emplace_back(single_aut_state);
            compute_edge_product(out_edges, partial_product_state, map_state_to_conditions, new_cond);
            partial_product_state.pop_back();
        }
    }
}

std::vector<std::pair<Minterm, State>> FiniteAutomaton::transitions_from(const StateSet &states) {
    StateMap<bdd> map_state_to_conditions{};
    for (const auto &state : states) {
        std::vector<std::unordered_map<unsigned int, bdd>> out_edges;
        out_edges.resize(spot_automata.size());
        for (size_t i = 0; i < spot_automata.size(); ++i) {
            for (auto &edge : spot_automata[i]->out(state[i])) {
                auto &map = out_edges[i];
                if (map.contains(edge.dst)) {
                    map.at(edge.dst) = bdd_or(map.at(edge.dst), edge.cond);
                } else {
                    map.emplace(edge.dst, edge.cond);
                }
            }
        }

        State product_state{};
        compute_edge_product(out_edges, product_state, map_state_to_conditions);
    }

    std::vector<std::pair<Minterm, State>> result{};
    for (auto &[dst_state, condition] : map_state_to_conditions) {
        auto minterms_to_dst = edge_condition_to_minterms(std::move(condition));
        for (auto &minterm : minterms_to_dst) {
            result.emplace_back(std::move(minterm), dst_state);
        }
    }
    return result;
}

MintermMap<StateSet> FiniteAutomaton::multi_transitions_from(const StateSet &states) {
    if (multi_transitions_cache.contains(states)) {
        return multi_transitions_cache.at(states);
    }

    MintermMap<StateSet> minterm_to_dst_states{};
    for (const auto &[minterm, dst_state] : transitions_from(states)) {
        minterm_to_dst_states[minterm].emplace(dst_state);
    }
    multi_transitions_cache.emplace(states, minterm_to_dst_states);
    return minterm_to_dst_states;
}

bool FiniteAutomaton::is_accepting_state(State state) const {
    for (size_t i = 0; i < spot_automata.size(); ++i) {
        if (!spot_automata[i]->state_is_accepting(state[i])) {
            return false;
        }
    }
    return true;
}

std::vector<Minterm> FiniteAutomaton::edge_condition_to_minterms(bdd cond) const {
    // will be in DNF --> bbd_to_formula computes an irredundant sum of products
    // https://spot.lre.epita.fr/doxygen/namespacespot.html#aba9b9efe994006c29a6d77da94897df8
    auto formula_dnf = spot::bdd_to_formula(std::move(cond), bdict);
    return spot_helper::extract_minterms_from_dnf(formula_dnf);
}

spot::translator FiniteAutomaton::get_translator() const {
    spot::option_map options{};
    // disable simulation based reductions to speed up translation
    // see https://spot.lre.epita.fr/man/spot-x.7.html
    options.set("simul", 0);
    spot::translator trans{bdict, &options};
    trans.set_type(spot::postprocessor::Buchi);
    trans.set_pref(spot::postprocessor::SBAcc | spot::postprocessor::Small | spot::postprocessor::Complete);
    return trans;
}

bool FiniteAutomaton::is_trap_state(const State &state) const {
    // Ensure state and automata sizes match
    if (state.size() != spot_automata.size()) {
        std::cerr << "Error: State size (" << state.size() << ") does not match the number of automata ("
                  << spot_automata.size() << ").\n";
        throw std::runtime_error("State size mismatch.");
    }

    std::set<State> visited_states; // Set to track visited states
    std::stack<State> stack;        // Stack for DFS traversal
    stack.push(state);

    std::cout << "Starting trap state detection...\n";

    while (!stack.empty()) {
        State current = stack.top();
        stack.pop();

        // Check if the current state is accepting
        if (is_accepting_state(current)) {
            std::cout << "Accepting state found: not a trap state.\n";
            return false;
        }

        // Mark the current state as visited
        visited_states.insert(current);
        std::cout << "current.size() = " << current.size() << std::endl;

        // Explore outgoing transitions for each automaton
        for (size_t i = 0; i < spot_automata.size(); ++i) {
            std::cout << i << std::endl;
            auto automaton = spot_automata[i];

            // Ensure automaton is valid
            if (!automaton) {
                std::cerr << "Error: Automaton at index " << i << " is null.\n";
                throw std::runtime_error("Null automaton encountered.");
            }

            // Ensure the state index is valid
            if (current[i] >= automaton->num_states()) {
                std::cerr << "Error: State index " << current[i] << " out of bounds for automaton with "
                          << automaton->num_states() << " states.\n";
                throw std::runtime_error("State index out of bounds.");
                // continue;
            }

            // Traverse outgoing edges
            for (const auto &edge : automaton->out(current[i])) {
                if (edge.dst >= automaton->num_states()) {
                    std::cerr << "Invalid transition to state " << edge.dst << " in automaton with "
                              << automaton->num_states() << " states.\n";
                    continue; // Skip invalid transitions
                }
                State next_state = current;
                next_state[i] = edge.dst;

                // Push unvisited states onto the stack
                if (visited_states.find(next_state) == visited_states.end()) {
                    std::cout << "Transition from state " << current[i] << " to " << edge.dst << "\n";
                    stack.push(next_state);
                }
            }
        }
    }

    // If no accepting state is reachable, it is a trap state
    std::cout << "No accepting state found: this is a trap state.\n";
    return true;
}

// bool FiniteAutomaton::is_trap_state(const State &state) const {
//     if (state.size() == spot_automata.size()) {
//         std::set<State> visited_states;
//         std::stack<State> stack;
//         stack.push(state);
//         std::cout << "in trap state function" << std::endl;

//         while (!stack.empty()) {
//             State current = stack.top();
//             stack.pop();

//             // If this state is accepting, it is not a trap state
//             if (is_accepting_state(current)) {
//                 return false;
//             }

//             visited_states.insert(current);

//             // Explore all outgoing transitions
//             for (size_t i = 0; i < spot_automata.size(); ++i) {
//                 auto automaton = spot_automata[i];
//                 if (automaton){
//                     if ((automaton->num_states() > 0) && (i < current.size()) && (current[i] <
//                     automaton->num_states())) {
//                         for (const auto &edge : automaton->out(current[i])) {
//                             std::cout << "Transition from " << current[i] << " to " << edge.dst << std::endl;

//                             State next_state = current;
//                             next_state[i] = edge.dst;

//                             // Push the next state onto the stack if it hasn't been visited
//                             if (visited_states.find(next_state) == visited_states.end()) {
//                                 stack.push(next_state);
//                             }
//                         }
//                     }
//                 }
//             }
//         }
//     }
//     // If no accepting state is reachable, the state is a trap
//     return true;
// }
