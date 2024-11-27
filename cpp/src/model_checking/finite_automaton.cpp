#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/model_checking/spot_helper.hpp"

#include <spot/misc/optionmap.hh>
#include <spot/twa/formula2bdd.hh>
#include <spot/twaalgos/product.hh>

#include <ranges>
#include <unordered_set>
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
    trans.set_pref(spot::postprocessor::SBAcc | spot::postprocessor::Small);
    return trans;
}

int FiniteAutomaton::count_trap_states() const {
    int trap_state_count = 0;

    // Iterate over states by their indices
    for (size_t state_index = 0; state_index < spot_automaton->num_states(); ++state_index) {
        bool is_trap = true;

        // Check outgoing transitions for this state index
        for (const auto &edge : spot_automaton->out(state_index)) {
            is_trap = false; // If there are outgoing transitions, it is not a trap
            break;
        }

        // Increment the count if it is a trap state
        if (is_trap) {
            ++trap_state_count;
        }
    }

    return trap_state_count;
}
