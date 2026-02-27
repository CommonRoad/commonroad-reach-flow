#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/model_checking/spot_helper.hpp"

#include <spot/misc/optionmap.hh>
#include <spot/tl/ltlf.hh>
#include <spot/twa/formula2bdd.hh>
#include <spot/twaalgos/product.hh>
#include <spot/twaalgos/remprop.hh>

#include <ranges>
#include <utility>

using namespace reach_flow::model_checking;

using reach_flow::model_checking::AutState;

FiniteAutomaton::FiniteAutomaton(const std::vector<std::string> &ltlf_formulas, bool complete, int mode)
    : bdict(spot::make_bdd_dict()), complete(complete) {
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
    auto post{get_postprocessor()};

    switch (mode) {
    case 1: {
        auto true_automaton = trans.run(spot::formula::tt());
        auto product_automaton =
            std::accumulate(spot_formulas.begin(), spot_formulas.end(), true_automaton,
                            [&trans](const spot::twa_graph_ptr &acc, const spot::formula &formula) {
                                return spot::product(acc, trans.run(formula));
                            });
        spot_automata = {post.run(spot::to_finite(product_automaton))};
        break;
    }
    case 2: {
        auto conjunction = spot::formula::And(std::move(spot_formulas));
        spot_automata = {post.run(spot::to_finite(trans.run(conjunction)))};
        break;
    }
    case 3: {
        spot_automata.reserve(spot_formulas.size());
        for (const auto &formula : spot_formulas) {
            spot_automata.emplace_back(post.run(spot::to_finite(trans.run(formula))));
        }
        break;
    }
    default:
        throw std::runtime_error("Invalid mode for combining LTLf formulas.");
    }

    if (this->complete) {
        trap_states.reserve(spot_automata.size());
        for (const auto &automaton : spot_automata) {
            trap_states.emplace_back(trapped_states(automaton));
        }
    } else {
        // Fill with empty sets
        // Since we do not use complete automata, all trap states are removed during post-processing
        trap_states.resize(spot_automata.size());
    }
}

AutState FiniteAutomaton::initial_state() const {
    auto init_states =
        spot_automata | std::views::transform([](const auto &automaton) { return automaton->get_init_state_number(); });
    return {init_states.begin(), init_states.end()};
}

void FiniteAutomaton::compute_edge_product(const std::vector<std::unordered_map<SpotState, bdd>> &out_edges,
                                           AutState &partial_product_state, AutStateMap<bdd> &map_state_to_conditions,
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

const std::vector<std::pair<Minterm, AutState>> &FiniteAutomaton::transitions_from(const AutStateSet &states) {
    if (!transitions_cache.contains(states)) {
        AutStateMap<bdd> map_state_to_conditions{};
        for (const auto &state : states) {
            std::vector<std::unordered_map<SpotState, bdd>> out_edges;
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

            AutState product_state{};
            compute_edge_product(out_edges, product_state, map_state_to_conditions);
        }

        std::vector<std::pair<Minterm, AutState>> result{};
        for (auto &[dst_state, condition] : map_state_to_conditions) {
            auto minterms_to_dst = edge_condition_to_minterms(std::move(condition));
            for (auto &minterm : minterms_to_dst) {
                result.emplace_back(std::move(minterm), dst_state);
            }
        }

        transitions_cache.emplace(states, result);
    }
    return transitions_cache.at(states);
}

const MintermMap<AutStateSet> &FiniteAutomaton::multi_transitions_from(const AutStateSet &states) {
    if (!multi_transitions_cache.contains(states)) {
        MintermMap<AutStateSet> minterm_to_dst_states{};
        for (const auto &[minterm, dst_state] : transitions_from(states)) {
            minterm_to_dst_states[minterm].emplace(dst_state);
        }
        multi_transitions_cache.emplace(states, minterm_to_dst_states);
    }
    return multi_transitions_cache.at(states);
}

bool FiniteAutomaton::is_accepting_state(const AutState &state) const {
    for (size_t i = 0; i < spot_automata.size(); ++i) {
        if (!spot_automata[i]->state_is_accepting(state[i])) {
            return false;
        }
    }
    return true;
}

size_t FiniteAutomaton::num_accepting(const AutState &state) const {
    size_t accepting = 0;
    for (size_t i = 0; i < spot_automata.size(); ++i) {
        if (spot_automata[i]->state_is_accepting(state[i])) {
            ++accepting;
        }
    }
    return accepting;
}

size_t FiniteAutomaton::num_trapped(const AutState &state) const {
    size_t trapped = 0;
    for (size_t i = 0; i < spot_automata.size(); ++i) {
        if (trap_states[i].contains(state[i])) {
            ++trapped;
        }
    }
    return trapped;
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

spot::postprocessor FiniteAutomaton::get_postprocessor() const {
    spot::option_map options{};
    // disable simulation based reductions to speed up translation
    // see https://spot.lre.epita.fr/man/spot-x.7.html
    options.set("simul", 0);
    spot::postprocessor post{&options};
    post.set_type(spot::postprocessor::Buchi);
    auto pref = spot::postprocessor::SBAcc | spot::postprocessor::Small;
    if (this->complete) {
        pref |= spot::postprocessor::Complete;
    }
    post.set_pref(pref);
    return post;
}

std::unordered_set<SpotState> FiniteAutomaton::trapped_states(const spot::twa_graph_ptr &automaton) {
    std::unordered_set<SpotState> trapped{};
    trapped.reserve(automaton->num_states());

    // Initialize with all states but the accepting states
    for (SpotState state = 0; state < automaton->num_states(); ++state) {
        if (!automaton->state_is_accepting(state)) {
            trapped.insert(state);
        }
    }

    // Determine all states that can reach a non-trapped state
    // automaton->num_states() - 1 iterations are sufficient,
    // since this is the length of the longest simple path in the graph
    for (size_t i = 0; i < automaton->num_states() - 1; ++i) {
        auto new_non_trapped = false;
        for (SpotState state = 0; state < automaton->num_states(); ++state) {
            if (!trapped.contains(state)) {
                continue;
            }
            for (const auto &trans : automaton->out(state)) {
                if (!trapped.contains(trans.dst)) {
                    trapped.erase(state);
                    new_non_trapped = true;
                    break;
                }
            }
        }
        if (!new_non_trapped) {
            break;
        }
    }

    return trapped;
}
