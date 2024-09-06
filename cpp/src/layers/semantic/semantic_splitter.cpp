#include <utility>

#include "cr_reach_flow/layers/semantic/semantic_splitter.hpp"

using namespace reach_flow::layers::semantic;

using reach_flow::model_checking::StateSet;
using reach_flow::sets::BaseSet;

SemanticSplitterBase::SemanticSplitterBase(std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> automaton,
                                           std::shared_ptr<World> world,
                                           std::shared_ptr<geometry::CurvilinearCoordinateSystem> ego_ccs,
                                           const SemanticSplitterParameters &params)
    : automaton(std::move(automaton)),
      regionizer(world, ego_ccs, params.lanelet_inflation_radius, params.minimum_region_area, params.route_lanelet_ids),
      splitter(std::move(world), std::move(ego_ccs)) {}

std::vector<std::pair<BaseSet, StateSet>> SemanticSplitterBase::split_base_set(int step, BaseSet &base_set,
                                                                               const StateSet &source_states) {
    const auto transitions = automaton->multi_transitions_from(source_states);

    std::vector<model_checking::Minterm> minterms;
    minterms.reserve(transitions.size());
    std::transform(transitions.begin(), transitions.end(), std::back_inserter(minterms),
                   [](const auto &transition) { return transition.first; });

    // split and label the reachable set according to the transitions of the automaton
    auto minterm_to_constrained_sets = splitter.split_to_minterms(step, base_set, minterms);
    std::vector<std::pair<BaseSet, StateSet>> result;
    result.reserve(minterm_to_constrained_sets.size());
    for (auto &[minterm, constrained_sets] : minterm_to_constrained_sets) {
        for (auto &constrained_set : constrained_sets) {
            result.emplace_back(std::move(constrained_set), transitions.at(minterm));
        }
    }

    return deduplicate_base_sets(std::move(result));
}

std::vector<std::pair<BaseSet, StateSet>>
SemanticSplitterBase::deduplicate_base_sets(std::vector<std::pair<BaseSet, StateSet>> base_sets) {
    std::vector<std::pair<BaseSet, StateSet>> unique_base_sets;
    unique_base_sets.reserve(base_sets.size());

    for (auto &[base_set, labels] : base_sets) {
        bool is_duplicate = false;
        for (auto &[other, other_labels] : unique_base_sets) {
            auto equal_lon = base_set.lon_polygon().vertices() == other.lon_polygon().vertices();
            auto equal_lat = base_set.lat_polygon().vertices() == other.lat_polygon().vertices();
            if (equal_lon && equal_lat) {
                std::ranges::move(labels, std::inserter(other_labels, other_labels.begin()));
                is_duplicate = true;
                break;
            }
        }
        if (!is_duplicate) {
            unique_base_sets.emplace_back(std::move(base_set), std::move(labels));
        }
    }
    return unique_base_sets;
}
