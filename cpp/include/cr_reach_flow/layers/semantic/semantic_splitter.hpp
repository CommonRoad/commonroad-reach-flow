#pragma once

#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/layers/semantic/regions/regionizer.hpp"
#include "cr_reach_flow/layers/semantic/semantic_splittable.hpp"
#include "cr_reach_flow/layers/semantic/splitters/minterm_base_set_splitter.hpp"
#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <commonroad_cpp/world.h>
#include <geometry/curvilinear_coordinate_system.h>

#include <ranges>
#include <vector>

namespace reach_flow::layers::semantic {

struct SemanticSplitterParameters {
    double minimum_region_area{0.01};
    double lanelet_inflation_radius{0.8};
    std::unordered_set<size_t> route_lanelet_ids;
};

class SemanticSplitterBase {
  protected:
    std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> automaton;
    reach_flow::layers::semantic::regions::Regionizer regionizer;

  private:
    reach_flow::layers::semantic::splitters::MintermBaseSetSplitter splitter;

    /**
     * Deduplicate base sets and merge annotations of duplicates.
     *
     * @param base_sets Vector of base sets + annotations with possible duplicates.
     * @return Vector of unique base sets + annotations.
     */
    static std::vector<std::pair<reach_flow::sets::BaseSet, reach_flow::model_checking::StateSet>>
    deduplicate_base_sets(
        std::vector<std::pair<reach_flow::sets::BaseSet, reach_flow::model_checking::StateSet>> base_sets);

  public:
    /**
     * Create a semantic splitter with the given automaton, world, and curvilinear coordinate system.
     *
     * @param automaton The specification automaton.
     * @param world A world object representing the scenario.
     * @param ego_ccs The curvilinear coordinate system of the ego vehicle.
     * @param params Numeric parameters for the semantic splitter.
     */
    SemanticSplitterBase(std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> automaton,
                         std::shared_ptr<World> world, std::shared_ptr<geometry::CurvilinearCoordinateSystem> ego_ccs,
                         const SemanticSplitterParameters &params = SemanticSplitterParameters{});

    /**
     * Split the given base set along the transitions of the automaton states of its propagation source.
     * For this, consider the outgoing transitions of all automaton states in the labels of the propagation source.
     * We then split and cut the base set along the conditions of these transitions.
     *
     * @param step The current time step.
     * @param base_set The base set to split.
     * @param source_states The source states of the automaton for the given base set.
     * @return Vector of base sets so that each is a subset of the given base set, and satisfies the condition
     * of at least one transition (up to overapproximation).
     * Each base set is annotated with the target states of the used transition.
     */
    std::vector<std::pair<reach_flow::sets::BaseSet, reach_flow::model_checking::StateSet>>
    split_base_set(int step, reach_flow::sets::BaseSet &base_set,
                   const reach_flow::model_checking::StateSet &source_states);
};

template <SemanticSplittable T> class SemanticSplitter : public Layer<T>, private SemanticSplitterBase {
  public:
    /**
     * Create a semantic splitter with the given automaton, world, and curvilinear coordinate system.
     *
     * @param automaton The specification automaton.
     * @param world A world object representing the scenario.
     * @param ego_ccs The curvilinear coordinate system of the ego vehicle.
     * @param params Numeric parameters for the semantic splitter.
     */
    SemanticSplitter(std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> automaton,
                     std::shared_ptr<World> world, std::shared_ptr<geometry::CurvilinearCoordinateSystem> ego_ccs,
                     const SemanticSplitterParameters &params = SemanticSplitterParameters{});

    /**
     * Split and restrict the given node so that the finite automaton stored in this layer can take a transition.
     *
     * @param time_step The current time step.
     * @param node The node to split.
     * @param initialize If true, the node is annotated with the initial state of the automaton before processing.
     * @return Vector containing the split nodes.
     */
    std::vector<T> process(int time_step, T &node, bool initialize = false) override;

    /**
     * Get the lanelet regions used for lanelet related predicates.
     *
     * @return Vector of lanelet regions.
     */
    const std::vector<reach_flow::layers::semantic::regions::Region> &get_lanelet_regions() const {
        return regionizer.get_regions();
    }
};

template <SemanticSplittable T>
SemanticSplitter<T>::SemanticSplitter(std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> automaton,
                                      std::shared_ptr<World> world,
                                      std::shared_ptr<geometry::CurvilinearCoordinateSystem> ego_ccs,
                                      const SemanticSplitterParameters &params)
    : SemanticSplitterBase(automaton, world, ego_ccs, params) {}

template <SemanticSplittable T> std::vector<T> SemanticSplitter<T>::process(int time_step, T &node, bool initialize) {
    auto &set = node.get_set();
    if (initialize) {
        node.set_current_automaton_states({automaton->initial_state()});
    }
    std::vector<std::pair<reach_flow::sets::BaseSet, reach_flow::model_checking::StateSet>> split_sets =
        split_base_set(time_step, set, node.get_current_automaton_states());
    auto new_nodes = split_sets | std::views::transform([&node](auto &pair) {
                         return node.transition_to(std::move(pair.first), std::move(pair.second));
                     });
    return {new_nodes.begin(), new_nodes.end()};
}

} // namespace reach_flow::layers::semantic
