#pragma once

#include "cr_reach_flow/layers/semantic/regions/regionizer.hpp"
#include "cr_reach_flow/layers/semantic/splitters/semantic_splitter_parameters.hpp"
#include "cr_reach_flow/model_checking/minterm.hpp"
#include "cr_reach_flow/model_checking/predicates/predicate_factory.hpp"

#include <commonroad_cpp/world.h>
#include <geometry/curvilinear_coordinate_system.h>

namespace reach_flow::layers::semantic::splitters {
/**
 * Split base sets according to given minterms.
 */
class MintermBaseSetSplitter {
  private:
    std::shared_ptr<World> world;
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> ego_ccs;

    const reach_flow::layers::semantic::regions::Regionizer regionizer;
    const reach_flow::model_checking::predicates::PredicateFactory predicate_factory;

    struct RegionBaseSet {
        reach_flow::sets::BaseSet base_set;
        std::optional<std::shared_ptr<reach_flow::layers::semantic::regions::Region>> region;
    };

    /**
     * Implementation of split_to_minterms_rec.
     *
     * This is a recursive function that splits the base sets along the given minterms.
     * The goal is to reuse as many splits as possible.
     * First, we select a (not yet finished) literal that we will use for splitting in this step.
     * Then, we partition the minterms into those that depend on the literal and those that do not.
     * To further handle the former, we need to restrict the reachable sets to the chosen literal.
     * The chosen literal is marked as finished for the restricted reachable sets.
     * Thus, when split_to_minterms_rec is called, all sets in base_sets satisfy all literals in
     * finished_literals. We then recursively split the original reachable sets along the minterms that do not depend on
     * the literal, and the restricted reachable sets along the minterms that do depend on the literal. The recursion
     * ends, when there are no more base sets, because restricting them along the literal resulted in an empty set.
     * The recursion also ends, when we considered all literals. In this case, we label the base sets with the
     * target states of the minterms that they satisfy.
     *
     * @param step Current step of the reachability analysis.
     * @param base_sets Base sets to split.
     * @param minterms Minterms to split along (assumed to contain no duplicates).
     * @param finished_literals Literals that we no longer have to consider.
     * @param result List to write the result to.
     */
    void split_to_minterms_rec(
        int step, std::vector<RegionBaseSet> base_sets, const std::vector<model_checking::Minterm> &minterms,
        const model_checking::LiteralSet &finished_literals,
        std::vector<std::pair<model_checking::Minterm, std::vector<reach_flow::sets::BaseSet>>> &result);

    /**
     * Restrict the reachable sets to the given literal.
     *
     * If we clone the reachable sets, we also copy the labels from the original nodes to the clones.
     *
     * @param step Current step of the reachability analysis.
     * @param base_sets The base sets to restrict.
     * @param literal The literal to restrict to.
     * @param clone Whether to clone the reachable sets before restricting.
     * @return The restricted base sets.
     */
    std::vector<RegionBaseSet> restrict_to_literal(int step, std::vector<RegionBaseSet> &base_sets,
                                                   const model_checking::Literal &literal, bool clone);

    /**
     * Partition the minterms into those that contain the literal and those that don't.
     *
     * @param literal The literal to partition the minterms along.
     * @param minterms The minterms to partition.
     * @return A tuple of two minterm lists, the first containing the minterms don't contain the literal,
     *     the second containing the minterms that do.
     */
    static std::pair<std::vector<model_checking::Minterm>, std::vector<model_checking::Minterm>>
    partition_minterms(const model_checking::Literal &literal, const std::vector<model_checking::Minterm> &minterms);

    /**
     * Selects the next literal along which to split the reachable set.
     *
     * We use a greedy approach, so we choose the literal that occurs most often in the minterms.
     *
     * @param minterms The list of minterms to consider.
     * @param ignored_literals These literals will be ignored when choosing the next literal.
     * @return The literal that occurs most often in minterms.
     */
    static std::optional<model_checking::Literal>
    choose_next_literal(const std::vector<model_checking::Minterm> &minterms,
                        const model_checking::LiteralSet &ignored_literals);

  public:
    /**
     * Create a new minterm base set splitter.
     *
     * @param world A world object representing the scenario.
     * @param ego_ccs The curvilinear coordinate system of the ego vehicle.
     */
    MintermBaseSetSplitter(std::shared_ptr<World> world, std::shared_ptr<geometry::CurvilinearCoordinateSystem> ego_ccs,
                           const SemanticSplitterParameters &params);

    /**
     * Split the given reachable sets along the given minterms.
     *
     * @param step Current step of the reachability analysis.
     * @param base_set Base set to split.
     * @param minterms Minterms to split along (assumed to contain no duplicates).
     * @return List of reachable sets for each given minterm.
     *     The union of the reachable sets associated with a minterm overapproximates the original reachable set
     *     restricted to states that satisfy the minterm.
     *     A minterm may be omitted if the corresponding restricted set is empty.
     */
    std::vector<std::pair<model_checking::Minterm, std::vector<reach_flow::sets::BaseSet>>>
    split_to_minterms(int step, const reach_flow::sets::BaseSet &base_set,
                      const std::vector<model_checking::Minterm> &minterms);

    /**
     * Get the lanelet regions used for lanelet related predicates.
     *
     * @return Vector of lanelet regions.
     */
    const std::vector<std::shared_ptr<reach_flow::layers::semantic::regions::Region>> &get_regions() const {
        return regionizer.get_regions();
    }
};
} // namespace reach_flow::layers::semantic::splitters
