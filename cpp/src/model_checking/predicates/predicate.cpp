#include "cr_reach_flow/model_checking/predicates/predicate.hpp"

using namespace reach_flow::model_checking::predicates;

Predicate::Predicate(bool negated, bool needs_lanelets) : negated(negated), needs_lanelets(needs_lanelets) {}

std::vector<reach_flow::sets::BaseSet>
Predicate::restrict_base_set(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                             const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
                             const std::set<size_t> &lanelet_ids) {
    auto restricted_sets = negated ? restrict_base_set_negative(step, std::move(base_set), world, ego_ccs, lanelet_ids)
                                   : restrict_base_set_positive(step, std::move(base_set), world, ego_ccs, lanelet_ids);

    std::erase_if(restricted_sets, [](const reach_flow::sets::BaseSet &set) { return set.empty(); });

    return restricted_sets;
}
