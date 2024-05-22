#include "cr_reach_flow/layers/semantic/predicates/predicate.hpp"

using namespace reach_flow::layers::semantic::predicates;

Predicate::Predicate(bool negated) : negated(negated) {}

std::vector<reach_flow::sets::BaseSet>
Predicate::restrict_reach_node(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) {
    auto restricted_sets = negated ? _restrict_reach_node_forbidden(step, std::move(base_set), world, ego_ccs)
                                   : _restrict_reach_node_mandatory(step, std::move(base_set), world, ego_ccs);

    std::erase_if(restricted_sets, [](const reach_flow::sets::BaseSet &set) { return set.empty(); });

    return restricted_sets;
}
