#include "cr_reach_flow/model_checking/predicates/lanelet_independent_predicate.hpp"

using namespace reach_flow::model_checking::predicates;

LaneletIndependentPredicate::LaneletIndependentPredicate(bool negated) : Predicate(negated, false) {}

std::vector<reach_flow::sets::BaseSet>
LaneletIndependentPredicate::restrict_base_set(int step, reach_flow::sets::BaseSet base_set,
                                               const std::shared_ptr<World> &world,
                                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) {
    return Predicate::restrict_base_set(step, std::move(base_set), world, ego_ccs, {});
}

std::vector<reach_flow::sets::BaseSet> LaneletIndependentPredicate::restrict_base_set_positive(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::optional<std::shared_ptr<reach_flow::layers::semantic::regions::Region>> &region) const {
    return restrict_base_set_positive(step, std::move(base_set), world, ego_ccs);
}

std::vector<reach_flow::sets::BaseSet> LaneletIndependentPredicate::restrict_base_set_negative(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::optional<std::shared_ptr<reach_flow::layers::semantic::regions::Region>> &region) const {
    return restrict_base_set_negative(step, std::move(base_set), world, ego_ccs);
}
