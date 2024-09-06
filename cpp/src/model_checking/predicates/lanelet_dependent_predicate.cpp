#include "cr_reach_flow/model_checking/predicates/lanelet_dependent_predicate.hpp"

using namespace reach_flow::model_checking::predicates;

LaneletDependentPredicate::LaneletDependentPredicate(bool negated) : Predicate(negated, true) {}

std::vector<reach_flow::sets::BaseSet> LaneletDependentPredicate::restrict_base_set(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) {
    return Predicate::restrict_base_set(step, std::move(base_set), world, ego_ccs, region);
}

std::vector<reach_flow::sets::BaseSet> LaneletDependentPredicate::restrict_base_set_positive(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::optional<std::shared_ptr<reach_flow::layers::semantic::regions::Region>> &region) const {
    if (!region.has_value()) {
        throw std::runtime_error("Predicate needs region, but it was not provided.");
    } else {
        return restrict_base_set_positive(step, std::move(base_set), world, ego_ccs, region.value());
    }
}

std::vector<reach_flow::sets::BaseSet> LaneletDependentPredicate::restrict_base_set_negative(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::optional<std::shared_ptr<reach_flow::layers::semantic::regions::Region>> &region) const {
    if (!region.has_value()) {
        throw std::runtime_error("Predicate needs region, but it was not provided.");
    } else {
        return restrict_base_set_negative(step, std::move(base_set), world, ego_ccs, region.value());
    }
}
