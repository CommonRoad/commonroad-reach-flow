#include "cr_reach_flow/model_checking/predicates/ego_independent/ego_independent_predicate.hpp"

using namespace reach_flow::model_checking::predicates::ego_independent;

EgoIndependentPredicate::EgoIndependentPredicate(bool negated, std::unique_ptr<CommonRoadPredicate> inner_predicate,
                                                 size_t obstacle_id, std::vector<std::string> additional_params)
    : RegionIndependentPredicate(negated), inner_predicate(std::move(inner_predicate)), obstacle_id(obstacle_id),
      additional_params(std::move(additional_params)) {}

std::vector<reach_flow::sets::BaseSet> EgoIndependentPredicate::restrict_base_set_positive(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {
    if (evaluate_inner(step, world)) {
        return {std::move(base_set)};
    } else {
        return {};
    }
}

std::vector<reach_flow::sets::BaseSet> EgoIndependentPredicate::restrict_base_set_negative(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {
    if (!evaluate_inner(step, world)) {
        return {std::move(base_set)};
    } else {
        return {};
    }
}

bool EgoIndependentPredicate::evaluate_inner(int step, const std::shared_ptr<World> &world) const {
    auto obstacle = world->findObstacle(obstacle_id);
    return inner_predicate->booleanEvaluation(static_cast<size_t>(step), world, obstacle, nullptr, additional_params);
}
