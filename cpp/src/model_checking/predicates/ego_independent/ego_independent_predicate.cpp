#include "cr_reach_flow/model_checking/predicates/ego_independent/ego_independent_predicate.hpp"

#include <spdlog/spdlog.h>

using namespace reach_flow::model_checking::predicates::ego_independent;

EgoIndependentPredicate::EgoIndependentPredicate(bool negated, std::unique_ptr<CommonRoadPredicate> inner_predicate,
                                                 size_t obstacle_id, std::vector<std::string> additional_params)
    : RegionIndependentPredicate(negated), inner_predicate(std::move(inner_predicate)), obstacle_id(obstacle_id),
      additional_params(std::move(additional_params)) {}

std::vector<reach_flow::sets::BaseSet> EgoIndependentPredicate::restrict_base_set_positive(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {
    auto inner_result = evaluate_inner(step, world);
    if (!inner_result.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, cannot restrict reach node.", obstacle_id, step);
        return {std::move(base_set)};
    } else if (inner_result.value()) {
        return {std::move(base_set)};
    } else {
        return {};
    }
}

std::vector<reach_flow::sets::BaseSet> EgoIndependentPredicate::restrict_base_set_negative(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {
    auto inner_result = evaluate_inner(step, world);
    if (!inner_result.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, cannot restrict reach node.", obstacle_id, step);
        return {std::move(base_set)};
    } else if (!inner_result.value()) {
        return {std::move(base_set)};
    } else {
        return {};
    }
}

std::optional<bool> EgoIndependentPredicate::evaluate_inner(int step, const std::shared_ptr<World> &world) const {
    auto obstacle = world->findObstacle(obstacle_id);
    try {
        return inner_predicate->booleanEvaluation(step, world, obstacle, nullptr, additional_params, false);
    } catch (std::exception &e) {
        spdlog::warn("Evaluation of CommonRoad predicate failed: {}", e.what());
        return std::nullopt;
    }
}
