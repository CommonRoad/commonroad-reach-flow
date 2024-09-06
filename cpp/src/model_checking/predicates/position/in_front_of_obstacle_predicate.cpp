#include "cr_reach_flow/model_checking/predicates/position/in_front_of_obstacle_predicate.hpp"

#include "commonroad_cpp/obstacle/obstacle.h"

#include <spdlog/spdlog.h>

using namespace reach_flow::model_checking::predicates::position;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

InFrontOfObstaclePredicate::InFrontOfObstaclePredicate(bool negated, size_t obstacle_id, double ego_length)
    : LaneletIndependentPredicate(negated), obstacle_id(obstacle_id), ego_length(ego_length) {}

std::vector<BaseSet> InFrontOfObstaclePredicate::restrict_base_set_positive(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {
    auto obstacle_front = get_obstacle_front(step, world, ego_ccs);
    if (!obstacle_front.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, cannot restrict reach node.", obstacle_id, step);
        return {std::move(base_set)};
    }

    base_set.clamp_p_lon_min(obstacle_front.value());

    return {std::move(base_set)};
}

std::vector<BaseSet> InFrontOfObstaclePredicate::restrict_base_set_negative(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {
    auto obstacle_front = get_obstacle_front(step, world, ego_ccs);
    if (!obstacle_front.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, cannot restrict reach node.", obstacle_id, step);
        return {std::move(base_set)};
    }

    base_set.clamp_p_lon_max(obstacle_front.value());

    return {std::move(base_set)};
}

std::optional<double> InFrontOfObstaclePredicate::get_obstacle_front(
    int step, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {
    auto obstacle = world->findObstacle(obstacle_id);
    std::shared_ptr<State> obstacle_state;
    try {
        obstacle_state = obstacle->getStateByTimeStep(step);
    } catch (std::logic_error &e) {
        return std::nullopt;
    }
    if (!ego_ccs->cartesianPointInProjectionDomain(obstacle_state->getXPosition(), obstacle_state->getYPosition())) {
        return std::nullopt;
    }

    // inflate by half the length of the ego vehicle, as we use the center for reference
    return obstacle->frontS(step, ego_ccs) + ego_length / 2.0;
}
