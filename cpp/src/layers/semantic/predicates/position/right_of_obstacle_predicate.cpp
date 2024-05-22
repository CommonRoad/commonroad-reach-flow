#include "cr_reach_flow/layers/semantic/predicates/position/right_of_obstacle_predicate.hpp"

#include <commonroad_cpp/obstacle/obstacle.h>

#include <spdlog/spdlog.h>

using namespace reach_flow::layers::semantic::predicates::position;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

RightOfObstaclePredicate::RightOfObstaclePredicate(bool negated, size_t obstacle_id, double ego_width)
    : Predicate(negated), obstacle_id(obstacle_id), ego_width(ego_width) {}

std::vector<BaseSet> RightOfObstaclePredicate::_restrict_reach_node_mandatory(
    int step, BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<CurvilinearCoordinateSystem> &ego_ccs) const {
    auto obstacle_right = _get_obstacle_right(step, world, ego_ccs);
    if (!obstacle_right.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, cannot restrict reach node.", obstacle_id, step);
        return {std::move(base_set)};
    }

    base_set.clamp_p_lat_max(obstacle_right.value());

    return {std::move(base_set)};
}

std::vector<BaseSet> RightOfObstaclePredicate::_restrict_reach_node_forbidden(
    int step, BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<CurvilinearCoordinateSystem> &ego_ccs) const {
    auto obstacle_right = _get_obstacle_right(step, world, ego_ccs);
    if (!obstacle_right.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, cannot restrict reach node.", obstacle_id, step);
        return {std::move(base_set)};
    }

    base_set.clamp_p_lat_min(obstacle_right.value());

    return {std::move(base_set)};
}

std::optional<double>
RightOfObstaclePredicate::_get_obstacle_right(int step, const std::shared_ptr<World> &world,
                                              const std::shared_ptr<CurvilinearCoordinateSystem> &ego_ccs) const {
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
    return obstacle->rightD(step, ego_ccs) - ego_width / 2.0;
}
