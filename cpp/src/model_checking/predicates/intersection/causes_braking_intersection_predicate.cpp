#include "cr_reach_flow/model_checking/predicates/intersection/causes_braking_intersection_predicate.hpp"

#include "commonroad_cpp/obstacle/obstacle.h"

#include <spdlog/spdlog.h>

using namespace reach_flow::model_checking::predicates::intersection;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

CausesBrakingIntersectionPredicate::CausesBrakingIntersectionPredicate(bool negated, size_t obstacle_id,
                                                                       double ego_length, double distance_threshold,
                                                                       double acceleration_threshold)
    : RegionIndependentPredicate(negated), obstacle_id(obstacle_id), ego_length(ego_length),
      distance_threshold(distance_threshold), acceleration_threshold(acceleration_threshold) {
    if (distance_threshold < 0) {
        spdlog::warn("Threshold for distance is negative, cannot restrict reach node.");
    }
    if (acceleration_threshold >= 0) {
        spdlog::warn("Threshold for acceleration should be negative!");
    }
}

// returns the region where ego would possibly have caused other to brake
std::vector<BaseSet> CausesBrakingIntersectionPredicate::restrict_base_set_positive(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {
    auto other = world->findObstacle(obstacle_id);

    auto other_acceleration = get_obstacle_acceleration(step, other);
    if (!other_acceleration.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, cannot restrict reach node.", obstacle_id, step);
        return {std::move(base_set)};
    }
    if (other_acceleration > acceleration_threshold) {
        // other is not braking -- ego is not causing braking
        return {};
    }

    auto other_front = get_obstacle_front(step, world, ego_ccs, other);
    if (!other_front.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, cannot restrict reach node.", obstacle_id, step);
        return {std::move(base_set)};
    }

    base_set.clamp_p_lon_max(distance_threshold + other_front.value() + ego_length / 2.0);

    return {std::move(base_set)};
}

// returns the region where ego would not have caused other to brake
std::vector<BaseSet> CausesBrakingIntersectionPredicate::restrict_base_set_negative(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {
    auto other = world->findObstacle(obstacle_id);

    auto obstacle_acceleration = get_obstacle_acceleration(step, other);
    if (!obstacle_acceleration.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, cannot restrict reach node.", obstacle_id, step);
        return {std::move(base_set)};
    }
    if (obstacle_acceleration > acceleration_threshold) {
        // other is not braking -- ego is not causing braking
        return {std::move(base_set)};
    }

    auto other_front = get_obstacle_front(step, world, ego_ccs, other);
    if (!other_front.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, cannot restrict reach node.", obstacle_id, step);
        return {std::move(base_set)};
    }

    base_set.clamp_p_lon_min(distance_threshold + other_front.value() + ego_length / 2.0);

    return {std::move(base_set)};
}

std::optional<double>
CausesBrakingIntersectionPredicate::get_obstacle_acceleration(int step,
                                                              const std::shared_ptr<Obstacle> &obstacle) const {
    std::shared_ptr<State> obstacle_state;
    try {
        obstacle_state = obstacle->getStateByTimeStep(step);
    } catch (std::logic_error &e) {
        return std::nullopt;
    }
    double acceleration;
    try {
        acceleration = obstacle_state->getAcceleration();
    } catch (std::runtime_error &e) {
        return std::nullopt;
    }
    return acceleration;
}

std::optional<double> CausesBrakingIntersectionPredicate::get_obstacle_front(
    int step, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<Obstacle> &obstacle) const {
    std::shared_ptr<State> obstacle_state;
    try {
        obstacle_state = obstacle->getStateByTimeStep(step);
    } catch (std::logic_error &e) {
        return std::nullopt;
    }
    if (!ego_ccs->cartesianPointInProjectionDomain(obstacle_state->getXPosition(), obstacle_state->getYPosition())) {
        return std::nullopt;
    }

    return obstacle->frontS(step, ego_ccs);
}
