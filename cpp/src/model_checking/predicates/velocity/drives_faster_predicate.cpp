#include "cr_reach_flow/model_checking/predicates/velocity/drives_faster_predicate.hpp"

#include <commonroad_cpp/obstacle/obstacle.h>

#include <spdlog/spdlog.h>

using namespace reach_flow::model_checking::predicates::velocity;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

DrivesFasterPredicate::DrivesFasterPredicate(bool negated, size_t obstacle_id)
    : RegionIndependentPredicate(negated), obstacle_id(obstacle_id) {}

std::vector<BaseSet> DrivesFasterPredicate::restrict_base_set_positive(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {

    auto obstacle = world->findObstacle(obstacle_id);
    auto v_opt = get_other_velocity(step, obstacle);
    if (!v_opt.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, assuming the vehicle is far away.", obstacle_id, step);
        return {std::move(base_set)};
    }

    base_set.clamp_v_lon_min(v_opt.value());

    return {std::move(base_set)};
}

std::vector<BaseSet> DrivesFasterPredicate::restrict_base_set_negative(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {

    auto obstacle = world->findObstacle(obstacle_id);
    auto v_opt = get_other_velocity(step, obstacle);
    if (!v_opt.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, assuming the vehicle is far away.", obstacle_id, step);
        return {std::move(base_set)};
    }

    base_set.clamp_v_lon_max(v_opt.value());

    return {std::move(base_set)};
}

std::optional<double> DrivesFasterPredicate::get_other_velocity(int step, const std::shared_ptr<Obstacle> &obstacle) {
    std::shared_ptr<State> obstacle_state;
    try {
        obstacle_state = obstacle->getStateByTimeStep(step);
    } catch (std::logic_error &e) {
        return std::nullopt;
    }

    return obstacle_state->getVelocity();
}
