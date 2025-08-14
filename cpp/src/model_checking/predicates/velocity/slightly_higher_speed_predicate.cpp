#include "cr_reach_flow/model_checking/predicates/velocity/slightly_higher_speed_predicate.hpp"

#include <commonroad_cpp/obstacle/obstacle.h>

#include <spdlog/spdlog.h>

using namespace reach_flow::model_checking::predicates::velocity;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

SlightlyHigherSpeedPredicate::SlightlyHigherSpeedPredicate(bool negated, size_t obstacle_id, double v_so)
    : RegionIndependentPredicate(negated), obstacle_id(obstacle_id), v_so(v_so) {}

std::vector<BaseSet> SlightlyHigherSpeedPredicate::restrict_base_set_positive(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {

    auto obstacle = world->findObstacle(obstacle_id);
    auto v_opt = get_other_velocity(step, obstacle, ego_ccs);
    if (!v_opt.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, assuming the vehicle is far away.", obstacle_id, step);
        return {std::move(base_set)};
    }

    base_set.clamp_v_lon_min(v_opt.value());
    auto max = v_opt.value() + v_so;
    base_set.clamp_v_lon_max(max);

    return {std::move(base_set)};
}

std::vector<BaseSet> SlightlyHigherSpeedPredicate::restrict_base_set_negative(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {

    auto obstacle = world->findObstacle(obstacle_id);
    auto v_opt = get_other_velocity(step, obstacle, ego_ccs);
    if (!v_opt.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, assuming the vehicle is far away.", obstacle_id, step);
        return {std::move(base_set)};
    }

    auto base_set_faster = base_set;

    base_set.clamp_v_lon_max(v_opt.value());
    base_set_faster.clamp_v_lon_min(v_opt.value() + v_so);

    return {std::move(base_set), std::move(base_set_faster)};
}

std::optional<double> SlightlyHigherSpeedPredicate::get_other_velocity(
    int step, const std::shared_ptr<Obstacle> &obstacle,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) {
    std::shared_ptr<State> obstacle_state;
    try {
        obstacle_state = obstacle->getStateByTimeStep(step);
    } catch (std::logic_error &e) {
        return std::nullopt;
    }

    return obstacle_state->getVelocity();
}
