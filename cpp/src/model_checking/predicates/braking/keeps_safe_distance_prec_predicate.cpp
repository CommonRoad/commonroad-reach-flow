#include "cr_reach_flow/model_checking/predicates/braking/keeps_safe_distance_prec_predicate.hpp"

#include "commonroad_cpp/obstacle/obstacle.h"

#include <spdlog/spdlog.h>

using namespace reach_flow::model_checking::predicates::braking;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

KeepsSafeDistancePrecPredicate ::KeepsSafeDistancePrecPredicate(bool negated, size_t obstacle_id, double ego_length,
                                                                double ego_reaction_time, double ego_deceleration)
    : RegionIndependentPredicate(negated), obstacle_id(obstacle_id), ego_length(ego_length),
      ego_reaction_time(ego_reaction_time), ego_deceleration(ego_deceleration) {}

std::vector<BaseSet> KeepsSafeDistancePrecPredicate::restrict_base_set_positive(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {

    auto obstacle = world->findObstacle(obstacle_id);
    auto pos_v_opt = get_other_position_and_velocity(step, obstacle, ego_ccs);
    if (!pos_v_opt.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, assuming the vehicle is far away.", obstacle_id, step);
        return {std::move(base_set)};
    }
    auto [other_position, other_velocity] = pos_v_opt.value();

    auto min_ego_velocity = base_set.v_lon_min();
    auto ego_velocity_range = base_set.v_lon_max() - base_set.v_lon_min();
    auto ego_velocity_increment = ego_velocity_range / static_cast<double>(NUM_SUPPORT_POINTS - 1);
    auto a_min_obstacle = obstacle->getAminLong();
    for (int i = 0; i < NUM_SUPPORT_POINTS; i++) {
        auto ego_velocity_support = min_ego_velocity + i * ego_velocity_increment;

        auto safe_position =
            determine_safe_position(ego_velocity_support, other_position, other_velocity, a_min_obstacle);
        auto slope = determine_slope(ego_velocity_support);

        auto [a, b, c] = compute_halfspace_coefficients(ego_velocity_support, slope, safe_position);
        base_set.lon_polygon().intersect_halfspace(a, b, c);
    }
    return {std::move(base_set)};
}

std::vector<BaseSet> KeepsSafeDistancePrecPredicate::restrict_base_set_negative(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {

    auto obstacle = world->findObstacle(obstacle_id);
    auto pos_v_opt = get_other_position_and_velocity(step, obstacle, ego_ccs);
    if (!pos_v_opt.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, assuming the vehicle is far away.", obstacle_id, step);
        return {};
    }
    auto [other_position, other_velocity] = pos_v_opt.value();

    std::vector<BaseSet> restricted_sets;
    restricted_sets.reserve(NUM_SUPPORT_POINTS);
    auto min_ego_velocity = base_set.v_lon_min();
    auto ego_velocity_range = base_set.v_lon_max() - base_set.v_lon_min();
    auto ego_velocity_increment = ego_velocity_range / static_cast<double>(NUM_SUPPORT_POINTS - 1);
    auto a_min_obstacle = obstacle->getAminLong();
    for (int i = 0; i < NUM_SUPPORT_POINTS - 1; i++) {
        auto ego_velocity_support = min_ego_velocity + i * ego_velocity_increment;
        auto next_support = min_ego_velocity + (i + 1) * ego_velocity_increment;

        auto safe_position =
            determine_safe_position(ego_velocity_support, other_position, other_velocity, a_min_obstacle);
        auto next_safe_position = determine_safe_position(next_support, other_position, other_velocity, a_min_obstacle);
        auto secant_slope =
            determine_secant_slope(ego_velocity_support, next_support, safe_position, next_safe_position);

        auto [a, b, c] = compute_halfspace_coefficients(ego_velocity_support, secant_slope, safe_position);
        auto set_copy = base_set;
        // negate the halfspace parameters to get the forbidden region
        set_copy.lon_polygon().intersect_halfspace(-a, -b, -c);
        restricted_sets.emplace_back(std::move(set_copy));
    }
    return restricted_sets;
}

double KeepsSafeDistancePrecPredicate::determine_safe_position(double ego_velocity, double other_position,
                                                               double other_velocity, double other_deceleration) const {
    double safe_dist = (other_velocity * other_velocity) / (-2 * abs(other_deceleration)) -
                       (ego_velocity * ego_velocity) / (-2 * abs(ego_deceleration)) + ego_velocity * ego_reaction_time;

    return other_position - safe_dist - ego_length / 2.0;
}

double KeepsSafeDistancePrecPredicate::determine_slope(double ego_velocity) const {
    double v_prime = ego_velocity / abs(ego_deceleration) + ego_reaction_time;
    // negate the slope of the safe distance function to get the slope of the safe position function (safe distance is
    // negated there)
    return -v_prime;
}

double KeepsSafeDistancePrecPredicate::determine_secant_slope(double lower_support, double upper_support,
                                                              double lower_value, double upper_value) {
    return (upper_value - lower_value) / (upper_support - lower_support);
}

std::optional<std::pair<double, double>> KeepsSafeDistancePrecPredicate::get_other_position_and_velocity(
    int step, const std::shared_ptr<Obstacle> &obstacle,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) {
    std::shared_ptr<State> obstacle_state;
    try {
        obstacle_state = obstacle->getStateByTimeStep(step);
    } catch (std::logic_error &e) {
        return std::nullopt;
    }
    if (!ego_ccs->cartesianPointInProjectionDomain(obstacle_state->getXPosition(), obstacle_state->getYPosition())) {
        return std::nullopt;
    }
    return std::make_pair(obstacle->rearS(step, ego_ccs), obstacle_state->getVelocity());
}

std::tuple<double, double, double>
KeepsSafeDistancePrecPredicate::compute_halfspace_coefficients(double ego_velocity_support, double slope,
                                                               double safe_pos) {
    // position <= slope * velocity + safe_pos - slope * ego_velocity_support;
    // in the form a * position + b * velocity <= c:
    // 1 * position + (-slope) * velocity <= safe_pos - slope * ego_velocity_support
    return {1, -slope, safe_pos - slope * ego_velocity_support};
}
