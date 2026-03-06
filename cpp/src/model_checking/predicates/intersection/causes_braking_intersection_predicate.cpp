#include "cr_reach_flow/model_checking/predicates/intersection/causes_braking_intersection_predicate.hpp"

#include "commonroad_cpp/obstacle/obstacle.h"
#include "cr_reach_flow/sets/conversion.hpp"
#include "cr_reach_flow/sets/rectangle_splitter.hpp"

#include <spdlog/spdlog.h>

using namespace reach_flow::model_checking::predicates::intersection;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

CausesBrakingIntersectionPredicate::CausesBrakingIntersectionPredicate(bool negated, size_t obstacle_id,
                                                                       double ego_length, double ego_width,
                                                                       double distance_threshold,
                                                                       double acceleration_threshold,
                                                                       double line_sample_distance)
    : RegionIndependentPredicate(negated), obstacle_id(obstacle_id), ego_length(ego_length), ego_width(ego_width),
      distance_threshold(distance_threshold), acceleration_threshold(acceleration_threshold),
      line_sample_distance(line_sample_distance) {
    if (distance_threshold < 0) {
        throw std::invalid_argument("distance threshold should not be less than 0");
    }
    if (acceleration_threshold >= 0) {
        throw std::invalid_argument("acceleration threshold should not be greater than or equal to 0");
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

    auto other_front_global = get_obstacle_front_global_position(step, other);
    auto other_front = get_obstacle_front(step, world, other);
    if (!other_front.has_value() || !other_front_global.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, cannot restrict reach node.", obstacle_id, step);
        return {std::move(base_set)};
    }

    auto other_ccs = get_obstacle_ccs(step, world, other);

    try {
        // we choose the maximum possible offset between ego's front (in other_ccs) and its center
        // this leads to an over-approximation of the regions that are nearer from `other` than the splitting line
        const double max_chord_length = std::sqrt(ego_length * ego_length + ego_width * ego_width) / 2;
        const double min_curvature_radius = other_ccs->minimumCurvatureRadius();
        const double offset_between_ego_front_and_center =
            get_arc_length_from_chord_length(min_curvature_radius, max_chord_length);
        return restrict_base_set_by_obstacle_front(base_set, ego_ccs, other_ccs, other_front.value(),
                                                   other_front_global.value(), offset_between_ego_front_and_center,
                                                   true);
    } catch (std::logic_error &e) {
        spdlog::warn("CausesBrakingIntersectionPredicate failed at time step {} for obstacle {}, cannot restrict "
                     "reach node.\n{}",
                     step, obstacle_id, e.what());
        return {std::move(base_set)};
    }
}

// returns the region where ego would not have caused other to brake
std::vector<BaseSet> CausesBrakingIntersectionPredicate::restrict_base_set_negative(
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
        return {std::move(base_set)};
    }

    auto other_front_global = get_obstacle_front_global_position(step, other);
    auto other_front = get_obstacle_front(step, world, other);
    if (!other_front.has_value() || !other_front_global.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, cannot restrict reach node.", obstacle_id, step);
        return {std::move(base_set)};
    }

    auto other_ccs = get_obstacle_ccs(step, world, other);

    try {
        // we choose the minimum possible offset between ego's front (in other_ccs) and its center
        // this leads to an over-approximation of the regions that are farther from `other` than the splitting line
        const double offset_between_ego_front_and_center = std::min(ego_length, ego_width) / 2;
        return restrict_base_set_by_obstacle_front(base_set, ego_ccs, other_ccs, other_front.value(),
                                                   other_front_global.value(), offset_between_ego_front_and_center,
                                                   false);
    } catch (std::logic_error &e) {
        spdlog::warn("CausesBrakingIntersectionPredicate failed at time step {} for obstacle {}, cannot restrict "
                     "reach node.\n{}",
                     step, obstacle_id, e.what());
        return {std::move(base_set)};
    }
}

std::optional<double>
CausesBrakingIntersectionPredicate::get_obstacle_acceleration(int step, const std::shared_ptr<Obstacle> &obstacle) {
    std::shared_ptr<State> obstacle_state;
    try {
        obstacle_state = obstacle->getStateByTimeStep(step);
    } catch (std::logic_error &e) {
        return std::nullopt;
    }
    return obstacle_state->getAcceleration();
}

std::shared_ptr<geometry::CurvilinearCoordinateSystem>
CausesBrakingIntersectionPredicate::get_obstacle_ccs(int step, const std::shared_ptr<World> &world,
                                                     const std::shared_ptr<Obstacle> &obstacle) {
    return obstacle->getReferenceLane(world->getRoadNetwork(), step)->getCurvilinearCoordinateSystem();
}

double CausesBrakingIntersectionPredicate::get_arc_length_from_chord_length(double r, double chord_length) {
    return 2 * r * std::asin(chord_length / (2 * r));
}

std::vector<BaseSet> CausesBrakingIntersectionPredicate::restrict_base_set_by_obstacle_front(
    BaseSet base_set, const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &obstacle_ccs, double obstacle_front_local,
    const Eigen::Vector2d &obstacle_front_global, double offset_between_ego_front_and_center,
    bool should_take_near_side) const {
    sets::Line separating_line = get_separating_line_according_to_obstacle_front(obstacle_ccs, obstacle_front_local,
                                                                                 offset_between_ego_front_and_center);
    bool is_other_front_on_negative_side = separating_line.is_point_on_negative_side(obstacle_front_global);
    bool should_take_negative_side = should_take_near_side == is_other_front_on_negative_side;

    sets::Rectangle rectangle = base_set.position_rectangle();
    std::vector<sets::Rectangle> boxes = split_rectangle_with_line_and_get_regions_on_one_side(
        rectangle, separating_line, ego_ccs, should_take_negative_side);

    return base_set.clamp_to_inside_of_rectangles(boxes);
}

reach_flow::sets::Line CausesBrakingIntersectionPredicate::get_separating_line_according_to_obstacle_front(
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &obstacle_ccs, double obstacle_front,
    double offset_between_ego_front_and_center) const {
    double lon_offset = distance_threshold + offset_between_ego_front_and_center;
    double longitude_of_point_on_separating_line_in_obstacle_ccs_not_corrected =
        sets::conversion::align_longitude_with_clcs(obstacle_ccs, obstacle_front) + lon_offset;

    // could throw CurvilinearProjectionDomainLongitudinalError
    Eigen::Vector2d tangent =
        obstacle_ccs->tangent(longitude_of_point_on_separating_line_in_obstacle_ccs_not_corrected);

    Eigen::Vector2d point_on_separating_line_in_obstacle_ccs = {obstacle_front + lon_offset, 0};
    Eigen::Vector2d point_on_separating_line =
        sets::conversion::convert_point_to_cartesian(obstacle_ccs, point_on_separating_line_in_obstacle_ccs);
    return {point_on_separating_line, tangent};
}

std::optional<Eigen::Vector2d> CausesBrakingIntersectionPredicate::get_obstacle_front_global_position(
    int step, const std::shared_ptr<Obstacle> &obstacle) const {
    std::vector<double> front_pos;
    try {
        front_pos = obstacle->getFrontXYCoordinates(step);
    } catch (std::logic_error &e) {
        return std::nullopt;
    }
    if (front_pos.size() < 2) {
        throw std::logic_error("Obstacle::getFrontXYCoordinates returned fewer than 2 elements.");
    }
    return Eigen::Vector2d{front_pos[0], front_pos[1]};
}

std::optional<double>
CausesBrakingIntersectionPredicate::get_obstacle_front(int step, const std::shared_ptr<World> &world,
                                                       const std::shared_ptr<Obstacle> &obstacle) const {
    double lon;
    try {
        lon = obstacle->frontS(world->getRoadNetwork(), step);
    } catch (std::logic_error &e) {
        return std::nullopt;
    }
    return lon;
}

std::vector<reach_flow::sets::Rectangle>
CausesBrakingIntersectionPredicate::split_rectangle_with_line_and_get_regions_on_one_side(
    const sets::Rectangle &rectangle, const sets::Line &separating_line,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs, bool should_take_negative_side) const {
    auto rect_in_carte_coord = sets::conversion::convert_rectangle_to_cartesian(ego_ccs, rectangle);
    std::vector<sets::BoostSegment> interior_segments =
        separating_line.get_segments_inside_polygon_border(rect_in_carte_coord);

    std::vector<geometry::EigenPolyline> interior_polylines;
    interior_polylines.reserve(interior_segments.size());
    std::ranges::transform(
        interior_segments, std::back_inserter(interior_polylines), [this, &ego_ccs](const auto &segment) {
            const auto &sample_points = sets::conversion::sample_segment(segment, line_sample_distance);
            return sets::conversion::convert_list_of_points_to_curvilinear(ego_ccs, sample_points);
        });

    sets::rectangle_splitter::RectangleSplitter rectangle_splitter{rectangle, interior_polylines};
    const auto bbox_and_repr_point_of_regions =
        rectangle_splitter.split_and_get_AABB_and_representing_point_of_all_regions();
    std::vector<sets::Rectangle> result;
    for (const auto &[bbox, repr_point] : bbox_and_repr_point_of_regions) {
        const auto repr_point_cartesian = sets::conversion::convert_point_to_cartesian(ego_ccs, repr_point);
        bool is_region_on_negative_side = separating_line.is_point_on_negative_side(repr_point_cartesian);
        if (should_take_negative_side == is_region_on_negative_side) {
            result.emplace_back(bbox);
        }
    }
    return result;
}
