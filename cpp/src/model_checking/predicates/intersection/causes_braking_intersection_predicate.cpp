#include "cr_reach_flow/model_checking/predicates/intersection/causes_braking_intersection_predicate.hpp"

#include "commonroad_cpp/obstacle/obstacle.h"
#include "cr_reach_flow/sets/conversion.hpp"
#include "cr_reach_flow/sets/rectangle_splitter.hpp"

#include <spdlog/spdlog.h>

using namespace reach_flow::model_checking::predicates::intersection;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

CausesBrakingIntersectionPredicate::CausesBrakingIntersectionPredicate(bool negated, size_t obstacle_id,
                                                                       double ego_length, double distance_threshold,
                                                                       double acceleration_threshold,
                                                                       double line_sample_distance,
                                                                       bool approx_line_in_cartesian_coords)
    : RegionIndependentPredicate(negated), obstacle_id(obstacle_id), ego_length(ego_length),
      distance_threshold(distance_threshold), acceleration_threshold(acceleration_threshold),
      line_sample_distance(line_sample_distance), approx_line_in_cartesian_coords(approx_line_in_cartesian_coords) {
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

    sets::Rectangle rectangle = base_set.position_rectangle();
    std::vector<sets::Rectangle> boxes;
    try {
        if (approx_line_in_cartesian_coords) {
            boxes = clamp_rectangle_according_to_distance_to_obstacle_front_global(rectangle, step, other, world,
                                                                                   ego_ccs, true);
        } else {
            // TODO: when the issue with coordinates transformation is resolved,
            // uncomment the following line and remove the warn
            // boxes = clamp_rectangle_according_to_distance_to_obstacle_front_in_obstacle_ccs(rectangle, step, other,
            // world, ego_ccs, true);
            spdlog::warn(
                "predicate without approximating line in cartesian coords is not in use, cannot restrict reach node.");
            return {std::move(base_set)};
        }
    } catch (std::logic_error &e) {
        spdlog::warn(
            "CausesBrakingIntersectionPredicate failed at time step {} for obstacle {}, cannot restrict reach node.",
            step, obstacle_id);
        return {std::move(base_set)};
    }
    return base_set.clamp_to_inside_of_rectangles(boxes);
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

    sets::Rectangle rectangle = base_set.position_rectangle();
    std::vector<sets::Rectangle> boxes;
    try {
        if (approx_line_in_cartesian_coords) {
            boxes = clamp_rectangle_according_to_distance_to_obstacle_front_global(rectangle, step, other, world,
                                                                                   ego_ccs, false);
        } else {
            // TODO: when the issue with coordinates transformation is resolved,
            // uncomment the following line and remove the warn
            // boxes = clamp_rectangle_according_to_distance_to_obstacle_front_in_obstacle_ccs(rectangle, step, other,
            // world, ego_ccs, false);
            spdlog::warn(
                "predicate without approximating line in cartesian coords is not in use, cannot restrict reach node.");
            return {std::move(base_set)};
        }
    } catch (std::logic_error &e) {
        spdlog::warn(
            "CausesBrakingIntersectionPredicate failed at time step {} for obstacle {}, cannot restrict reach node.",
            step, obstacle_id);
        return {std::move(base_set)};
    }
    return base_set.clamp_to_inside_of_rectangles(boxes);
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
    return obstacle->getAcceleration(step);
}

std::optional<double>
CausesBrakingIntersectionPredicate::get_obstacle_global_orientation(int step,
                                                                    const std::shared_ptr<Obstacle> &obstacle) const {
    std::shared_ptr<State> obstacle_state;
    try {
        obstacle_state = obstacle->getStateByTimeStep(step);
    } catch (std::logic_error &e) {
        return std::nullopt;
    }

    return obstacle_state->getGlobalOrientation();
}

std::optional<double>
CausesBrakingIntersectionPredicate::get_obstacle_orientation(int step, const std::shared_ptr<World> &world,
                                                             const std::shared_ptr<Obstacle> &obstacle) const {
    double orientation;
    try {
        orientation = obstacle->getCurvilinearOrientation(world->getRoadNetwork(), step);
    } catch (const std::exception &e) { // TODO: is this ok? do we need to catch all exceptions here?
        return std::nullopt;
    }

    return orientation;
}

std::optional<Eigen::Vector2d> CausesBrakingIntersectionPredicate::get_obstacle_position_in_curvilinear_coordinate(
    int step, const std::shared_ptr<Obstacle> &obstacle,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {
    std::shared_ptr<State> obstacle_state;
    try {
        obstacle_state = obstacle->getStateByTimeStep(step);
    } catch (std::logic_error &e) {
        return std::nullopt;
    }

    auto position_global = obstacle_state->get2DVertex();
    return ego_ccs->convertToCurvilinearCoords(position_global.x,
                                               position_global.y); // TODO: may throw CartesianProjectionDomainError
}

std::shared_ptr<geometry::CurvilinearCoordinateSystem>
CausesBrakingIntersectionPredicate::get_obstacle_ccs(int step, const std::shared_ptr<World> &world,
                                                     const std::shared_ptr<Obstacle> &obstacle) const {
    return obstacle->getReferenceLane(world->getRoadNetwork(), step)->getCurvilinearCoordinateSystem();
}

std::optional<std::pair<double, double>> CausesBrakingIntersectionPredicate::get_obstacle_front_global_position(
    int step, const std::shared_ptr<Obstacle> &obstacle) const {
    auto front_pos = obstacle->getFrontXYCoordinates(step);
    if (front_pos.size() < 2) {
        return std::nullopt;
    }
    return std::pair{front_pos[0], front_pos[1]};
}

double CausesBrakingIntersectionPredicate::get_obstacle_front(int step, const std::shared_ptr<World> &world,
                                                              const std::shared_ptr<Obstacle> &obstacle) const {
    return obstacle->frontS(world->getRoadNetwork(), step);
}

std::pair<double, double> CausesBrakingIntersectionPredicate::get_position_with_offset(double x, double y,
                                                                                       double distance,
                                                                                       double orientation) const {
    double x_offset = distance * cos(orientation);
    double y_offset = distance * sin(orientation);
    return {x + x_offset, y + y_offset};
}

reach_flow::sets::Line CausesBrakingIntersectionPredicate::get_line_from_orientation_and_position(double orientation,
                                                                                                  double x,
                                                                                                  double y) const {
    double cosine = cos(orientation);
    double sine = sin(orientation);
    // cos(orientation) * (x1 - x) + sin(orientation) * (x2 - y) = 0
    // cosine * x1 - cosine * x + sine * x2 - sine * y = 0
    // cosine * x1 + sine * x2 + (-cosine * x - sine * y) = 0
    return {cosine, sine, -(cosine * x + sine * y)};
}

std::vector<reach_flow::sets::Rectangle>
CausesBrakingIntersectionPredicate::clamp_rectangle_according_to_distance_to_obstacle_front_global(
    const sets::Rectangle &rectangle, int step, const std::shared_ptr<Obstacle> &other,
    const std::shared_ptr<World> &world, const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    bool take_near_side) const {
    auto other_pos_in_ego_ccs = get_obstacle_position_in_curvilinear_coordinate(step, other, ego_ccs);
    if (!other_pos_in_ego_ccs.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, cannot restrict reach node.", obstacle_id, step);
        return {rectangle};
    }

    auto other_front = get_obstacle_front_global_position(step, other);
    auto other_orientation = get_obstacle_global_orientation(step, other);
    if (!other_front.has_value() || !other_orientation.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, cannot restrict reach node.", obstacle_id, step);
        return {rectangle};
    }

    auto pos_with_offset = get_position_with_offset(other_front.value().first, other_front.value().second,
                                                    distance_threshold, other_orientation.value());
    auto separating_line = get_line_from_orientation_and_position(other_orientation.value(), pos_with_offset.first,
                                                                  pos_with_offset.second);
    std::vector<geometry::EigenPolyline> triangle_mesh;
    auto rect_in_carte_coord = ego_ccs->convertRectangleToCartesianCoords(
        rectangle.x_min, rectangle.x_max, rectangle.y_min, rectangle.y_max, triangle_mesh);
    std::vector<sets::BoostSegment> interior_segments =
        separating_line.get_segments_inside_polygon_border(rect_in_carte_coord);
    if (interior_segments.empty()) {
        bool other_side =
            separating_line.is_point_on_negative_side(other_front.value().first, other_front.value().second);
        auto rect_left_bottom_corner = ego_ccs->convertToCartesianCoords(rectangle.x_min, rectangle.y_min);
        bool rect_side =
            separating_line.is_point_on_negative_side(rect_left_bottom_corner.x(), rect_left_bottom_corner.y());
        bool rect_is_on_near_side = other_side == rect_side;
        return rect_is_on_near_side == take_near_side ? std::vector{rectangle} : std::vector<sets::Rectangle>{};
    }
    std::vector<geometry::EigenPolyline> interior_polylines;
    interior_polylines.reserve(interior_segments.size());
    std::ranges::transform(
        interior_segments, std::back_inserter(interior_polylines), [this, &ego_ccs](const auto &segment) {
            const auto &sample_points = sets::conversion::sample_segment(segment, line_sample_distance);
            return ego_ccs->convertListOfPointsToCurvilinearCoords(sample_points, 4);
        });

    sets::rectangle_splitter::RectangleSplitter rectangle_splitter(rectangle, interior_polylines);
    return take_near_side ? rectangle_splitter.get_AABBs_of_regions_on_same_side_of_polyline_as_point(
                                interior_polylines[0], other_pos_in_ego_ccs.value())
                          : rectangle_splitter.get_AABBs_of_regions_on_opposite_side_of_polyline_as_point(
                                interior_polylines[0], other_pos_in_ego_ccs.value());
}

std::vector<reach_flow::sets::Rectangle>
CausesBrakingIntersectionPredicate::clamp_rectangle_according_to_distance_to_obstacle_front_in_obstacle_ccs(
    const sets::Rectangle &rectangle, int step, const std::shared_ptr<Obstacle> &other,
    const std::shared_ptr<World> &world, const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    bool take_near_side) const {
    auto other_pos_in_ego_ccs = get_obstacle_position_in_curvilinear_coordinate(step, other, ego_ccs);
    if (!other_pos_in_ego_ccs.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, cannot restrict reach node.", obstacle_id, step);
        return {rectangle};
    }

    double other_front = get_obstacle_front(step, world, other);
    auto other_orientation = get_obstacle_orientation(step, world, other);
    if (!other_orientation.has_value()) {
        spdlog::warn("No prediction for obstacle {} at step {}, cannot restrict reach node.", obstacle_id, step);
        return {rectangle};
    }
    double other_lat = other->getLatPosition(world->getRoadNetwork(), step);
    auto pos_with_offset =
        get_position_with_offset(other_front, other_lat, distance_threshold, other_orientation.value());
    auto separating_line = get_line_from_orientation_and_position(other_orientation.value(), pos_with_offset.first,
                                                                  pos_with_offset.second);
    auto other_ccs = get_obstacle_ccs(step, world, other);
    auto segments_in_other_ccs =
        separating_line.get_segments_inside_polygon_border(other_ccs->curvilinearProjectionDomainBorder());
    if (segments_in_other_ccs.empty()) { // should not happen
        spdlog::warn("No prediction for obstacle {} at step {}, cannot restrict reach node.", obstacle_id, step);
        return {rectangle};
    }
    std::vector<geometry::EigenPolyline> samples_per_segment_in_other_ccs;
    samples_per_segment_in_other_ccs.reserve(segments_in_other_ccs.size());
    std::ranges::transform(segments_in_other_ccs, std::back_inserter(samples_per_segment_in_other_ccs),
                           [this](const auto &segment_in_other_ccs) {
                               return sets::conversion::sample_segment(segment_in_other_ccs, line_sample_distance);
                           });
    geometry::EigenPolyline polyline_in_ego_ccs;
    for (const auto &samples_in_other_ccs : samples_per_segment_in_other_ccs) {
        for (const auto &p_in_other_ccs : samples_in_other_ccs) {
            auto p_cartesian = other_ccs->convertToCartesianCoords(p_in_other_ccs.x(), p_in_other_ccs.y());
            // we filter out those points not in the projection domain of ego_ccs,
            // this should not affect the splitting result, as long as the input baseset is completely within it.
            if (ego_ccs->cartesianPointInProjectionDomain(p_cartesian.x(), p_cartesian.y())) {
                polyline_in_ego_ccs.emplace_back(
                    ego_ccs->convertToCurvilinearCoords(p_cartesian.x(), p_cartesian.y(), false));
            }
        }
    }
    sets::rectangle_splitter::RectangleSplitter rectangle_splitter(rectangle, polyline_in_ego_ccs);
    return take_near_side ? rectangle_splitter.get_AABBs_of_regions_on_same_side_of_polyline_as_point(
                                polyline_in_ego_ccs, other_pos_in_ego_ccs.value())
                          : rectangle_splitter.get_AABBs_of_regions_on_opposite_side_of_polyline_as_point(
                                polyline_in_ego_ccs, other_pos_in_ego_ccs.value());
}
