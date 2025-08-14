#include "cr_reach_flow/model_checking/predicates/position/in_intersection_conflict_area_predicate.hpp"

#include "cr_reach_flow/layers/semantic/regions/regionizer.hpp"
#include "cr_reach_flow/sets/base_set.hpp"
#include "cr_reach_flow/sets/conversion.hpp"
#include <commonroad_cpp/obstacle/obstacle.h>
#include <commonroad_cpp/world.h>
#include <ranges>

#include <boost/geometry.hpp>
#include <commonroad_cpp/roadNetwork/intersection/intersection_operations.h>
#include <commonroad_cpp/roadNetwork/lanelet/lane.h>

#include <boost/geometry/algorithms/intersection.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/geometries/polygon.hpp>

using namespace reach_flow::model_checking::predicates::position;

namespace bg = boost::geometry;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

InIntersectionConflictAreaPredicate::InIntersectionConflictAreaPredicate(bool negated, size_t obstacle_id)
    : RegionDependentPredicate(negated), obstacle_id(obstacle_id) {}

std::vector<BaseSet> InIntersectionConflictAreaPredicate::restrict_base_set_positive(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {

    auto conflict_area_multi = get_conflict_area_of_intersection_lanelets(obstacle_id, world, step, region);

    if (conflict_area_multi.empty()) {
        return {};
    }

    auto conflict_area_intersection = intersect_conflict_area_with_base_set(conflict_area_multi, base_set, ego_ccs);

    if (conflict_area_intersection.empty()) {
        return {};
    }

    auto box = bg::return_envelope<bg::model::box<bg::model::d2::point_xy<double>>>(conflict_area_intersection);
    base_set.clamp_to_inside_of_box(box);

    return {std::move(base_set)};
}

std::vector<BaseSet> InIntersectionConflictAreaPredicate::restrict_base_set_negative(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {

    auto conflict_area_multi = get_conflict_area_of_intersection_lanelets(obstacle_id, world, step, region);

    if (conflict_area_multi.empty()) {
        return {std::move(base_set)};
    }

    auto conflict_area_intersection = intersect_conflict_area_with_base_set(conflict_area_multi, base_set, ego_ccs);

    if (conflict_area_intersection.empty()) {
        return {std::move(base_set)};
    }

    auto box = bg::return_envelope<bg::model::box<bg::model::d2::point_xy<double>>>(conflict_area_intersection);
    auto restricted_sets = base_set.clamp_to_outside_of_box(base_set, box);

    return {std::move(restricted_sets)};
}

multi_polygon_type InIntersectionConflictAreaPredicate::get_conflict_area_of_intersection_lanelets(
    size_t obstacle_id, const std::shared_ptr<World> &world, int step,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {

    auto obstacle_intersection_lanelets = get_obstacle_lanelets_type_intersection(obstacle_id, world, step);

    auto ego_intersection_lanelets = get_ego_lanelets_type_intersection(region);

    return get_conflict_area_lanelets_as_polygon(ego_intersection_lanelets, obstacle_intersection_lanelets);
}

std::vector<std::shared_ptr<Lanelet>> InIntersectionConflictAreaPredicate::get_obstacle_lanelets_type_intersection(
    size_t obstacle_id, const std::shared_ptr<World> &world, int step) const {

    auto obstacle = world->findObstacle(obstacle_id);
    auto obstacle_lanelets = (obstacle->getReferenceLane(world->getRoadNetwork(), step))->getContainedLanelets();

    return get_intersection_lanelets(obstacle_lanelets);
}

std::vector<std::shared_ptr<Lanelet>> InIntersectionConflictAreaPredicate::get_ego_lanelets_type_intersection(
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {

    auto ego_lanelets = region->get_lanelets();
    std::vector<std::shared_ptr<Lanelet>> ego_lanelets_as_vector;
    for (const auto &val : ego_lanelets | std::views::values) {
        ego_lanelets_as_vector.push_back(val);
    }

    return get_intersection_lanelets(ego_lanelets_as_vector);
}

std::vector<std::shared_ptr<Lanelet>> InIntersectionConflictAreaPredicate::get_intersection_lanelets(
    const std::vector<std::shared_ptr<Lanelet>> &lanelet_vector) const {

    std::vector<std::shared_ptr<Lanelet>> intersection_lanelets;

    for (const auto &lanelets : lanelet_vector) {
        if (lanelets->hasLaneletType(LaneletType::intersection)) {
            intersection_lanelets.push_back(lanelets);
        }
    }

    return intersection_lanelets;
}

multi_polygon_type InIntersectionConflictAreaPredicate::get_conflict_area_lanelets_as_polygon(
    const std::vector<std::shared_ptr<Lanelet>> &ego_lanelets,
    const std::vector<std::shared_ptr<Lanelet>> &obst_lanelets) const {

    multi_polygon_type conflict_area_multi;
    for (const auto &obstacle_lanelet : obst_lanelets) {
        for (const auto &ego_lanelet : ego_lanelets) {
            multi_polygon_type intersection_area;
            bg::intersection(obstacle_lanelet->getOuterPolygon(), ego_lanelet->getOuterPolygon(), intersection_area);
            multi_polygon_type tmp;
            bg::union_(conflict_area_multi, intersection_area, tmp);
            conflict_area_multi = std::move(tmp);
        }
    }

    return conflict_area_multi;
}

polygon_type InIntersectionConflictAreaPredicate::convert_rectangle_to_polygon(const sets::Rectangle &rect) const {
    polygon_type poly;

    poly.outer().resize(5);

    poly.outer()[0] = point_type(rect.x_min, rect.y_min);
    poly.outer()[1] = point_type(rect.x_max, rect.y_min);
    poly.outer()[2] = point_type(rect.x_max, rect.y_max);
    poly.outer()[3] = point_type(rect.x_min, rect.y_max);
    poly.outer()[4] = poly.outer()[0];

    return poly;
}

multi_polygon_type InIntersectionConflictAreaPredicate::intersect_conflict_area_with_base_set(
    const multi_polygon_type conflict_area_multi, const BaseSet &base_set,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {

    auto base_set_as_polygon = convert_rectangle_to_polygon(base_set.position_rectangle());

    multi_polygon_type conflict_area_intersection;

    for (const auto &poly : conflict_area_multi) {
        auto conflict_area_union_ccs = sets::conversion::convert_to_ccs(poly, ego_ccs);
        bg::intersection(conflict_area_union_ccs, base_set_as_polygon, conflict_area_intersection);
    }

    return conflict_area_intersection;
}
