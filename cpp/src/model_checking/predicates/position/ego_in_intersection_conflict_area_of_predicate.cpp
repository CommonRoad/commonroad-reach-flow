#include "cr_reach_flow/model_checking/predicates/position/ego_in_intersection_conflict_area_of_predicate.hpp"

#include "cr_reach_flow/layers/semantic/regions/regionizer.hpp"
#include "cr_reach_flow/model_checking/intersection_lanelet.hpp"
#include "cr_reach_flow/sets/base_set.hpp"
#include "cr_reach_flow/sets/conversion.hpp"
#include <commonroad_cpp/obstacle/obstacle.h>
#include <commonroad_cpp/world.h>

#include <boost/geometry.hpp>

#include <boost/geometry/algorithms/intersection.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/geometries/polygon.hpp>

using namespace reach_flow::model_checking::predicates::position;

namespace bg = boost::geometry;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

EgoInIntersectionConflictAreaOfPredicate::EgoInIntersectionConflictAreaOfPredicate(bool negated, size_t obstacle_id)
    : RegionDependentPredicate(negated), obstacle_id(obstacle_id) {}

std::vector<BaseSet> EgoInIntersectionConflictAreaOfPredicate::restrict_base_set_positive(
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

std::vector<BaseSet> EgoInIntersectionConflictAreaOfPredicate::restrict_base_set_negative(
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

multi_polygon_type EgoInIntersectionConflictAreaOfPredicate::get_conflict_area_of_intersection_lanelets(
    size_t obstacle_id, const std::shared_ptr<World> &world, int step,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) {

    auto obstacle_intersection_lanelets =
        intersection_lanelet::get_obstacle_lanelets_type_intersection_from_ref_path(obstacle_id, world, step);

    auto ego_intersection_lanelets = intersection_lanelet::get_ego_lanelets_type_intersection(region);

    return intersection_lanelet::get_conflict_area_lanelets_as_polygon(ego_intersection_lanelets,
                                                                       obstacle_intersection_lanelets);
}

multi_polygon_type EgoInIntersectionConflictAreaOfPredicate::intersect_conflict_area_with_base_set(
    const multi_polygon_type conflict_area_multi, const BaseSet &base_set,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) {

    auto base_set_as_polygon = intersection_lanelet::convert_rectangle_to_polygon(base_set.position_rectangle());

    multi_polygon_type conflict_area_intersection;

    for (const auto &poly : conflict_area_multi) {
        auto conflict_area_union_ccs = sets::conversion::convert_to_ccs(poly, ego_ccs);
        multi_polygon_type tmp;
        bg::intersection(conflict_area_union_ccs, base_set_as_polygon, tmp);
        conflict_area_intersection = std::move(tmp);
    }

    return conflict_area_intersection;
}
