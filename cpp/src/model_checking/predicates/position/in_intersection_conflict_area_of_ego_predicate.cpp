#include "cr_reach_flow/model_checking/predicates/position/in_intersection_conflict_area_of_ego_predicate.hpp"

#include "cr_reach_flow/layers/semantic/regions/regionizer.hpp"
#include "cr_reach_flow/model_checking/intersection_lanelet.hpp"
#include "cr_reach_flow/model_checking/predicates/position/ego_in_intersection_conflict_area_of_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"
#include <commonroad_cpp/roadNetwork/road_network.h>

#include <commonroad_cpp/obstacle/obstacle.h>
#include <commonroad_cpp/world.h>

#include <boost/geometry.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/geometries/polygon.hpp>

#include <Eigen/Dense>
#include <vector>

using namespace reach_flow::model_checking::predicates::position;

namespace bg = boost::geometry;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

InIntersectionConflictAreaOfEgoPredicate::InIntersectionConflictAreaOfEgoPredicate(
    bool negated, size_t obstacle_id, std::unordered_set<size_t> route_lanelet_ids)
    : RegionIndependentPredicate(negated), obstacle_id(obstacle_id), route_lanelet_ids(route_lanelet_ids) {}

std::vector<BaseSet> InIntersectionConflictAreaOfEgoPredicate::restrict_base_set_positive(
    int step, BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {

    auto ego_lanelets = get_ego_lanelets_from_route_type_intersection(world, ego_ccs);
    auto obstacle_lanelets =
        intersection_lanelet::get_obstacle_lanelets_type_intersection_from_ref_path(obstacle_id, world, step);
    auto conflict_area = intersection_lanelet::get_conflict_area_lanelets_as_polygon(ego_lanelets, obstacle_lanelets);

    if (conflict_area.empty()) {
        return {{}};
    }

    auto obstacle = world->findObstacle(obstacle_id)->getOccupancyPolygonShape(step);

    auto intersects = bg::intersects(conflict_area, obstacle);
    if (!intersects) {
        return {{}};
    }

    return {std::move(base_set)};
}

std::vector<BaseSet> InIntersectionConflictAreaOfEgoPredicate::restrict_base_set_negative(
    int step, BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {

    auto ego_lanelets = get_ego_lanelets_from_route_type_intersection(world, ego_ccs);
    auto obstacle_lanelets =
        intersection_lanelet::get_obstacle_lanelets_type_intersection_from_ref_path(obstacle_id, world, step);
    auto conflict_area = intersection_lanelet::get_conflict_area_lanelets_as_polygon(ego_lanelets, obstacle_lanelets);

    if (conflict_area.empty()) {
        return {std::move(base_set)};
    }

    auto obstacle = world->findObstacle(obstacle_id)->getOccupancyPolygonShape(step);

    auto intersects = bg::intersects(conflict_area, obstacle);
    if (!intersects) {
        return {std::move(base_set)};
    }

    return {{}};
}

std::vector<std::shared_ptr<Lanelet>>
InIntersectionConflictAreaOfEgoPredicate::get_ego_lanelets_from_route_type_intersection(
    const std::shared_ptr<World> &world, const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {

    auto ego_route = ego_ccs->referencePath();
    auto ego_line = eigenToLineString(ego_route);

    std::vector<std::shared_ptr<Lanelet>> ego_lanelets;

    for (const auto l_id : route_lanelet_ids) {
        auto lanelet = world->getRoadNetwork()->findLaneletById(l_id);
        ego_lanelets.push_back(lanelet);
    }

    auto ego_intersection_lanelets = intersection_lanelet::get_intersection_lanelets(ego_lanelets);
    if (ego_intersection_lanelets.empty()) {
        return {};
    }

    std::vector<std::shared_ptr<Lanelet>> ego_lanelets_on_ref_path;

    for (const auto &lanelet : ego_intersection_lanelets) {
        auto poly = lanelet->getOuterPolygon();
        if (bg::intersects(poly, ego_line)) {
            std::cout << "Ego Intersection Lanelet " << lanelet->getId() << "\n";
            ego_lanelets_on_ref_path.push_back(lanelet);
        }
    }

    return ego_lanelets_on_ref_path;
}

bg::model::linestring<point_type>
InIntersectionConflictAreaOfEgoPredicate::eigenToLineString(const geometry::EigenPolyline &poly) const {
    bg::model::linestring<point_type> line;
    line.reserve(poly.size());
    for (const auto &p : poly) {
        line.emplace_back(p.x(), p.y());
    }
    return line;
}
