#include "cr_reach_flow/model_checking/predicates/priority/turning_direction_predicate.hpp"

#include "cr_reach_flow/model_checking/intersection_lanelet.hpp"
#include <commonroad_cpp/auxiliaryDefs/regulatory_elements.h>
#include <commonroad_cpp/obstacle/obstacle.h>
#include <commonroad_cpp/world.h>

using namespace reach_flow::model_checking::predicates::priority;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

TurningDirectionPredicate::TurningDirectionPredicate(bool negated, size_t obstacle_id, Direction obstacle_dir)
    : RegionIndependentPredicate(negated), obstacle_id(obstacle_id), obstacle_dir(obstacle_dir) {}

std::vector<BaseSet> TurningDirectionPredicate::restrict_base_set_positive(
    int step, BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {

    auto obstacle = world->findObstacle(obstacle_id);
    auto lanelets = obstacle->getReferenceLane(world->getRoadNetwork(), step)->getContainedLanelets();

    auto directions = intersection_lanelet::get_turning_directions(lanelets);

    for (const auto dir : directions) {
        if (dir == obstacle_dir) {
            return {std::move(base_set)};
        }
    }

    return {{}};
}

std::vector<BaseSet> TurningDirectionPredicate::restrict_base_set_negative(
    int step, BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {

    auto obstacle = world->findObstacle(obstacle_id);
    auto lanelets = obstacle->getReferenceLane(world->getRoadNetwork(), step)->getContainedLanelets();

    auto directions = intersection_lanelet::get_turning_directions(lanelets);

    for (const auto dir : directions) {
        if (dir == obstacle_dir) {
            return {{}};
        }
    }

    return {std::move(base_set)};
}
