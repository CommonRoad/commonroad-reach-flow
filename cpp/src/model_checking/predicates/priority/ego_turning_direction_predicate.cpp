#include "cr_reach_flow/model_checking/predicates/priority/ego_turning_direction_predicate.hpp"

#include "commonroad_cpp/roadNetwork/road_network.h"
#include "cr_reach_flow/model_checking/intersection_lanelet.hpp"
#include <commonroad_cpp/obstacle/obstacle.h>

using namespace reach_flow::model_checking::predicates::priority;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

EgoTurningDirectionPredicate::EgoTurningDirectionPredicate(bool negated, Direction ego_dir,
                                                           std::vector<size_t> route_lanelet_ids)
    : RegionIndependentPredicate(negated), ego_dir(ego_dir), route_lanelet_ids(route_lanelet_ids) {}

std::vector<BaseSet> EgoTurningDirectionPredicate::restrict_base_set_positive(
    int step, BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {

    std::vector<std::shared_ptr<Lanelet>> ego_lanelets;
    for (const auto &id : route_lanelet_ids) {
        ego_lanelets.push_back(world->getRoadNetwork()->findLaneletById(id));
    }

    auto directions = intersection_lanelet::get_turning_directions(ego_lanelets);

    for (const auto dir : directions) {
        if (dir == ego_dir) {
            return {std::move(base_set)};
        }
    }

    return {{}};
}

std::vector<BaseSet> EgoTurningDirectionPredicate::restrict_base_set_negative(
    int step, BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {

    std::vector<std::shared_ptr<Lanelet>> ego_lanelets;
    for (const auto &id : route_lanelet_ids) {
        ego_lanelets.push_back(world->getRoadNetwork()->findLaneletById(id));
    }

    auto directions = intersection_lanelet::get_turning_directions(ego_lanelets);

    for (const auto dir : directions) {
        if (dir == ego_dir) {
            return {{}};
        }
    }

    return {std::move(base_set)};
}
