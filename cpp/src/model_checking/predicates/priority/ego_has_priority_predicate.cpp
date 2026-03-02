#include "cr_reach_flow/model_checking/predicates/priority/ego_has_priority_predicate.hpp"

#include "commonroad_cpp/roadNetwork/road_network.h"

#include <commonroad_cpp/auxiliaryDefs/regulatory_elements.h>
#include <commonroad_cpp/obstacle/obstacle.h>
#include <commonroad_cpp/roadNetwork/regulatoryElements/regulatory_elements_utils.h>
#include <ranges>

using namespace reach_flow::model_checking::predicates::priority;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

EgoHasPriorityPredicate::EgoHasPriorityPredicate(bool negated, size_t obstacle_id, Direction ego_dir,
                                                 Direction obstacle_dir)
    : RegionDependentPredicate(negated), obstacle_id(obstacle_id), ego_dir(ego_dir), obstacle_dir(obstacle_dir) {}

std::vector<BaseSet> EgoHasPriorityPredicate::restrict_base_set_positive(
    int step, BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<layers::semantic::regions::Region> &region) const {

    auto relevant_ego_lanelets = get_ego_incoming_lanelets(region);
    auto ego_prio = regulatory_elements_utils::extractPriorityTrafficSign(relevant_ego_lanelets, ego_dir);

    auto obstacle = world->findObstacle(obstacle_id);
    auto obstacle_prio = regulatory_elements_utils::getPriority(step, world->getRoadNetwork(), obstacle, obstacle_dir);

    if (ego_prio > obstacle_prio && ego_prio != std::numeric_limits<int>::min() &&
        obstacle_prio != std::numeric_limits<int>::min()) {
        return {std::move(base_set)};
    }

    return {{}};
}

std::vector<BaseSet> EgoHasPriorityPredicate::restrict_base_set_negative(
    int step, BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<layers::semantic::regions::Region> &region) const {

    auto relevant_ego_lanelets = get_ego_incoming_lanelets(region);
    auto ego_prio = regulatory_elements_utils::extractPriorityTrafficSign(relevant_ego_lanelets, ego_dir);

    auto obstacle = world->findObstacle(obstacle_id);
    auto obstacle_prio = regulatory_elements_utils::getPriority(step, world->getRoadNetwork(), obstacle, obstacle_dir);

    if (ego_prio > obstacle_prio && ego_prio != std::numeric_limits<int>::min() &&
        obstacle_prio != std::numeric_limits<int>::min()) {
        return {{}};
    }

    return {std::move(base_set)};
}

std::vector<std::shared_ptr<Lanelet>> EgoHasPriorityPredicate::get_ego_incoming_lanelets(
    const std::shared_ptr<layers::semantic::regions::Region> &region) const {
    auto ego_lanelets = region->get_lanelets();
    std::vector<std::shared_ptr<Lanelet>> relevant_ego_lanelets;
    for (const auto &lanelet : ego_lanelets | std::views::values) {
        if (lanelet->hasLaneletType(LaneletType::incoming)) {
            relevant_ego_lanelets.push_back(lanelet);
        }
    }
    return relevant_ego_lanelets;
}
