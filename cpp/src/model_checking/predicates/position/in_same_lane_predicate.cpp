#include "cr_reach_flow/model_checking/predicates/position/in_same_lane_predicate.hpp"

#include <commonroad_cpp/obstacle/obstacle.h>
#include <commonroad_cpp/roadNetwork/lanelet/lane.h>

#include <spdlog/spdlog.h>

using namespace reach_flow::model_checking::predicates::position;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

InSameLanePredicate::InSameLanePredicate(bool negated, size_t obstacle_id)
    : RegionDependentPredicate(negated), obstacle_id(obstacle_id) {}

std::vector<BaseSet> InSameLanePredicate::restrict_base_set_positive(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {
    auto same_lane = obstacle_in_same_lane(step, world, region);
    if (same_lane.has_value() && same_lane.value()) {
        return {std::move(base_set)};
    } else {
        // If there is no prediction for the obstacle, we assume the obstacle is far away,
        // so the predicate cannot be satisfied
        return {};
    }
}

std::vector<BaseSet> InSameLanePredicate::restrict_base_set_negative(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {
    auto same_lane = obstacle_in_same_lane(step, world, region);
    if (!same_lane.has_value() || !same_lane.value()) {
        // If there is no prediction for the obstacle, we assume the obstacle is far away,
        // so the predicate must be violated
        return {std::move(base_set)};
    } else {
        return {};
    }
}

std::optional<bool> InSameLanePredicate::obstacle_in_same_lane(
    int step, const std::shared_ptr<World> &world,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {
    auto obstacle = world->findObstacle(obstacle_id);
    std::vector<std::shared_ptr<Lane>> obstacle_lanes;
    try {
        obstacle_lanes = obstacle->getOccupiedLanesDrivingDirection(world->getRoadNetwork(), step);
    } catch (std::logic_error &e) {
        return std::nullopt;
    }

    for (const auto &lane : obstacle_lanes) {
        const auto &relevant_ids{lane->getContainedLaneletIDs()};
        for (const auto &ego_lanelet_id : region->get_lanelet_ids())
            if (relevant_ids.contains(ego_lanelet_id)) {
                return true;
            }
    }
    return false;
}
