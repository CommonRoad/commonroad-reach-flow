#include "cr_reach_flow/model_checking/predicates/general/cut_in_predicate.hpp"

#include <commonroad_cpp/obstacle/obstacle.h>
#include <commonroad_cpp/roadNetwork/lanelet/lane.h>

#include <spdlog/spdlog.h>

using namespace reach_flow::model_checking::predicates::general;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

CutInPredicate::CutInPredicate(bool negated, size_t obstacle_id)
    : RegionDependentPredicate(negated), obstacle_id(obstacle_id) {}

std::vector<BaseSet> CutInPredicate::restrict_base_set_positive(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {
    auto obstacle = world->findObstacle(obstacle_id);
    auto lat_pos_orientation = get_lat_pos_and_orientation(step, obstacle, ego_ccs);
    auto changing_lane_opt = obstacle_changing_to_lane(step, world, obstacle, region);

    // If there is no prediction for the obstacle, we assume the obstacle is far away,
    // so the predicate cannot be satisfied
    if (!changing_lane_opt.has_value() || !lat_pos_orientation.has_value()) {
        return {};
    }

    auto changing_lane = changing_lane_opt.value();
    auto [lateral_position, orientation] = lat_pos_orientation.value();

    // If the obstacle is not changing to the ego lane, or has orientation 0, the predicate cannot be satisfied
    if (!changing_lane || orientation == 0) {
        return {};
    }

    // Restrict lateral position according to the direction the other vehicle faces
    if (orientation > 0) {
        base_set.clamp_p_lat_min(lateral_position);
    } else {
        base_set.clamp_p_lat_max(lateral_position);
    }
    return {std::move(base_set)};
}

std::vector<BaseSet> CutInPredicate::restrict_base_set_negative(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {
    auto obstacle = world->findObstacle(obstacle_id);
    auto lat_pos_orientation = get_lat_pos_and_orientation(step, obstacle, ego_ccs);
    auto changing_lane_opt = obstacle_changing_to_lane(step, world, obstacle, region);

    // If there is no prediction for the obstacle, we assume the obstacle is far away,
    // so the predicate must be violated
    if (!changing_lane_opt.has_value() || !lat_pos_orientation.has_value()) {
        return {std::move(base_set)};
    }

    auto changing_lane = changing_lane_opt.value();
    auto [lateral_position, orientation] = lat_pos_orientation.value();

    // If the obstacle is not changing to the ego lane, or has orientation 0, the predicate must be violated
    if (!changing_lane || orientation == 0) {
        return {std::move(base_set)};
    }

    // Restrict lateral position according to the direction the other vehicle faces
    if (orientation > 0) {
        base_set.clamp_p_lat_max(lateral_position);
    } else {
        base_set.clamp_p_lat_min(lateral_position);
    }
    return {std::move(base_set)};
}

std::optional<bool> CutInPredicate::obstacle_changing_to_lane(
    int step, const std::shared_ptr<World> &world, const std::shared_ptr<Obstacle> &obstacle,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) {
    std::vector<std::shared_ptr<Lane>> obstacle_lanes;
    try {
        obstacle_lanes = obstacle->getOccupiedLanesDrivingDirection(world->getRoadNetwork(), step);
    } catch (std::logic_error &e) {
        return std::nullopt;
    }

    if (obstacle_lanes.size() <= 1) {
        return false;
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

std::optional<std::pair<double, double>>
CutInPredicate::get_lat_pos_and_orientation(int step, const std::shared_ptr<Obstacle> &obstacle,
                                            const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) {
    try {
        return std::pair{obstacle->getLatPosition(step, ego_ccs), obstacle->getCurvilinearOrientation(step, ego_ccs)};
    } catch (std::logic_error &e) {
        return std::nullopt;
    }
}
