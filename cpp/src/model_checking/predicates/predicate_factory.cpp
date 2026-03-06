#include "cr_reach_flow/model_checking/predicates/predicate_factory.hpp"

#include <commonroad_cpp/auxiliaryDefs/regulatory_elements.h>
#include <commonroad_cpp/predicates/lane/on_lanelet_with_type_predicate.h>
#include <commonroad_cpp/roadNetwork/regulatoryElements/regulatory_elements_utils.h>

#include <algorithm>

using namespace reach_flow::model_checking::predicates;

PredicateFactory::PredicateFactory(const PredicateConfiguration &config) : config(config) {}

constexpr std::string_view in_lanelet = "InLanelet_";
constexpr std::string_view in_front_of = "InFrontOf_V";
constexpr std::string_view behind = "Behind_V";
constexpr std::string_view right_of = "RightOf_V";
constexpr std::string_view left_of = "LeftOf_V";
constexpr std::string_view in_same_lane = "InSameLane_V";
constexpr std::string_view safe_distance = "KeepsSafeDistancePrec_V";
constexpr std::string_view on_main_carriageway_right_lane = "OnMainCarriagewayRightLane";
constexpr std::string_view on_main_carriageway_left_lane = "OnMainCarriagewayLeftLane";
constexpr std::string_view on_main_carriageway = "OnMainCarriageway";
constexpr std::string_view other_on_access_ramp = "OnAccessRamp_V";
constexpr std::string_view other_on_main_carriageway = "OnMainCarriageway_V";
constexpr std::string_view ego_in_intersection_conflict_area_of = "EgoInIntersectionConflictAreaOf_V";
constexpr std::string_view in_intersection_conflict_area_of_ego = "InIntersectionConflictAreaOfEgo_V";
constexpr std::string_view cut_in = "CutIn_V";
constexpr std::string_view drives_faster = "DrivesFaster_V";
constexpr std::string_view slightly_higher_speed = "SlightlyHigherSpeed_V";
constexpr std::string_view reverses = "Reverses";
constexpr std::string_view ego_has_priority = "EgoHasPriority_V";
constexpr std::string_view ego_turning_direction = "EgoTurningDirection_";
constexpr std::string_view turning_direction = "TurningDirection_V";
constexpr std::string_view causes_braking_intersection = "CausesBrakingIntersection_V";

std::unique_ptr<Predicate> PredicateFactory::predicate_from_proposition(const std::string &proposition,
                                                                        bool negated) const {

    // in lanelet predicate
    if (proposition.starts_with(in_lanelet)) {
        const auto lanelet_id{static_cast<size_t>(std::stoi(proposition.substr(in_lanelet.size())))};
        return make_in_lanelet_predicate(negated, lanelet_id);
    }

    // in front of predicate
    if (proposition.starts_with(in_front_of)) {
        const auto obstacle_id{static_cast<size_t>(std::stoi(proposition.substr(in_front_of.size())))};
        return make_in_front_of_obstacle_predicate(negated, obstacle_id);
    }

    // behind predicate
    if (proposition.starts_with(behind)) {
        const auto obstacle_id{static_cast<size_t>(std::stoi(proposition.substr(behind.size())))};
        return make_behind_obstacle_predicate(negated, obstacle_id);
    }

    // right of predicate
    if (proposition.starts_with(right_of)) {
        const auto obstacle_id{static_cast<size_t>(std::stoi(proposition.substr(right_of.size())))};
        return make_right_of_obstacle_predicate(negated, obstacle_id);
    }

    // left of predicate
    if (proposition.starts_with(left_of)) {
        const auto obstacle_id{static_cast<size_t>(std::stoi(proposition.substr(left_of.size())))};
        return make_left_of_obstacle_predicate(negated, obstacle_id);
    }

    // in same lane predicate
    if (proposition.starts_with(in_same_lane)) {
        const auto obstacle_id{static_cast<size_t>(std::stoi(proposition.substr(in_same_lane.size())))};
        return make_in_same_lane_predicate(negated, obstacle_id);
    }

    // safe distance predicate
    if (proposition.starts_with(safe_distance)) {
        const auto obstacle_id{static_cast<size_t>(std::stoi(proposition.substr(safe_distance.size())))};
        return make_safe_distance_prec_predicate(negated, obstacle_id);
    }

    // on main carriageway right lane predicate
    if (proposition == on_main_carriageway_right_lane) {
        return make_on_main_carriageway_right_lane_predicate(negated);
    }

    // on main carriageway left lane predicate
    if (proposition == on_main_carriageway_left_lane) {
        return make_on_main_carriageway_left_lane_predicate(negated);
    }

    // on main carriageway predicate
    if (proposition == on_main_carriageway) {
        return make_on_lanelet_with_type_predicate(negated, LaneletType::mainCarriageWay);
    }

    // other on access ramp predicate
    if (proposition.starts_with(other_on_access_ramp)) {
        const auto obstacle_id{static_cast<size_t>(std::stoi(proposition.substr(other_on_access_ramp.size())))};
        return make_other_on_lanelet_with_type_predicate(negated, obstacle_id, LaneletType::accessRamp);
    }

    // other on main carriageway predicate
    if (proposition.starts_with(other_on_main_carriageway)) {
        const auto obstacle_id{static_cast<size_t>(std::stoi(proposition.substr(other_on_main_carriageway.size())))};
        return make_other_on_lanelet_with_type_predicate(negated, obstacle_id, LaneletType::mainCarriageWay);
    }

    // in intersection conflict area predicate
    if (proposition.starts_with(ego_in_intersection_conflict_area_of)) {
        const auto obstacle_id{
            static_cast<size_t>(std::stoi(proposition.substr(ego_in_intersection_conflict_area_of.size())))};
        return make_ego_in_intersection_conflict_area_of_predicate(negated, obstacle_id);
    }

    // in intersection conflict area with ego predicate
    if (proposition.starts_with(in_intersection_conflict_area_of_ego)) {
        const auto obstacle_id{
            static_cast<size_t>(std::stoi(proposition.substr(in_intersection_conflict_area_of_ego.size())))};
        return make_in_intersection_conflict_area_of_ego_predicate(negated, obstacle_id);
    }

    // cut in predicate
    if (proposition.starts_with(cut_in)) {
        const auto obstacle_id{static_cast<size_t>(std::stoi(proposition.substr(cut_in.size())))};
        return make_cut_in_predicate(negated, obstacle_id);
    }

    // drives faster predicate
    if (proposition.starts_with(drives_faster)) {
        const auto obstacle_id{static_cast<size_t>(std::stoi(proposition.substr(drives_faster.size())))};
        return make_drives_faster_predicate(negated, obstacle_id);
    }

    // slightly higher speed predicate
    if (proposition.starts_with(slightly_higher_speed)) {
        const auto obstacle_id{static_cast<size_t>(std::stoi(proposition.substr(slightly_higher_speed.size())))};
        return make_slightly_higher_speed_predicate(negated, obstacle_id);
    }

    // reverses predicate
    if (proposition.starts_with(reverses)) {
        return make_reverses_predicate(negated);
    }

    // ego has priority predicate
    if (proposition.starts_with(ego_has_priority)) {
        auto rest = proposition.substr(ego_has_priority.size());

        const auto first_underscore_position = rest.find('_');
        if (first_underscore_position == std::string_view::npos) {
            throw std::logic_error("Invalid EgoHasPriority predicate format");
        }

        const auto obstacle_id{static_cast<size_t>(std::stoi(std::string(rest.substr(0, first_underscore_position))))};

        auto directions = rest.substr(first_underscore_position + 1);

        const auto second_underscore_position = directions.find('_');
        if (second_underscore_position == std::string_view::npos)
            throw std::logic_error("Invalid EgoHasPriority predicate format");

        const auto ego_direction = std::string(directions.substr(0, second_underscore_position));
        const auto obstacle_direction = std::string(directions.substr(second_underscore_position + 1));

        const auto ego_dir = regulatory_elements_utils::matchDirections(ego_direction);
        const auto obstacle_dir = regulatory_elements_utils::matchDirections(obstacle_direction);

        return make_ego_has_priority_predicate(negated, obstacle_id, ego_dir, obstacle_dir);
    }

    // ego turning direction predicate
    if (proposition.starts_with(ego_turning_direction)) {
        auto direction = proposition.substr(ego_turning_direction.size());
        const auto ego_dir = regulatory_elements_utils::matchDirections(direction);
        return make_ego_turning_direction_predicate(negated, ego_dir);
    }

    // turning direction predicate
    if (proposition.starts_with(turning_direction)) {
        auto rest = proposition.substr(turning_direction.size());

        const auto first_underscore_position = rest.find('_');
        if (first_underscore_position == std::string_view::npos) {
            throw std::logic_error("Invalid TurningDirection predicate format");
        }

        const auto obstacle_id{static_cast<size_t>(std::stoi(std::string(rest.substr(0, first_underscore_position))))};

        auto direction = rest.substr(first_underscore_position + 1);
        const auto obstacle_dir = regulatory_elements_utils::matchDirections(direction);

        return make_turning_direction_predicate(negated, obstacle_id, obstacle_dir);
    }

    // causes braking intersection predicate
    if (proposition.starts_with(causes_braking_intersection)) {
        const auto obstacle_id{static_cast<size_t>(std::stoi(proposition.substr(causes_braking_intersection.size())))};
        return make_causes_braking_intersection_predicate(negated, obstacle_id);
    }

    throw std::invalid_argument("Unknown proposition: " + proposition);
}

std::unique_ptr<position::InLaneletPredicate> PredicateFactory::make_in_lanelet_predicate(bool negated,
                                                                                          size_t lanelet_id) {
    return std::make_unique<position::InLaneletPredicate>(negated, lanelet_id);
}

std::unique_ptr<position::InFrontOfObstaclePredicate>
PredicateFactory::make_in_front_of_obstacle_predicate(bool negated, size_t obstacle_id) const {
    return std::make_unique<position::InFrontOfObstaclePredicate>(negated, obstacle_id, config.ego_length);
}

std::unique_ptr<position::BehindObstaclePredicate>
PredicateFactory::make_behind_obstacle_predicate(bool negated, size_t obstacle_id) const {
    return std::make_unique<position::BehindObstaclePredicate>(negated, obstacle_id, config.ego_length);
}

std::unique_ptr<position::RightOfObstaclePredicate>
PredicateFactory::make_right_of_obstacle_predicate(bool negated, size_t obstacle_id) const {
    return std::make_unique<position::RightOfObstaclePredicate>(negated, obstacle_id, config.ego_width);
}

std::unique_ptr<position::LeftOfObstaclePredicate>
PredicateFactory::make_left_of_obstacle_predicate(bool negated, size_t obstacle_id) const {
    return std::make_unique<position::LeftOfObstaclePredicate>(negated, obstacle_id, config.ego_width);
}

std::unique_ptr<position::InSameLanePredicate> PredicateFactory::make_in_same_lane_predicate(bool negated,
                                                                                             size_t obstacle_id) const {
    return std::make_unique<position::InSameLanePredicate>(negated, obstacle_id);
}

std::unique_ptr<braking::KeepsSafeDistancePrecPredicate>
PredicateFactory::make_safe_distance_prec_predicate(bool negated, size_t obstacle_id) const {
    return std::make_unique<braking::KeepsSafeDistancePrecPredicate>(negated, obstacle_id, config.ego_length,
                                                                     config.ego_reaction_time, config.ego_deceleration);
}

std::unique_ptr<position::OnMainCarriagewayRightLanePredicate>
PredicateFactory::make_on_main_carriageway_right_lane_predicate(bool negated) {
    return std::make_unique<position::OnMainCarriagewayRightLanePredicate>(negated);
}

std::unique_ptr<position::OnMainCarriagewayLeftLanePredicate>
PredicateFactory::make_on_main_carriageway_left_lane_predicate(bool negated) {
    return std::make_unique<position::OnMainCarriagewayLeftLanePredicate>(negated);
}

std::unique_ptr<position::OnLaneletWithTypePredicate>
PredicateFactory::make_on_lanelet_with_type_predicate(bool negated, LaneletType lanelet_type) {
    return std::make_unique<position::OnLaneletWithTypePredicate>(negated, lanelet_type);
}

auto lanelet_type_to_string(LaneletType lanelet_type) {
    return std::ranges::find_if(LaneletTypeNames,
                                [&lanelet_type](const auto &pair) { return pair.second == lanelet_type; })
        ->first;
}

std::unique_ptr<ego_independent::EgoIndependentPredicate>
PredicateFactory::make_other_on_lanelet_with_type_predicate(bool negated, size_t obstacle_id,
                                                            LaneletType lanelet_type) {
    auto inner_pred = std::make_unique<OnLaneletWithTypePredicate>();
    return std::make_unique<ego_independent::EgoIndependentPredicate>(
        negated, std::move(inner_pred), obstacle_id, std::vector{lanelet_type_to_string(lanelet_type)});
}

std::unique_ptr<position::EgoInIntersectionConflictAreaOfPredicate>
PredicateFactory::make_ego_in_intersection_conflict_area_of_predicate(bool negated, size_t obstacle_id) const {
    return std::make_unique<position::EgoInIntersectionConflictAreaOfPredicate>(negated, obstacle_id);
}

std::unique_ptr<position::InIntersectionConflictAreaOfEgoPredicate>
PredicateFactory::make_in_intersection_conflict_area_of_ego_predicate(bool negated, size_t obstacle_id) const {
    return std::make_unique<position::InIntersectionConflictAreaOfEgoPredicate>(negated, obstacle_id,
                                                                                config.route_lanelet_ids);
}

std::unique_ptr<general::CutInPredicate> PredicateFactory::make_cut_in_predicate(bool negated, size_t obstacle_id) {
    return std::make_unique<general::CutInPredicate>(negated, obstacle_id);
}

std::unique_ptr<velocity::DrivesFasterPredicate> PredicateFactory::make_drives_faster_predicate(bool negated,
                                                                                                size_t obstacle_id) {
    return std::make_unique<velocity::DrivesFasterPredicate>(negated, obstacle_id);
}

std::unique_ptr<velocity::SlightlyHigherSpeedPredicate>
PredicateFactory::make_slightly_higher_speed_predicate(bool negated, size_t obstacle_id) const {
    return std::make_unique<velocity::SlightlyHigherSpeedPredicate>(negated, obstacle_id, config.v_so);
}

std::unique_ptr<velocity::ReversesPredicate> PredicateFactory::make_reverses_predicate(bool negated) const {
    return std::make_unique<velocity::ReversesPredicate>(negated, config.v_err);
}

std::unique_ptr<priority::EgoHasPriorityPredicate>
PredicateFactory::make_ego_has_priority_predicate(bool negated, size_t obstacle_id, Direction ego_dir,
                                                  Direction obstacle_dir) const {
    return std::make_unique<priority::EgoHasPriorityPredicate>(negated, obstacle_id, ego_dir, obstacle_dir);
}

std::unique_ptr<priority::EgoTurningDirectionPredicate>
PredicateFactory::make_ego_turning_direction_predicate(bool negated, Direction ego_dir) const {
    return std::make_unique<priority::EgoTurningDirectionPredicate>(negated, ego_dir, config.route_lanelet_ids);
}

std::unique_ptr<priority::TurningDirectionPredicate>
PredicateFactory::make_turning_direction_predicate(bool negated, size_t obstacle_id, Direction obstacle_dir) const {
    return std::make_unique<priority::TurningDirectionPredicate>(negated, obstacle_id, obstacle_dir);
}

std::unique_ptr<intersection::CausesBrakingIntersectionPredicate>
PredicateFactory::make_causes_braking_intersection_predicate(bool negated, size_t obstacle_id) const {
    return std::make_unique<intersection::CausesBrakingIntersectionPredicate>(
        negated, obstacle_id, config.ego_length, config.ego_width, config.causes_braking_distance_threshold,
        config.causes_braking_acceleration_threshold, config.line_sample_distance);
}
