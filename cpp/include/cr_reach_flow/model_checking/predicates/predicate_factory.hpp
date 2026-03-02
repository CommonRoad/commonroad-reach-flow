#pragma once

#include "cr_reach_flow/model_checking/predicates/braking/keeps_safe_distance_prec_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/ego_independent/ego_independent_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/general/cut_in_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/intersection/causes_braking_intersection_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/position/behind_obstacle_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/position/ego_in_intersection_conflict_area_of_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/position/in_front_of_obstacle_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/position/in_intersection_conflict_area_of_ego_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/position/in_lanelet_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/position/in_same_lane_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/position/left_of_obstacle_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/position/on_lanelet_with_type_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/position/on_main_carriageway_left_lane_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/position/on_main_carriageway_right_lane_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/position/right_of_obstacle_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/predicate_config.hpp"
#include "cr_reach_flow/model_checking/predicates/priority/ego_has_priority_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/priority/ego_turning_direction_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/priority/turning_direction_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/velocity/drives_faster_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/velocity/reverses_predicate.hpp"
#include "cr_reach_flow/model_checking/predicates/velocity/slightly_higher_speed_predicate.hpp"

#include <memory>

namespace reach_flow::model_checking::predicates {
/**
 * Factory class for predicates.
 */
class PredicateFactory {
  private:
    /**
     * Configuration that is used for all predicates.
     */
    PredicateConfiguration config;

  public:
    /**
     * Constructor for predicate factory.
     *
     * @param config Configuration that is used for all predicates.
     */
    explicit PredicateFactory(const PredicateConfiguration &config);

    /**
     * Tries to parse a proposition into a predicate.
     *
     * @param proposition The proposition to parse.
     * @param negated Whether the proposition is negated.
     * @return The parsed predicate.
     * @throws std::invalid_argument if the proposition could not be parsed.
     */
    [[nodiscard]] std::unique_ptr<Predicate> predicate_from_proposition(const std::string &proposition,
                                                                        bool negated) const;

    /**
     * Create an in lanelet predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @param lanelet_id ID of the lanelet.
     * @return The created predicate.
     */
    [[nodiscard]] static std::unique_ptr<position::InLaneletPredicate> make_in_lanelet_predicate(bool negated,
                                                                                                 size_t lanelet_id);

    /**
     * Create an in front of obstacle predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     * @return The created predicate.
     */
    [[nodiscard]] std::unique_ptr<position::InFrontOfObstaclePredicate>
    make_in_front_of_obstacle_predicate(bool negated, size_t obstacle_id) const;

    /**
     * Create a behind obstacle predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     * @return The created predicate.
     */
    [[nodiscard]] std::unique_ptr<position::BehindObstaclePredicate>
    make_behind_obstacle_predicate(bool negated, size_t obstacle_id) const;

    /**
     * Create a right of obstacle predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     * @return The created predicate.
     */
    [[nodiscard]] std::unique_ptr<position::RightOfObstaclePredicate>
    make_right_of_obstacle_predicate(bool negated, size_t obstacle_id) const;

    /**
     * Create a left of obstacle predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     * @return The created predicate.
     */
    [[nodiscard]] std::unique_ptr<position::LeftOfObstaclePredicate>
    make_left_of_obstacle_predicate(bool negated, size_t obstacle_id) const;

    /**
     * Create a in same lane predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     * @return The created predicate.
     */
    [[nodiscard]] std::unique_ptr<position::InSameLanePredicate> make_in_same_lane_predicate(bool negated,
                                                                                             size_t obstacle_id) const;

    /**
     * Create a safe distance predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     * @return The created predicate.
     */
    [[nodiscard]] std::unique_ptr<braking::KeepsSafeDistancePrecPredicate>
    make_safe_distance_prec_predicate(bool negated, size_t obstacle_id) const;

    /**
     * Create a on main carriageway right lane predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @return The created predicate.
     */
    [[nodiscard]] static std::unique_ptr<position::OnMainCarriagewayRightLanePredicate>
    make_on_main_carriageway_right_lane_predicate(bool negated);

    /**
     * Create a on main carriageway left lane predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @return The created predicate.
     */
    [[nodiscard]] static std::unique_ptr<position::OnMainCarriagewayLeftLanePredicate>
    make_on_main_carriageway_left_lane_predicate(bool negated);

    /**
     * Create a on lanelet with type predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @param lanelet_type Type of lanelet the vehicle has to be on.
     * @return The created predicate.
     */
    [[nodiscard]] static std::unique_ptr<position::OnLaneletWithTypePredicate>
    make_on_lanelet_with_type_predicate(bool negated, LaneletType lanelet_type);

    /**
     * Create a other vehicle on lanelet with type predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     * @param lanelet_type Type of lanelet the vehicle has to be on.
     * @return The created predicate.
     */
    [[nodiscard]] static std::unique_ptr<ego_independent::EgoIndependentPredicate>
    make_other_on_lanelet_with_type_predicate(bool negated, size_t obstacle_id, LaneletType lanelet_type);

    /**
     * Create an in intersection area predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     * @return The created predicate.
     */
    [[nodiscard]] std::unique_ptr<position::EgoInIntersectionConflictAreaOfPredicate>
    make_ego_in_intersection_conflict_area_of_predicate(bool negated, size_t obstacle_id) const;

    /**
     * Create an in intersection area predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     * @return The created predicate.
     */
    [[nodiscard]] std::unique_ptr<position::InIntersectionConflictAreaOfEgoPredicate>
    make_in_intersection_conflict_area_of_ego_predicate(bool negated, size_t obstacle_id) const;

    /**
     * Create a cut in predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     * @return The created predicate.
     */
    [[nodiscard]] static std::unique_ptr<general::CutInPredicate> make_cut_in_predicate(bool negated,
                                                                                        size_t obstacle_id);
    /**
     * Create a drives faster predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     * @return The created predicate.
     */
    [[nodiscard]] static std::unique_ptr<velocity::DrivesFasterPredicate>
    make_drives_faster_predicate(bool negated, size_t obstacle_id);

    /**
     * Create a slightly higher speed predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     * @return The created predicate.
     */
    [[nodiscard]] std::unique_ptr<velocity::SlightlyHigherSpeedPredicate>
    make_slightly_higher_speed_predicate(bool negated, size_t obstacle_id) const;

    /**
     * Create a reverses speed predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @return The created predicate.
     */
    [[nodiscard]] std::unique_ptr<velocity::ReversesPredicate> make_reverses_predicate(bool negated) const;

    /**
     * Create an ego has priority predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     * @param ego_dir Direction of ego vehicle
     * @param obstacle_dir Direction of obstacle
     * @return The created predicate.
     */
    [[nodiscard]] std::unique_ptr<priority::EgoHasPriorityPredicate>
    make_ego_has_priority_predicate(bool negated, size_t obstacle_id, Direction ego_dir, Direction obstacle_dir) const;

    /**
     * Create an ego turning direction predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @param ego_dir Direction of ego vehicle
     * @return The created predicate.
     */
    [[nodiscard]] std::unique_ptr<priority::EgoTurningDirectionPredicate>
    make_ego_turning_direction_predicate(bool negated, Direction ego_dir) const;

    /**
     * Create a turning direction predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle
     * @param obstacle_dir Direction of obstacle
     * @return The created predicate.
     */
    [[nodiscard]] std::unique_ptr<priority::TurningDirectionPredicate>
    make_turning_direction_predicate(bool negated, size_t obstacle_id, Direction obstacle_dir) const;

    /**
     * Create a causes_braking_intersection predicate using the factory's configuration.
     *
     * @param negated Whether the predicate is negated.
     * @return The created predicate.
     */
    [[nodiscard]] std::unique_ptr<intersection::CausesBrakingIntersectionPredicate>
    make_causes_braking_intersection_predicate(bool negated, size_t obstacle_id) const;
};
} // namespace reach_flow::model_checking::predicates
