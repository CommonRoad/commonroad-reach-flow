#pragma once

namespace reach_flow::model_checking::predicates {
/**
 * Configuration for the predicates.
 *
 * Includes parameters for traffic rules and information about the ego vehicle.
 */
struct PredicateConfiguration {
    /**
     * Length of the ego vehicle.
     */
    double ego_length{4.5};

    /**
     * Width of the ego vehicle.
     */
    double ego_width{1.8};

    /**
     * Reaction time of the ego vehicle.
     */
    double ego_reaction_time{0.3};

    /**
     * Maximal feasible deceleration of the ego vehicle.
     */
    double ego_deceleration{-10.0};

    /**
     * Slightly higher speed
     */
    double v_so{5.55};

    /**
     * uncertainty in velocity
     */
    double v_err{0.01};

    /**
     * Ego is considered to have caused a braking of the vehicle behind,
     * iff the distance between them is lower than this distance threshold,
     * and the acceleration of the vehicle behind is lower than this acceleration threshold.
     */
    double causes_braking_distance_threshold{15.0};
    double causes_braking_acceleration_threshold{-1.0};

    /**
     * Used in CausesBrakingIntersectionPredicate to indicate whether the separating line,
     * which is used to determine if the distance is close enough to regard the ego vehicle as causing
     * another vehicle to brake, is approximated as a line in the Cartesian coordinate system.
     * Otherwise, the line is computed in the obstacle's curvilinear coordinate system.
     */
    bool approx_line_in_cartesian{true};
    double line_sample_distance{0.5};

    /**
     * vector of lanelet ids the reference path contains along the route
     */
    std::unordered_set<size_t> route_lanelet_ids;

    /**
     * Construct predicate configuration with all default values.
     */
    PredicateConfiguration() = default;
};
} // namespace reach_flow::model_checking::predicates
