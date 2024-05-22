#pragma once

#include <commonroad_cpp/predicates/predicate_parameter_collection.h>

namespace reach_flow::layers::semantic::predicates {
/**
 * Configuration for the predicates.
 *
 * Includes parameters for traffic rules and information about the ego vehicle.
 */
struct PredicateConfiguration {
    /**
     * Parameters for traffic rules.
     */
    PredicateParameters traffic_rule_params;

    /**
     * Length of the ego vehicle.
     */
    double ego_length{4.5};

    /**
     * Width of the ego vehicle.
     */
    double ego_width{2.0};

    /**
     * Reaction time of the ego vehicle.
     */
    double ego_reaction_time{0.3};

    /**
     * Maximal feasible deceleration of the ego vehicle.
     */
    double ego_deceleration{-10.0};

    /**
     * Assumed maximal feasible deceleration of other vehicles.
     */
    double vehicle_deceleration{-10.5};

    /**
     * Construct predicate configuration with all default values.
     */
    PredicateConfiguration() = default;
};
} // namespace reach_flow::layers::semantic::predicates
