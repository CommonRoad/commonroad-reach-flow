#pragma once

#include "cr_reach_flow/model_checking/predicates/lanelet_independent_predicate.hpp"

namespace reach_flow::model_checking::predicates::braking {

/**
 * Predicate that is true if and only if the ego vehicle keeps a safe distance to the other vehicle.
 */
class KeepsSafeDistancePrecPredicate : public LaneletIndependentPredicate {
  private:
    /**
     * The number of support points to use for linearization of the safe position function.
     */
    static constexpr int NUM_SUPPORT_POINTS = 10;

    size_t obstacle_id;
    double ego_length;
    double ego_reaction_time;
    double ego_deceleration;
    double other_deceleration; // deceleration of other vehicle specified by obstacle_id

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_positive(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_negative(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

    /**
     * Evaluate the safe position function at the given velocity.
     *
     * @param ego_velocity Velocity at which to evaluate the safe position function
     * @param other_position Longitudinal position of the rear bumper of the other vehicle
     * @param other_velocity Velocity of the other vehicle
     * @return Maximal longitudinal position of the ego vehicle is still safe at the given velocity
     */
    [[nodiscard]] double determine_safe_position(double ego_velocity, double other_position,
                                                 double other_velocity) const;

    /**
     * Determine the slope (derivative) of the safe position function at the given velocity.
     *
     * @param ego_velocity Velocity at which to determine the slope
     * @return Slope of the safe position function at ego_velocity
     */
    [[nodiscard]] double determine_slope(double ego_velocity) const;

    /**
     * Determine the slope of the secant line of the safe position function between two support points.
     *
     * @param lower_support Lower support point
     * @param upper_support Upper support point
     * @param lower_value Value of the safe position function at the lower support point
     * @param upper_value Value of the safe position function at the upper support point
     * @return Slope of the secant line
     */
    [[nodiscard]] static double determine_secant_slope(double lower_support, double upper_support, double lower_value,
                                                       double upper_value);

    /**
     * Get the position and velocity of the other vehicle at the given time step.
     *
     * @param step Time step
     * @param world Environment model
     * @param ego_ccs Curvilinear coordinate system of the ego vehicle
     * @return Position and velocity of the other vehicle at the given time step, or nullopt if there are issues with
     * the prediction or projection domain.
     * @throw std::logic_error If the obstacle does not exist in the world.
     */
    [[nodiscard]] std::optional<std::pair<double, double>>
    get_other_position_and_velocity(int step, const std::shared_ptr<World> &world,
                                    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const;

    /**
     * Compute the coefficients of the halfspace that defines the safe region.
     *
     * @param ego_velocity_support Support point for velocity
     * @param slope Slope of the safe position function at the support point
     * @param safe_pos Value of the safe position function at the support point
     * @return Halfspace coefficients (a, b, c) such that a * s + b * v <= c defines the safe region
     */
    [[nodiscard]] static std::tuple<double, double, double>
    compute_halfspace_coefficients(double ego_velocity_support, double slope, double safe_pos);

  public:
    /**
     * Constructor for safe distance predicate.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the other vehicle to keep a safe distance to.
     * @param ego_length Length of the ego vehicle.
     * @param ego_reaction_time Reaction time of the ego vehicle.
     * @param ego_deceleration Deceleration of the ego vehicle.
     * @param vehicle_deceleration Deceleration of the other vehicle.
     */
    KeepsSafeDistancePrecPredicate(bool negated, size_t obstacle_id, double ego_length, double ego_reaction_time,
                                   double ego_deceleration, double vehicle_deceleration);
};
} // namespace reach_flow::model_checking::predicates::braking
