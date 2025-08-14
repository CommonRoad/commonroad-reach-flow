#pragma once

#include "cr_reach_flow/model_checking/predicates/region_independent_predicate.hpp"

namespace reach_flow::model_checking::predicates::velocity {

/**
 * Predicate that is true if and only if the ego vehicle drives faster than the other vehicle
 */
class DrivesFasterPredicate : public RegionIndependentPredicate {
  private:
    size_t obstacle_id;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_positive(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_negative(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

    /**
     * Get the velocity of the other vehicle at the given time step.
     *
     * @param step Time step
     * @param obstacle Obstacle representing the other vehicle
     * @param ego_ccs Curvilinear coordinate system of the ego vehicle
     * @return velocity of the other vehicle at the given time step, or nullopt if there are issues with
     * the prediction or projection domain.
     * @throw std::logic_error If the obstacle does not exist in the world.
     */
    [[nodiscard]] static std::optional<double> get_other_velocity(int step, const std::shared_ptr<Obstacle> &obstacle);

  public:
    /**
     * Constructor for drives faster predicate.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the other vehicle that ego vehicle is faster to
     */
    DrivesFasterPredicate(bool negated, size_t obstacle_id);
};
} // namespace reach_flow::model_checking::predicates::velocity
