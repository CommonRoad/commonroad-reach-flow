#pragma once

#include "cr_reach_flow/model_checking/predicates/lanelet_independent_predicate.hpp"

using geometry::CurvilinearCoordinateSystem;

namespace reach_flow::model_checking::predicates::position {

/**
 * Predicate that is true if and only if the ego vehicle's front is behind the obstacle's rear.
 */
class BehindObstaclePredicate : public LaneletIndependentPredicate {
  private:
    size_t obstacle_id;
    double ego_length;

    /**
     * Get the rear of the obstacle at the given step.
     *
     * @param step The considered step.
     * @param world Model of the environment.
     * @param ego_ccs Curvilinear coordinate system of the ego vehicle.
     * @return Rear position inflated by half the length of the ego vehicle, or nullopt if the obstacle has no state at
     * the given step or is not in the projection domain of the ego_ccs.
     * @throws std::logic_error If the obstacle does not exist in the world.
     */
    [[nodiscard]] std::optional<double>
    get_obstacle_rear(int step, const std::shared_ptr<World> &world,
                      const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_positive(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_negative(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

  public:
    /**
     * Constructor for behind obstacle predicate.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     * @param ego_length Length of the ego vehicle.
     */
    BehindObstaclePredicate(bool negated, size_t obstacle_id, double ego_length);
};
} // namespace reach_flow::model_checking::predicates::position
