#pragma once

#include "cr_reach_flow/model_checking/predicates/lanelet_independent_predicate.hpp"

namespace reach_flow::model_checking::predicates::position {

/**
 * Predicate that is true if and only if the ego vehicle's left is right of the obstacle's right.
 */
class RightOfObstaclePredicate : public LaneletIndependentPredicate {
  private:
    size_t obstacle_id;
    double ego_width;

    /**
     * Get the right of the obstacle at the given step.
     *
     * @param step The considered step.
     * @param world Model of the environment.
     * @param ego_ccs Curvilinear coordinate system of the ego vehicle.
     * @return Right position inflated by half the width of the ego vehicle, or nullopt if the obstacle has no state at
     * the given step or is not in the projection domain of the ego_ccs.
     * @throws std::logic_error If the obstacle does not exist in the world.
     */
    [[nodiscard]] std::optional<double>
    get_obstacle_right(int step, const std::shared_ptr<World> &world,
                       const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_positive(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_negative(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

  public:
    /**
     * Constructor for right of obstacle predicate.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     * @param ego_width Width of the ego vehicle.
     */
    RightOfObstaclePredicate(bool negated, size_t obstacle_id, double ego_width);
};
} // namespace reach_flow::model_checking::predicates::position
