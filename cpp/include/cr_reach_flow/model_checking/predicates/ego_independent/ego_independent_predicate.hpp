#pragma once

#include "cr_reach_flow/model_checking/predicates/region_independent_predicate.hpp"

#include <commonroad_cpp/predicates/commonroad_predicate.h>

namespace reach_flow::model_checking::predicates::ego_independent {
/**
 * Meta-predicate that evaluates predicates that are independent of the ego vehicle.
 *
 * Evaluates an inner CommonRoadPredicate for the given obstacle.
 * If the predicate returns true, the entire base set is kept.
 * If the predicate returns false, the entire base set is discarded.
 */
class EgoIndependentPredicate : public RegionIndependentPredicate {
  private:
    const std::unique_ptr<CommonRoadPredicate> inner_predicate;
    const size_t obstacle_id;
    const std::vector<std::string> additional_params;

    /**
     * Evaluate the inner predicate at the given step in the given world.
     *
     * @param step The current time step.
     * @param world The world object representing the scenario.
     * @return True iff the inner predicate is satisfied.
     * @throw std::logic_error If the obstacle does not exist in the world.
     */
    std::optional<bool> evaluate_inner(int step, const std::shared_ptr<World> &world) const;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_positive(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_negative(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

  public:
    /**
     * Constructor for in ego independent predicate.
     *
     * @param negated Whether the predicate is negated.
     * @param inner_predicate The inner CommonRoadPredicate to evaluate.
     * @param obstacle_id ID of the obstacle for the inner predicate.
     * @param additional_params Additional parameters for the inner predicate.
     */
    EgoIndependentPredicate(bool negated, std::unique_ptr<CommonRoadPredicate> inner_predicate, size_t obstacle_id,
                            std::vector<std::string> additional_params);
};
} // namespace reach_flow::model_checking::predicates::ego_independent
