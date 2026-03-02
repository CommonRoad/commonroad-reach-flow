#pragma once

#include "cr_reach_flow/model_checking/predicates/region_independent_predicate.hpp"

namespace reach_flow::model_checking::predicates::priority {
/**
 * Predicate that is true if and only if the obstacle vehicle turns into given direction
 */
class TurningDirectionPredicate : public RegionIndependentPredicate {
  private:
    size_t obstacle_id;
    Direction obstacle_dir;

    [[nodiscard]] std::vector<sets::BaseSet>
    restrict_base_set_positive(int step, sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

    [[nodiscard]] std::vector<sets::BaseSet>
    restrict_base_set_negative(int step, sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

  public:
    /**
     * Constructor for turning direction predicate.
     *
     * @param negated Whether the predicate is negated
     * @param obstacle_id ID of the obstacle vehicle
     * @param obstacle_dir Direction to where obstacle vehicle should turn
     */
    TurningDirectionPredicate(bool negated, size_t obstacle_id, Direction obstacle_dir);
};
} // namespace reach_flow::model_checking::predicates::priority
