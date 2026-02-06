#pragma once

#include "cr_reach_flow/model_checking/predicates/region_independent_predicate.hpp"

namespace reach_flow::model_checking::predicates::priority {
/**
 * Predicate that is true if and only if the ego vehicle turns into given direction
 */
class EgoTurningDirectionPredicate : public RegionIndependentPredicate {
  private:
    Direction ego_dir;
    std::vector<size_t> route_lanelet_ids;

    [[nodiscard]] std::vector<sets::BaseSet>
    restrict_base_set_positive(int step, sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

    [[nodiscard]] std::vector<sets::BaseSet>
    restrict_base_set_negative(int step, sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

  public:
    /**
     * Constructor for ego turning direction predicate.
     *
     * @param negated Whether the predicate is negated
     * @param ego_dir Direction to where ego vehicle should turn
     */
    EgoTurningDirectionPredicate(bool negated, Direction ego_dir, std::vector<size_t> route_lanelet_ids);
};
} // namespace reach_flow::model_checking::predicates::priority
