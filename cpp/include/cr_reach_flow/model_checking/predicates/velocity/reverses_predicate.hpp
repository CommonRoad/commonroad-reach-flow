#pragma once

#include "cr_reach_flow/model_checking/predicates/region_independent_predicate.hpp"

namespace reach_flow::model_checking::predicates::velocity {

/**
 * Predicate that is true if and only if the ego vehicle reverses
 */
class ReversesPredicate : public RegionIndependentPredicate {
  private:
    double v_err;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_positive(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_negative(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

  public:
    /**
     * Constructor for reverses predicate.
     *
     * @param negated Whether the predicate is negated.
     * @param v_err Uncertainty in velocity
     */
    ReversesPredicate(bool negated, double v_err);
};
} // namespace reach_flow::model_checking::predicates::velocity
