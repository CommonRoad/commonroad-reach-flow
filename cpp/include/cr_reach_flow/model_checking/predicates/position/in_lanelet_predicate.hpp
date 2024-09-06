#pragma once

#include "cr_reach_flow/model_checking/predicates/lanelet_dependent_predicate.hpp"

using geometry::CurvilinearCoordinateSystem;

namespace reach_flow::model_checking::predicates::position {

/**
 * Predicate that is true if and only if the ego vehicle's occupancy intersects with the specified lanelet.
 */
class InLaneletPredicate : public LaneletDependentPredicate {
  private:
    size_t lanelet_id;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet> restrict_base_set_positive(
        int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
        const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const override;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet> restrict_base_set_negative(
        int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
        const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const override;

  public:
    /**
     * Constructor for in lanelet predicate.
     *
     * @param negated Whether the predicate is negated.
     * @param lanelet_id ID of the lanelet.
     */
    InLaneletPredicate(bool negated, size_t lanelet_id);
};
} // namespace reach_flow::model_checking::predicates::position
