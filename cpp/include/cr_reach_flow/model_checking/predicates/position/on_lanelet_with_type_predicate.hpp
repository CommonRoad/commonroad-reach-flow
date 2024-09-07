#pragma once

#include "cr_reach_flow/model_checking/predicates/region_dependent_predicate.hpp"

namespace reach_flow::model_checking::predicates::position {

/**
 * Predicate that is true if and only if the ego vehicle's occupancy intersects with a lanelet of the specified type.
 */
class OnLaneletWithTypePredicate : public RegionDependentPredicate {
  private:
    LaneletType lanelet_type;

    /**
     * Check whether the given region contains a lanelet of the specified type.
     *
     * @param region The region.
     * @return True if such a lanelet is contained.
     */
    bool region_includes_type(const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const;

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
     * Constructor for on lanelet with type predicate.
     *
     * @param negated Whether the predicate is negated.
     * @param lanelet_type Required lanelet type.
     */
    OnLaneletWithTypePredicate(bool negated, LaneletType lanelet_type);
};
} // namespace reach_flow::model_checking::predicates::position
