#pragma once

#include "cr_reach_flow/model_checking/predicates/region_dependent_predicate.hpp"

namespace reach_flow::model_checking::predicates::position {

/**
 * Predicate that is true if and only if the ego vehicle's occupancy intersects with a lanelet on the right lane of the
 * main carriageway.
 */
class OnMainCarriagewayRightLanePredicate : public RegionDependentPredicate {
  private:
    /**
     * Check whether the given region contains a lanelet of the main carriageway right lane.
     *
     * @param region The region.
     * @return True if such a lanelet is contained.
     */
    static bool region_on_mcw_right_lane(const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region);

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
     * Constructor for on main carriageway right lane predicate.
     *
     * @param negated Whether the predicate is negated.
     */
    OnMainCarriagewayRightLanePredicate(bool negated);
};
} // namespace reach_flow::model_checking::predicates::position
