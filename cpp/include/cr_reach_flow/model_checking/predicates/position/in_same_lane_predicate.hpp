#pragma once

#include "cr_reach_flow/model_checking/predicates/region_dependent_predicate.hpp"

namespace reach_flow::model_checking::predicates::position {

/**
 * Predicate that is true if and only if the ego vehicle's occupancy intersects with a lane that is occupied by the
 * specified obstacle.
 */
class InSameLanePredicate : public RegionDependentPredicate {
  private:
    size_t obstacle_id;

    /**
     * Check whether the given region contains a lanelet of the lane of the obstacle.
     *
     * @param step The current time step
     * @param world The world object for the scenario.
     * @param region The region.
     * @return True iff such a lanelet is contained (and nullopt if no prediction exists for step).
     * @throws std::logic_error if the obstacle does not exist in the world.
     */
    std::optional<bool>
    obstacle_in_same_lane(int step, const std::shared_ptr<World> &world,
                          const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const;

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
     * Constructor for in same lane predicate.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     */
    InSameLanePredicate(bool negated, size_t obstacle_id);
};
} // namespace reach_flow::model_checking::predicates::position
