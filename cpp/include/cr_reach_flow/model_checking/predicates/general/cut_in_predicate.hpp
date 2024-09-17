#pragma once

#include "cr_reach_flow/model_checking/predicates/region_dependent_predicate.hpp"

namespace reach_flow::model_checking::predicates::general {

/**
 * Predicate that is true if and only if the ego vehicle's occupancy intersects with a lane that is occupied by the
 * specified obstacle.
 */
class CutInPredicate : public RegionDependentPredicate {
  private:
    size_t obstacle_id;

    static constexpr double minimum_orientation_deviation = 0.15; // TODO: Make this configurable

    /**
     * Check whether the obstacle changes to a lane of the given region.
     * We assume the obstacle changes lanes, if it occupies more than one lane.
     *
     * @param step The current time step
     * @param world The world object for the scenario.
     * @param obstacle The obstacle.
     * @param region The region.
     * @return True iff such a lanelet is contained (and nullopt if no prediction exists for step).
     * @throws std::logic_error if the obstacle does not exist in the world.
     */
    static std::optional<bool>
    obstacle_changing_to_lane(int step, const std::shared_ptr<World> &world, const std::shared_ptr<Obstacle> &obstacle,
                              const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region);

    /**
     * Get the curvilinear lateral position and orientation of the obstacle at the given time step.
     *
     * @param step The current time step.
     * @param obstacle The obstacle.
     * @param ego_ccs The curvilinear coordinate system of the ego vehicle.
     * @return The obstacle lateral position and orientation (or nullopt if no prediction exists for step).
     */
    static std::optional<std::tuple<double, double, double>>
    get_lat_pos_and_orientation(int step, const std::shared_ptr<World> &world,
                                const std::shared_ptr<Obstacle> &obstacle,
                                const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs);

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
     * Constructor for cut in predicate.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     */
    CutInPredicate(bool negated, size_t obstacle_id);
};
} // namespace reach_flow::model_checking::predicates::general
